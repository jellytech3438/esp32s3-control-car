//! Embassy access point
//!
//! - creates an open access-point with SSID `esp-radio`
//! - DHCP is enabled so there's no need to configure a static IP
//! - connect to the AP `esp-radio` and open http://1.1.1.1:8080/ in your browser
//!
//! On Android you might need to choose _Keep Accesspoint_ when it tells you the
//! WiFi has no internet connection, Chrome might not want to load the URL - you
//! can use a shell and try `curl` and `ping`

//% CHIP_FILTER: wifi_driver_supported

#![no_std]
#![no_main]

use core::{
    net::Ipv4Addr,
    str::FromStr,
    sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering},
};

mod drivers;
use drivers::{
    L298NDriver, ObstacleSensor, RelayModule, TrackingSensor, UltrasonicSensor, CMD_BACKWARD,
    CMD_FORWARD, CMD_LEFT, CMD_RIGHT, CMD_STOP,
};
use embassy_executor::Spawner;
use embassy_net::{
    tcp::TcpSocket, IpListenEndpoint, Ipv4Cidr, Runner, Stack, StackResources, StaticConfigV4,
};
use embassy_time::{Duration, Timer};
use esp_alloc as _;
use esp_hal::{clock::CpuClock, gpio::OutputConfig, ram, rng::Rng, timer::timg::TimerGroup};
use esp_println::{print, println};
use esp_radio::wifi::{ap::AccessPointConfig, Config, ControllerConfig, Interface, WifiController};

use esp_hal::gpio::{Input, InputConfig, Level, Output, Pull};

esp_bootloader_esp_idf::esp_app_desc!();

// Full `.dram2_uninit` region for this chip.
const DRAM2_UNINIT_SIZE: usize = {
    let range: core::ops::Range<usize> = 0x3FCDB700..0x3FCED710;
    range.end - range.start
};

// When you are okay with using a nightly compiler it's better to use https://docs.rs/static_cell/2.1.0/static_cell/macro.make_static.html
macro_rules! mk_static {
    ($t:ty,$val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        #[deny(unused_attributes)]
        let x = STATIC_CELL.uninit().write(($val));
        x
    }};
}

// 跨任務共享狀態（HTTP 網頁 <-> 硬體背景任務）
static MOTOR_CMD: AtomicU8 = AtomicU8::new(CMD_STOP);
static RELAY_ON: AtomicBool = AtomicBool::new(false);
static SONIC_DISTANCE_CM: AtomicU32 = AtomicU32::new(u32::MAX); // u32::MAX 代表超時或未接
static OBSTACLE_RAW_HIGH: AtomicBool = AtomicBool::new(false);
static TRACKING_RAW_HIGH: AtomicBool = AtomicBool::new(false);

const GW_IP_ADDR_ENV: Option<&'static str> = option_env!("GATEWAY_IP");

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {}
}

#[esp_hal::main]
async fn main(spawner: Spawner) -> ! {
    // esp_println::logger::init_logger_from_env();
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    esp_alloc::heap_allocator!(#[ram(reclaimed)] size: DRAM2_UNINIT_SIZE);
    esp_alloc::heap_allocator!(size: 36 * 1024);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    // gpio for l298n
    //let mut in1 = Output::new(peripherals.GPIO4, Level::Low, OutputConfig::default());
    //let mut in2 = Output::new(peripherals.GPIO5, Level::Low, OutputConfig::default());
    //let mut in3 = Output::new(peripherals.GPIO6, Level::Low, OutputConfig::default());
    //let mut in4 = Output::new(peripherals.GPIO7, Level::Low, OutputConfig::default());

    // 初始化 1: 繼電器 (GPIO13)
    let relay = RelayModule::new(Output::new(
        peripherals.GPIO13,
        Level::Low,
        OutputConfig::default(),
    ));

    // 初始化 2: L298N 馬達驅動 (GPIO4, 5, 6, 7)
    let l298n = L298NDriver::new(
        Output::new(peripherals.GPIO4, Level::Low, OutputConfig::default()),
        Output::new(peripherals.GPIO5, Level::Low, OutputConfig::default()),
        Output::new(peripherals.GPIO6, Level::Low, OutputConfig::default()),
        Output::new(peripherals.GPIO7, Level::Low, OutputConfig::default()),
    );

    // 初始化 3: 超音波距離感測器 (GPIO9 = Trig, GPIO10 = Echo)
    let sonic = UltrasonicSensor::new(
        Output::new(peripherals.GPIO9, Level::Low, OutputConfig::default()),
        Input::new(
            peripherals.GPIO10,
            InputConfig::default().with_pull(Pull::Down),
        ),
    );

    // 初始化 4: 避障感測器 (GPIO11)
    let obstacle = ObstacleSensor::new(Input::new(
        peripherals.GPIO11,
        InputConfig::default().with_pull(Pull::None),
    ));

    // 初始化 5: 循跡感測器 (GPIO12)
    let tracking = TrackingSensor::new(Input::new(
        peripherals.GPIO12,
        InputConfig::default().with_pull(Pull::None),
    ));

    spawner.spawn(hardware_debug_task(relay, l298n, sonic, obstacle, tracking).unwrap());

    let access_point_config = Config::AccessPoint(
        AccessPointConfig::default().with_ssid("esp-radio".try_into().unwrap()),
    );

    println!("Starting wifi");
    let device = esp_radio::wifi::Interface::access_point();
    let controller = esp_radio::wifi::WifiController::new(
        peripherals.WIFI,
        ControllerConfig::default().with_initial_config(access_point_config),
    )
    .unwrap();
    println!("Wifi started!");

    let gw_ip_addr_str = GW_IP_ADDR_ENV.unwrap_or("192.168.2.1");
    let gw_ip_addr = Ipv4Addr::from_str(gw_ip_addr_str).expect("failed to parse gateway ip");

    let config = embassy_net::Config::ipv4_static(StaticConfigV4 {
        address: Ipv4Cidr::new(gw_ip_addr, 24),
        gateway: Some(gw_ip_addr),
        dns_servers: Default::default(),
    });

    let rng = Rng::new();
    let seed = (rng.random() as u64) << 32 | rng.random() as u64;

    // Init network stack
    let (stack, runner) = embassy_net::new(
        device,
        config,
        mk_static!(StackResources<3>, StackResources::<3>::new()),
        seed,
    );

    spawner.spawn(connection(controller).unwrap());
    spawner.spawn(net_task(runner).unwrap());
    spawner.spawn(run_dhcp(stack, gw_ip_addr_str).unwrap());

    let mut rx_buffer = [0; 1536];
    let mut tx_buffer = [0; 1536];

    println!(
        "Connect to the AP `esp-radio` and point your browser to http://{gw_ip_addr_str}:8080/"
    );
    println!("DHCP is enabled so there's no need to configure a static IP, just in case:");

    stack.wait_config_up().await;

    stack
        .config_v4()
        .inspect(|c| println!("ipv4 config: {c:?}"));

    let mut socket = TcpSocket::new(stack, &mut rx_buffer, &mut tx_buffer);
    socket.set_timeout(Some(embassy_time::Duration::from_secs(10)));
    loop {
        println!("Wait for connection...");
        let r = socket
            .accept(IpListenEndpoint {
                addr: None,
                port: 8080,
            })
            .await;
        println!("Connected...");

        if let Err(e) = r {
            println!("connect error: {:?}", e);
            continue;
        }

        use embedded_io_async::Write;

        let mut buffer = [0u8; 1024];
        let mut pos = 0;
        let mut req_path = "";
        loop {
            match socket.read(&mut buffer).await {
                Ok(0) => {
                    println!("read EOF");
                    break;
                }
                Ok(len) => {
                    let to_print =
                        unsafe { core::str::from_utf8_unchecked(&buffer[..(pos + len)]) };

                    if to_print.contains("\r\n\r\n") {
                        if to_print.starts_with("GET /forward") {
                            println!("Action: Forward");
                            MOTOR_CMD.store(CMD_FORWARD, Ordering::Relaxed);
                            req_path = "cmd";
                        } else if to_print.starts_with("GET /backward") {
                            println!("Action: Backward");
                            MOTOR_CMD.store(CMD_BACKWARD, Ordering::Relaxed);
                            req_path = "cmd";
                        } else if to_print.starts_with("GET /left") {
                            println!("Action: Left");
                            MOTOR_CMD.store(CMD_LEFT, Ordering::Relaxed);
                            req_path = "cmd";
                        } else if to_print.starts_with("GET /right") {
                            println!("Action: Right");
                            MOTOR_CMD.store(CMD_RIGHT, Ordering::Relaxed);
                            req_path = "cmd";
                        } else if to_print.starts_with("GET /stop") {
                            println!("Action: Stop");
                            MOTOR_CMD.store(CMD_STOP, Ordering::Relaxed);
                            req_path = "cmd";
                        } else if to_print.starts_with("GET /relay_on") {
                            println!("[Web] Relay (GPIO13) -> ON");
                            RELAY_ON.store(true, Ordering::Relaxed);
                            req_path = "cmd";
                        } else if to_print.starts_with("GET /relay_off") {
                            println!("[Web] Relay (GPIO13) -> OFF");
                            RELAY_ON.store(false, Ordering::Relaxed);
                            req_path = "cmd";
                        } else if to_print.starts_with("GET / HTTP")
                            || to_print.starts_with("GET /index")
                        {
                            req_path = "html";
                        } else {
                            req_path = "other";
                        }
                        break;
                    }

                    pos += len;
                }
                Err(e) => {
                    println!("read error: {:?}", e);
                    break;
                }
            };
        }

        if req_path == "html" {
            let _ = socket
                .write_all(
                    b"HTTP/1.0 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n\r\n\
                <!DOCTYPE html>\
                <html>\
                <head>\
                    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no\">\
                    <title>ESP32-S3 Hardware Debug</title>\
                    <style>\
                        body { text-align: center; font-family: monospace, sans-serif; margin-top: 20px; user-select: none; }\
                        .debug-panel { display: inline-block; text-align: left; background: #1e1e1e; color: #00ff88; padding: 12px 16px; border-radius: 8px; margin-bottom: 16px; font-size: 14px; line-height: 1.6; }\
                        .row { margin: 8px 0; }\
                        button { width: 100px; height: 55px; font-size: 16px; border-radius: 8px; cursor: pointer; margin: 4px; background: #e0e0e0; border: 1px solid #888; touch-action: none; }\
                        button:active { background: #bbb; }\
                        .relay-on { background: #ffcccc; border-color: #c00; width: 130px; }\
                        .relay-off { background: #ccffcc; border-color: #080; width: 130px; }\
                    </style>\
                </head>\
                <body>\
                    <h2>ESP32-S3 Hardware Debug</h2>\
                    <div class=\"debug-panel\" id=\"dbg\">Loading sensors...</div>\
                    <div class=\"row\">\
                        <button class=\"relay-on\" onclick=\"sendCmd('relay_on')\">Relay ON (13)</button>\
                        <button class=\"relay-off\" onclick=\"sendCmd('relay_off')\">Relay OFF (13)</button>\
                    </div>\
                    <div class=\"row\">\
                        <button class=\"ctrl\" data-cmd=\"forward\">Forward</button>\
                    </div>\
                    <div class=\"row\">\
                        <button class=\"ctrl\" data-cmd=\"left\">Left</button>\
                        <button onclick=\"sendCmd('stop')\">Stop</button>\
                        <button class=\"ctrl\" data-cmd=\"right\">Right</button>\
                    </div>\
                    <div class=\"row\">\
                        <button class=\"ctrl\" data-cmd=\"backward\">Backward</button>\
                    </div>\
                    <script>\
                        function sendCmd(cmd) { fetch('/' + cmd); }\
                        document.querySelectorAll('.ctrl').forEach(btn => {\
                            let cmd = btn.getAttribute('data-cmd');\
                            let startMove = (e) => { e.preventDefault(); sendCmd(cmd); };\
                            let stopMove = (e) => { e.preventDefault(); sendCmd('stop'); };\
                            btn.addEventListener('touchstart', startMove, {passive: false});\
                            btn.addEventListener('touchend', stopMove);\
                            btn.addEventListener('touchcancel', stopMove);\
                            btn.addEventListener('mousedown', startMove);\
                            btn.addEventListener('mouseup', stopMove);\
                        });\
                        setInterval(() => {\
                            fetch('/status').then(r => r.text()).then(t => {\
                                document.getElementById('dbg').innerText = t;\
                            }).catch(() => {});\
                        }, 300);\
                    </script>\
                </body>\
                </html>\r\n",
                )
                .await;
            if let Err(e) = r {
                println!("write error: {:?}", e);
            }
        } else if req_path == "status" {
            struct StackBuf<const N: usize> {
                buf: [u8; N],
                len: usize,
            }

            impl<const N: usize> StackBuf<N> {
                const fn new() -> Self {
                    Self {
                        buf: [0u8; N],
                        len: 0,
                    }
                }
                fn as_bytes(&self) -> &[u8] {
                    &self.buf[..self.len]
                }
            }

            impl<const N: usize> core::fmt::Write for StackBuf<N> {
                fn write_str(&mut self, s: &str) -> core::fmt::Result {
                    let bytes = s.as_bytes();
                    let to_copy = bytes.len().min(N.saturating_sub(self.len));
                    self.buf[self.len..self.len + to_copy].copy_from_slice(&bytes[..to_copy]);
                    self.len += to_copy;
                    Ok(())
                }
            }

            let relay_state = if RELAY_ON.load(Ordering::Relaxed) {
                "ON"
            } else {
                "OFF"
            };
            let dist = SONIC_DISTANCE_CM.load(Ordering::Relaxed);
            let obs = if OBSTACLE_RAW_HIGH.load(Ordering::Relaxed) {
                "HIGH"
            } else {
                "LOW"
            };
            let trk = if TRACKING_RAW_HIGH.load(Ordering::Relaxed) {
                "HIGH"
            } else {
                "LOW"
            };

            let mut status_buf = StackBuf::<160>::new();
            if dist == u32::MAX {
                let _ = core::fmt::Write::write_fmt(
                    &mut status_buf,
                    format_args!(
                        "Relay(GPIO13): {}\nSonic(GPIO9/10): Timeout/NC\nObstacle(GPIO11): {}\nTracking(GPIO12): {}",
                        relay_state, obs, trk
                    ),
                );
            } else {
                let _ = core::fmt::Write::write_fmt(
                    &mut status_buf,
                    format_args!(
                        "Relay(GPIO13): {}\nSonic(GPIO9/10): {} cm\nObstacle(GPIO11): {}\nTracking(GPIO12): {}",
                        relay_state, dist, obs, trk
                    ),
                );
            }

            let _ = socket
                .write_all(b"HTTP/1.0 200 OK\r\nContent-Type: text/plain; charset=utf-8\r\n\r\n")
                .await;
            let _ = socket.write_all(status_buf.as_bytes()).await;
        } else if req_path == "cmd" {
            // 針對控制指令，只需簡單回傳 200 OK，避免瀏覽器頁面跳轉
            if let Err(e) = socket.write_all(b"HTTP/1.0 200 OK\r\n\r\nOK").await {
                println!("write error: {:?}", e);
            }
        } else {
            // 處理 favicon 等其他雜項請求
            let _ = socket.write_all(b"HTTP/1.0 404 Not Found\r\n\r\n").await;
        }

        let r = socket.flush().await;
        if let Err(e) = r {
            println!("flush error: {:?}", e);
        }
        Timer::after(Duration::from_millis(1000)).await;
        socket.close();
        Timer::after(Duration::from_millis(1000)).await;
        socket.abort();
    }
}

#[embassy_executor::task]
async fn hardware_debug_task(
    mut relay: RelayModule<'static>,
    mut l298n: L298NDriver<'static>,
    mut sonic: UltrasonicSensor<'static>,
    obstacle: ObstacleSensor<'static>,
    tracking: TrackingSensor<'static>,
) {
    let mut tick_count: u32 = 0;

    loop {
        // 1. 更新繼電器狀態 (GPIO13)
        let target_relay = RELAY_ON.load(Ordering::Relaxed);
        if relay.is_on() != target_relay {
            relay.set_state(target_relay);
        }

        // 2. 更新 L298N 馬達輸出 (GPIO4, 5, 6, 7)
        let cmd = MOTOR_CMD.load(Ordering::Relaxed);
        l298n.apply_cmd(cmd);

        // 3. 讀取避障與循跡感測器原始電位 (GPIO11, GPIO12)
        let obs_high = obstacle.is_raw_high();
        let trk_high = tracking.is_raw_high();
        OBSTACLE_RAW_HIGH.store(obs_high, Ordering::Relaxed);
        TRACKING_RAW_HIGH.store(trk_high, Ordering::Relaxed);

        // 預留循跡模組邏輯接口呼叫
        tracking.process_tracking_stub();

        // 4. 每 100ms 量測一次超音波距離 (GPIO9, 10)
        if tick_count % 2 == 0 {
            match sonic.measure_cm().await {
                Some(cm) => SONIC_DISTANCE_CM.store(cm, Ordering::Relaxed),
                None => SONIC_DISTANCE_CM.store(u32::MAX, Ordering::Relaxed),
            }
        }

        // 5. 每 1 秒印出一次序列埠 Debug 資訊 (50ms * 20 = 1000ms)
        if tick_count % 20 == 0 {
            let dist = SONIC_DISTANCE_CM.load(Ordering::Relaxed);
            println!(
                "[DEBUG] Relay(13)={} | Sonic(9/10)={}cm | Obstacle(11)={} | Tracking(12)={}",
                if relay.is_on() { "ON" } else { "OFF" },
                if dist == u32::MAX { 0 } else { dist },
                if obs_high { "HIGH" } else { "LOW" },
                if trk_high { "HIGH" } else { "LOW" },
            );
        }

        tick_count = tick_count.wrapping_add(1);
        Timer::after(Duration::from_millis(50)).await;
    }
}

#[embassy_executor::task]
async fn run_dhcp(stack: Stack<'static>, gw_ip_addr: &'static str) {
    use core::net::{Ipv4Addr, SocketAddrV4};

    use edge_dhcp::{
        io::{self, DEFAULT_SERVER_PORT},
        server::{Server, ServerOptions},
    };
    use edge_nal::UdpBind;
    use edge_nal_embassy::{Udp, UdpBuffers};

    let ip = Ipv4Addr::from_str(gw_ip_addr).expect("dhcp task failed to parse gw ip");

    let mut buf = [0u8; 1500];

    let mut gw_buf = [Ipv4Addr::UNSPECIFIED];

    let buffers = UdpBuffers::<3, 1024, 1024, 10>::new();
    let unbound_socket = Udp::new(stack, &buffers);
    let mut bound_socket = unbound_socket
        .bind(core::net::SocketAddr::V4(SocketAddrV4::new(
            Ipv4Addr::UNSPECIFIED,
            DEFAULT_SERVER_PORT,
        )))
        .await
        .unwrap();

    loop {
        _ = io::server::run(
            &mut Server::<_, 64>::new_with_et(ip),
            &ServerOptions::new(ip, Some(&mut gw_buf)),
            &mut bound_socket,
            &mut buf,
        )
        .await
        .inspect_err(|e| log::warn!("DHCP server error: {e:?}"));
        Timer::after(Duration::from_millis(500)).await;
    }
}

#[embassy_executor::task]
async fn connection(controller: WifiController<'static>) {
    println!("start connection task");
    loop {
        let ev = controller
            .wait_for_access_point_connected_event_async()
            .await;
        match ev {
            Ok(esp_radio::wifi::ap::EventInfo::Connected(info)) => {
                println!("Station connected: {:?}", info);
            }
            Ok(esp_radio::wifi::ap::EventInfo::Disconnected(info)) => {
                println!("Station disconnected: {:?}", info);
            }
            _ => (),
        }
        Timer::after(Duration::from_millis(5000)).await
    }
}

#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, Interface>) {
    runner.run().await
}
