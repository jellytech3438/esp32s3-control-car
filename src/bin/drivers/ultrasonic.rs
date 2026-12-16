use embassy_time::{Duration, Instant, Timer};
use esp_hal::gpio::{Input, Output};

pub struct UltrasonicSensor<'d> {
    trig: Output<'d>,
    echo: Input<'d>,
}

impl<'d> UltrasonicSensor<'d> {
    pub fn new(trig: Output<'d>, echo: Input<'d>) -> Self {
        Self { trig, echo }
    }

    /// 量測距離（公分），附帶超時保護避免未接感測器時卡死系統
    pub async fn measure_cm(&mut self) -> Option<u32> {
        self.trig.set_low();
        Timer::after(Duration::from_micros(2)).await;
        self.trig.set_high();
        Timer::after(Duration::from_micros(10)).await;
        self.trig.set_low();

        // 等待 Echo 變為 High（最多等 5ms）
        let wait_high_start = Instant::now();
        while self.echo.is_low() {
            if wait_high_start.elapsed() > Duration::from_millis(5) {
                return None;
            }
        }

        // 計算 Echo 維持 High 的時間（最多等 25ms，約 4 公尺）
        let pulse_start = Instant::now();
        while self.echo.is_high() {
            if pulse_start.elapsed() > Duration::from_millis(25) {
                return None;
            }
        }

        let duration_us = pulse_start.elapsed().as_micros() as u32;
        // 聲速換算：時間(us) / 58 = 距離(cm)
        Some(duration_us / 58)
    }
}
