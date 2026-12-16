use esp_hal::{
    gpio::Output,
    ledc::{
        channel::{Channel, ChannelIFace},
        LowSpeed,
    },
};

pub const CMD_STOP: u8 = 0;
pub const CMD_FORWARD: u8 = 1;
pub const CMD_BACKWARD: u8 = 2;
pub const CMD_LEFT: u8 = 3;
pub const CMD_RIGHT: u8 = 4;

pub struct L298NDriver<'d> {
    in1: Output<'d>,
    in2: Output<'d>,
    in3: Output<'d>,
    in4: Output<'d>,
    ena: Channel<'d, LowSpeed>,
    enb: Channel<'d, LowSpeed>,
    last_duty_a: u8,
    last_duty_b: u8,
    /// 左右馬達速差補償 (-20..=20)：若直行會偏左，調小右輪或調大左輪
    trim_a: i8,
    trim_b: i8,
}
impl<'d> L298NDriver<'d> {
    pub fn new(
        in1: Output<'d>,
        in2: Output<'d>,
        in3: Output<'d>,
        in4: Output<'d>,
        ena: Channel<'d, LowSpeed>,
        enb: Channel<'d, LowSpeed>,
    ) -> Self {
        Self {
            in1,
            in2,
            in3,
            in4,
            ena,
            enb,
            last_duty_a: 0,
            last_duty_b: 0,
            trim_a: 0,
            trim_b: 0,
        }
    }

    /// 設定左右輪速差微調百分比（預設皆為 0）
    pub fn with_trim(mut self, trim_a: i8, trim_b: i8) -> Self {
        self.trim_a = trim_a;
        self.trim_b = trim_b;
        self
    }

    fn set_pwm_duties(&mut self, duty_a: u8, duty_b: u8) {
        if duty_a != self.last_duty_a {
            let _ = self.ena.set_duty(duty_a);
            self.last_duty_a = duty_a;
        }
        if duty_b != self.last_duty_b {
            let _ = self.enb.set_duty(duty_b);
            self.last_duty_b = duty_b;
        }
    }

    /// 依指令與目標速度百分比 (0..=100) 控制馬達方向與轉速
    pub fn apply_cmd(&mut self, cmd: u8, speed_pct: u8) {
        let base = speed_pct.min(100) as i16;
        let duty_a = (base + self.trim_a as i16).clamp(0, 100) as u8;
        let duty_b = (base + self.trim_b as i16).clamp(0, 100) as u8;

        match cmd {
            CMD_FORWARD => {
                self.in1.set_high();
                self.in2.set_low();
                self.in3.set_high();
                self.in4.set_low();
                self.set_pwm_duties(duty_a, duty_b);
            }
            CMD_BACKWARD => {
                self.in1.set_low();
                self.in2.set_high();
                self.in3.set_low();
                self.in4.set_high();
                self.set_pwm_duties(duty_a, duty_b);
            }
            CMD_LEFT => {
                self.in1.set_high();
                self.in2.set_low();
                self.in3.set_low();
                self.in4.set_high();
                self.set_pwm_duties(duty_a, duty_b);
            }
            CMD_RIGHT => {
                self.in1.set_low();
                self.in2.set_high();
                self.in3.set_high();
                self.in4.set_low();
                self.set_pwm_duties(duty_a, duty_b);
            }
            _ => {
                self.in1.set_low();
                self.in2.set_low();
                self.in3.set_low();
                self.in4.set_low();
                self.set_pwm_duties(0, 0);
            }
        }
    }
}
