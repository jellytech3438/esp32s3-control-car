use esp_hal::gpio::Output;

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
}

impl<'d> L298NDriver<'d> {
    pub fn new(in1: Output<'d>, in2: Output<'d>, in3: Output<'d>, in4: Output<'d>) -> Self {
        Self { in1, in2, in3, in4 }
    }

    pub fn apply_cmd(&mut self, cmd: u8) {
        match cmd {
            CMD_FORWARD => {
                self.in1.set_high();
                self.in2.set_low();
                self.in3.set_high();
                self.in4.set_low();
            }
            CMD_BACKWARD => {
                self.in1.set_low();
                self.in2.set_high();
                self.in3.set_low();
                self.in4.set_high();
            }
            CMD_LEFT => {
                self.in1.set_high();
                self.in2.set_low();
                self.in3.set_low();
                self.in4.set_high();
            }
            CMD_RIGHT => {
                self.in1.set_low();
                self.in2.set_high();
                self.in3.set_high();
                self.in4.set_low();
            }
            _ => {
                self.in1.set_low();
                self.in2.set_low();
                self.in3.set_low();
                self.in4.set_low();
            }
        }
    }
}
