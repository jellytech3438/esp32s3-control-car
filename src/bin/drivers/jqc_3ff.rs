use esp_hal::gpio::Output;

pub struct RelayModule<'d> {
    pin: Output<'d>,
    is_on: bool,
}

impl<'d> RelayModule<'d> {
    pub fn new(pin: Output<'d>) -> Self {
        Self { pin, is_on: false }
    }

    pub fn set_state(&mut self, on: bool) {
        self.is_on = on;
        if on {
            // 注意：若你的繼電器模組是「低電位觸發 (Low-level trigger)」，請將 set_high 與 set_low 對調
            self.pin.set_low();
        } else {
            self.pin.set_high();
        }
    }

    pub fn is_on(&self) -> bool {
        self.is_on
    }
}
