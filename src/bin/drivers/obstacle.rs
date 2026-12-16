use esp_hal::gpio::Input;

pub struct ObstacleSensor<'d> {
    pin: Input<'d>,
}

impl<'d> ObstacleSensor<'d> {
    pub fn new(pin: Input<'d>) -> Self {
        Self { pin }
    }

    /// 讀取原始腳位電位（Debug 用）
    pub fn is_raw_high(&self) -> bool {
        self.pin.is_high()
    }

    /// TODO: 日後可依模組特性（Low 觸發或 High 觸發）定義避障判斷邏輯
    pub fn is_obstacle_stub(&self) -> bool {
        self.pin.is_low()
    }
}
