use esp_hal::gpio::Input;

pub struct TrackingSensor<'d> {
    pin: Input<'d>,
}

impl<'d> TrackingSensor<'d> {
    pub fn new(pin: Input<'d>) -> Self {
        Self { pin }
    }

    /// 讀取原始腳位電位（Debug 用）
    pub fn is_raw_high(&self) -> bool {
        self.pin.is_high()
    }

    /// TODO: 預留循跡模組功能接口，日後在此實作黑線偵測與轉向演算法
    pub fn process_tracking_stub(&self) {
        let _raw = self.pin.is_high();
    }
}
