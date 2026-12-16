use esp_hal::gpio::Input;

/// D0 數位輸出的觸發極性
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum D0Trigger {
    /// 偵測到障礙物時 D0 輸出 LOW（IRS-180 預設）
    ActiveLow,
    /// 偵測到障礙物時 D0 輸出 HIGH
    ActiveHigh,
}

/// 避障感測器確認狀態
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ObstacleState {
    Clear,
    Blocked,
}

/// IRS-180 數位避障感測器驅動 (D0)
pub struct ObstacleSensor<'d> {
    d0: Input<'d>,
    trigger: D0Trigger,
    debounce_cnt: u8,
    state: ObstacleState,
}

impl<'d> ObstacleSensor<'d> {
    /// 去彈跳門檻（20ms 週期 × 3 = 60ms 確認）
    const DEBOUNCE_MAX: u8 = 3;

    /// 使用 IRS-180 預設 D0 邏輯（遇障礙輸出 LOW）初始化
    pub fn new_irs180(d0: Input<'d>) -> Self {
        Self::new(d0, D0Trigger::ActiveLow)
    }

    /// 自訂 D0 觸發極性初始化
    pub fn new(d0: Input<'d>, trigger: D0Trigger) -> Self {
        Self {
            d0,
            trigger,
            debounce_cnt: 0,
            state: ObstacleState::Clear,
        }
    }

    /// 讀取 D0 腳位原始電位（Debug 檢查接線用）
    pub fn raw_d0_is_high(&self) -> bool {
        self.d0.is_high()
    }

    /// 讀取當前 D0 是否處於即時觸發電位（未經去彈跳）
    fn is_d0_triggered(&self) -> bool {
        match self.trigger {
            D0Trigger::ActiveLow => self.d0.is_low(),
            D0Trigger::ActiveHigh => self.d0.is_high(),
        }
    }

    /// 每 20ms 呼叫一次：讀取 D0 並更新去彈跳後的避障狀態
    pub fn update(&mut self) -> ObstacleState {
        if self.is_d0_triggered() {
            if self.debounce_cnt < Self::DEBOUNCE_MAX {
                self.debounce_cnt += 1;
            }
        } else if self.debounce_cnt > 0 {
            self.debounce_cnt -= 1;
        }

        if self.debounce_cnt >= Self::DEBOUNCE_MAX {
            self.state = ObstacleState::Blocked;
        } else if self.debounce_cnt == 0 {
            self.state = ObstacleState::Clear;
        }

        self.state
    }

    pub fn state(&self) -> ObstacleState {
        self.state
    }

    pub fn is_blocked(&self) -> bool {
        self.state == ObstacleState::Blocked
    }
}

