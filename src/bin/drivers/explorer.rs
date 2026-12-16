use super::{ObstacleState, CMD_BACKWARD, CMD_FORWARD, CMD_LEFT, CMD_RIGHT, CMD_STOP};

/// 自主探索狀態機的目前階段（可用於網頁與序列埠 Debug）
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExploreState {
    Cruising = 0,     // 前進探索空間
    Braking = 1,      // 遇障煞車緩衝（保護電源與齒輪）
    BackingUp = 2,    // 後退拉開轉向半徑
    TurningLeft = 3,  // 向左旋轉尋找開闊空間
    TurningRight = 4, // 向右旋轉尋找開闊空間
    ResumePause = 5,  // 轉向完成緩衝，準備恢復直行
}

impl ExploreState {
    pub fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Cruising,
            1 => Self::Braking,
            2 => Self::BackingUp,
            3 => Self::TurningLeft,
            4 => Self::TurningRight,
            _ => Self::ResumePause,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Cruising => "CRUISING",
            Self::Braking => "BRAKING",
            Self::BackingUp => "BACKING_UP",
            Self::TurningLeft => "TURNING_L",
            Self::TurningRight => "TURNING_R",
            Self::ResumePause => "RESUME_PAUSE",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TurnDir {
    Left,
    Right,
}

impl TurnDir {
    fn opposite(self) -> Self {
        match self {
            Self::Left => Self::Right,
            Self::Right => Self::Left,
        }
    }
}

/// 自主空間探索與障礙迴避控制器（設計週期：20ms / 50Hz）
pub struct AutoExplorer {
    state: ExploreState,
    state_ticks: u16,
    target_ticks: u16,
    cruise_ticks: u32,
    consecutive_hits: u8,
    turn_dir: TurnDir,
    entropy_counter: u32,
}

impl AutoExplorer {
    // 距離門檻（公分，含 8cm 遲滯防抖）
    const SONIC_DANGER_CM: u32 = 22;
    const SONIC_CLEAR_CM: u32 = 30;

    // 時間常數（單位：tick，1 tick = 20ms）
    const BRAKE_TICKS: u16 = 6; // 120ms 換向煞車
    const RESUME_PAUSE_TICKS: u16 = 5; // 100ms 轉向後緩衝
    const BACKUP_NORMAL_TICKS: u16 = 18; // 360ms 一般後退
    const BACKUP_CORNER_TICKS: u16 = 20; // 400ms 牆角後退
    const BACKUP_ESCAPE_TICKS: u16 = 27; // 540ms 死角脫困後退

    const TURN_NORMAL_TICKS: u16 = 22; // 440ms 一般繞開轉角
    const TURN_CORNER_TICKS: u16 = 32; // 640ms 牆角加大轉角
    const TURN_ESCAPE_TICKS: u16 = 50; // 1000ms 死角 180 度掉頭
    const TURN_MAX_TICKS: u16 = 80; // 1600ms 單次最大旋轉時間上限

    const CLEAR_CRUISE_RESET: u32 = 100; // 連續順暢直行 2.0 秒即解除死角累積

    pub fn new() -> Self {
        Self {
            state: ExploreState::Cruising,
            state_ticks: 0,
            target_ticks: 0,
            cruise_ticks: 0,
            consecutive_hits: 0,
            turn_dir: TurnDir::Right,
            entropy_counter: 0,
        }
    }

    /// 切換進入自動模式時重置狀態
    pub fn reset(&mut self) {
        self.state = ExploreState::Cruising;
        self.state_ticks = 0;
        self.target_ticks = 0;
        self.cruise_ticks = 0;
        self.consecutive_hits = 0;
    }

    pub fn state(&self) -> ExploreState {
        self.state
    }

    pub fn consecutive_hits(&self) -> u8 {
        self.consecutive_hits
    }

    /// 判斷前方是否觸發危險避障
    fn is_danger(ir: ObstacleState, sonic_cm: Option<u32>) -> bool {
        let sonic_hit = matches!(sonic_cm, Some(cm) if cm < Self::SONIC_DANGER_CM);
        ir == ObstacleState::Blocked || sonic_hit
    }

    /// 判斷前方是否已完全開闊（採用較高距離門檻做遲滯濾波）
    fn is_path_clear(ir: ObstacleState, sonic_cm: Option<u32>) -> bool {
        let sonic_clear = match sonic_cm {
            Some(cm) => cm > Self::SONIC_CLEAR_CM,
            None => true, // 超音波未接或超時（遠於最大距離）視為無阻擋
        };
        ir == ObstacleState::Clear && sonic_clear
    }

    /// 計算本次避障的方向與後退／轉向時長
    fn plan_avoidance(&mut self) {
        if self.cruise_ticks >= Self::CLEAR_CRUISE_RESET {
            // 開闊空間行駛超過 2 秒，重置連續碰撞計數，並變化轉向方向增加空間覆蓋率
            self.consecutive_hits = 0;
            if (self.cruise_ticks ^ self.entropy_counter) & 1 == 0 {
                self.turn_dir = self.turn_dir.opposite();
            }
        } else {
            // 短時間內再次遇障：維持同方向加大轉角，避免在牆角左右反覆碰撞
            self.consecutive_hits = self.consecutive_hits.saturating_add(1).min(3);
        }

        self.cruise_ticks = 0;
    }

    fn backup_duration_for_hits(&self) -> u16 {
        match self.consecutive_hits {
            0 => Self::BACKUP_NORMAL_TICKS,
            1 => Self::BACKUP_CORNER_TICKS,
            _ => Self::BACKUP_ESCAPE_TICKS,
        }
    }

    fn min_turn_duration_for_hits(&self) -> u16 {
        match self.consecutive_hits {
            0 => Self::TURN_NORMAL_TICKS,
            1 => Self::TURN_CORNER_TICKS,
            _ => Self::TURN_ESCAPE_TICKS,
        }
    }

    /// 每 20ms 呼叫一次，回傳要送給 L298N 的馬達控制指令
    pub fn step(&mut self, ir: ObstacleState, sonic_cm: Option<u32>) -> u8 {
        self.entropy_counter = self.entropy_counter.wrapping_add(1);
        self.state_ticks = self.state_ticks.saturating_add(1);

        match self.state {
            ExploreState::Cruising => {
                if Self::is_danger(ir, sonic_cm) {
                    self.plan_avoidance();
                    self.state = ExploreState::Braking;
                    self.state_ticks = 0;
                    self.target_ticks = Self::BRAKE_TICKS;
                    CMD_STOP
                } else {
                    self.cruise_ticks = self.cruise_ticks.saturating_add(1);
                    CMD_FORWARD
                }
            }

            ExploreState::Braking => {
                if self.state_ticks >= self.target_ticks {
                    self.state = ExploreState::BackingUp;
                    self.state_ticks = 0;
                    self.target_ticks = self.backup_duration_for_hits();
                    CMD_BACKWARD
                } else {
                    CMD_STOP
                }
            }

            ExploreState::BackingUp => {
                if self.state_ticks >= self.target_ticks {
                    self.state = match self.turn_dir {
                        TurnDir::Left => ExploreState::TurningLeft,
                        TurnDir::Right => ExploreState::TurningRight,
                    };
                    self.state_ticks = 0;
                    self.target_ticks = self.min_turn_duration_for_hits();
                    match self.turn_dir {
                        TurnDir::Left => CMD_LEFT,
                        TurnDir::Right => CMD_RIGHT,
                    }
                } else {
                    CMD_BACKWARD
                }
            }

            ExploreState::TurningLeft | ExploreState::TurningRight => {
                let min_done = self.state_ticks >= self.target_ticks;
                let path_clear = Self::is_path_clear(ir, sonic_cm);

                if min_done && path_clear {
                    // 已轉足角度且前方淨空：進入短暫緩衝再恢復前進
                    if self.consecutive_hits >= 2 {
                        self.consecutive_hits = 0;
                    }
                    self.state = ExploreState::ResumePause;
                    self.state_ticks = 0;
                    self.target_ticks = Self::RESUME_PAUSE_TICKS;
                    CMD_STOP
                } else if self.state_ticks >= Self::TURN_MAX_TICKS {
                    // 旋轉逾時仍被擋住（四周狹窄）：反轉方向並再次後退脫困
                    self.turn_dir = self.turn_dir.opposite();
                    self.consecutive_hits = 2;
                    self.state = ExploreState::Braking;
                    self.state_ticks = 0;
                    self.target_ticks = Self::BRAKE_TICKS;
                    CMD_STOP
                } else if self.state == ExploreState::TurningLeft {
                    CMD_LEFT
                } else {
                    CMD_RIGHT
                }
            }

            ExploreState::ResumePause => {
                if self.state_ticks >= self.target_ticks {
                    // 恢復直行前再檢查一次前方是否安全
                    if Self::is_danger(ir, sonic_cm) {
                        self.plan_avoidance();
                        self.state = ExploreState::BackingUp;
                        self.state_ticks = 0;
                        self.target_ticks = self.backup_duration_for_hits();
                        CMD_BACKWARD
                    } else {
                        self.state = ExploreState::Cruising;
                        self.state_ticks = 0;
                        CMD_FORWARD
                    }
                } else {
                    CMD_STOP
                }
            }
        }
    }
}
