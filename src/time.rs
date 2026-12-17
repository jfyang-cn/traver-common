use std::time::{SystemTime, UNIX_EPOCH};

/// 获取当前 Unix 时间戳，单位秒
pub fn current_timestamp() -> Result<f64, std::time::SystemTimeError> {
    Ok(SystemTime::now()
        .duration_since(UNIX_EPOCH)?
        .as_secs_f64())
}

pub fn now_nanoseconds_system() -> i64 {
    match SystemTime::now().duration_since(UNIX_EPOCH) {
        Ok(dur) => dur.as_nanos().min(i64::MAX as u128) as i64,
        Err(err) => -(err.duration().as_nanos().min(i64::MAX as u128) as i64),
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Timestamp {
    pub sec: i64,
    pub nanosec: u32,
}

impl Timestamp {
    pub fn default() -> Self {
        Self {
            sec: 0,
            nanosec: 0,
        }
    }
    pub fn new(sec: i64, nanosec: u32) -> Self {
        assert!(nanosec < 1_000_000_000);

        Self { sec, nanosec }
    }

    pub fn to_nanos(self) -> i128 {
        self.sec as i128 * 1_000_000_000
            + self.nanosec as i128
    }

    pub fn duration_since(self, earlier: Self) -> Option<i128> {
        let delta = self.to_nanos() - earlier.to_nanos();
        (delta >= 0).then_some(delta)
    }

    pub fn to_f64(self) -> f64 {
        self.sec as f64 + self.nanosec as f64 / 1_000_000_000.0
    }
}
