use std::collections::VecDeque;

use super::Imu;

/// 按时间戳（纳秒）升序维护的 IMU 环形缓冲，用于点云去畸变区间查询与插值。
pub struct ImuBuffer {
    max_len: usize,
    max_age_ns: Option<i64>,
    queue: VecDeque<Imu>,
}

impl ImuBuffer {
    /// 创建仅限制最大条数的 `ImuBuffer`。
    pub fn new(max_len: usize) -> Self {
        Self {
            max_len,
            max_age_ns: None,
            queue: VecDeque::with_capacity(max_len),
        }
    }

    /// 创建同时限制最大条数与最大保留时长（纳秒）的 `ImuBuffer`。
    pub fn with_max_age_ns(max_len: usize, max_age_ns: i64) -> Self {
        Self {
            max_len,
            max_age_ns: Some(max_age_ns.max(0)),
            queue: VecDeque::with_capacity(max_len),
        }
    }

    /// 压入一帧 IMU 观测数据，保持内部按 `timestamp` 升序排列。
    ///
    /// - 单调递增时走 `push_back` 快路径。
    /// - 乱序时若仍在保留窗口内则按时间戳插入；若早于保留窗口则记录告警并丢弃。
    pub fn push(&mut self, imu: Imu) {
        if self.max_len == 0 {
            return;
        }

        match self.queue.back() {
            None => self.queue.push_back(imu),
            Some(last) if imu.timestamp >= last.timestamp => {
                self.queue.push_back(imu);
            }
            Some(last) => {
                if let Some(max_age_ns) = self.max_age_ns {
                    if last.timestamp.saturating_sub(imu.timestamp) > max_age_ns {
                        log::warn!(
                            "dropping out-of-order IMU sample older than retention window: ts={}, latest={}",
                            imu.timestamp,
                            last.timestamp
                        );
                        return;
                    }
                }
                let idx = self.queue.partition_point(|s| s.timestamp <= imu.timestamp);
                self.queue.insert(idx, imu);
            }
        }

        self.trim();
    }

    /// 查询覆盖 `[start_ns, end_ns]` 的 IMU 样本序列。
    ///
    /// 若缓冲区中存在样本，会额外包含紧邻 `start_ns` 之前和紧邻 `end_ns` 之后的
    /// 边界样本（若可用），方便下游做去畸变线性/SLERP 插值。
    pub fn range(&self, start_ns: i64, end_ns: i64) -> Vec<Imu> {
        if self.queue.is_empty() || start_ns > end_ns {
            return Vec::new();
        }

        let first_in = self.queue.partition_point(|s| s.timestamp < start_ns);
        let lo = first_in.saturating_sub(1);

        let first_after = self.queue.partition_point(|s| s.timestamp <= end_ns);
        let hi = (first_after + 1).min(self.queue.len());

        self.queue.iter().skip(lo).take(hi - lo).copied().collect()
    }

    /// 返回最新一帧 IMU 数据。
    pub fn latest(&self) -> Option<Imu> {
        self.queue.back().copied()
    }

    /// 当前缓存的样本数量。
    pub fn len(&self) -> usize {
        self.queue.len()
    }

    /// 缓冲区是否为空。
    pub fn is_empty(&self) -> bool {
        self.queue.is_empty()
    }

    /// 清空缓冲区。
    pub fn clear(&mut self) {
        self.queue.clear();
    }

    fn trim(&mut self) {
        if let Some(max_age_ns) = self.max_age_ns {
            if let Some(latest_ts) = self.queue.back().map(|s| s.timestamp) {
                while let Some(front) = self.queue.front() {
                    if latest_ts.saturating_sub(front.timestamp) > max_age_ns {
                        self.queue.pop_front();
                    } else {
                        break;
                    }
                }
            }
        }

        while self.queue.len() > self.max_len {
            self.queue.pop_front();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Vector3;

    fn sample(ts_ns: i64) -> Imu {
        Imu::raw(
            ts_ns,
            Vector3::new(0.0, 0.0, ts_ns as f64),
            Vector3::new(0.0, 0.0, 9.81),
        )
    }

    #[test]
    fn monotonic_push_and_basic_queries() {
        let mut buf = ImuBuffer::new(10);
        assert!(buf.is_empty());
        assert_eq!(buf.latest(), None);

        buf.push(sample(100));
        buf.push(sample(200));
        buf.push(sample(300));

        assert_eq!(buf.len(), 3);
        assert!(!buf.is_empty());
        assert_eq!(buf.latest().unwrap().timestamp, 300);

        buf.clear();
        assert!(buf.is_empty());
        assert_eq!(buf.len(), 0);
    }

    #[test]
    fn trim_by_max_len_and_max_age_ns() {
        let mut len_buf = ImuBuffer::new(3);
        for ts in [10, 20, 30, 40, 50] {
            len_buf.push(sample(ts));
        }
        assert_eq!(len_buf.len(), 3);
        let ts: Vec<i64> = len_buf.range(0, 100).into_iter().map(|s| s.timestamp).collect();
        assert_eq!(ts, vec![30, 40, 50]);

        let mut age_buf = ImuBuffer::with_max_age_ns(10, 25);
        for ts in [10, 20, 30, 40] {
            age_buf.push(sample(ts));
        }
        let ts: Vec<i64> = age_buf.range(0, 100).into_iter().map(|s| s.timestamp).collect();
        assert_eq!(ts, vec![20, 30, 40]);

        // 乱序但仍在保留窗口内：按时间戳插入
        age_buf.push(sample(25));
        let ts: Vec<i64> = age_buf.range(0, 100).into_iter().map(|s| s.timestamp).collect();
        assert_eq!(ts, vec![20, 25, 30, 40]);

        // 乱序且早于保留窗口：被丢弃
        age_buf.push(sample(5));
        let ts: Vec<i64> = age_buf.range(0, 100).into_iter().map(|s| s.timestamp).collect();
        assert_eq!(ts, vec![20, 25, 30, 40]);
    }

    #[test]
    fn range_includes_bracketing_samples() {
        let mut buf = ImuBuffer::new(10);
        for ts in [100, 200, 300, 400] {
            buf.push(sample(ts));
        }

        let got: Vec<i64> = buf
            .range(150, 350)
            .into_iter()
            .map(|s| s.timestamp)
            .collect();
        assert_eq!(got, vec![100, 200, 300, 400]);

        let got_inner: Vec<i64> = buf
            .range(210, 290)
            .into_iter()
            .map(|s| s.timestamp)
            .collect();
        assert_eq!(got_inner, vec![200, 300]);

        let got_left_edge: Vec<i64> = buf
            .range(50, 150)
            .into_iter()
            .map(|s| s.timestamp)
            .collect();
        assert_eq!(got_left_edge, vec![100, 200]);

        let got_right_edge: Vec<i64> = buf
            .range(350, 500)
            .into_iter()
            .map(|s| s.timestamp)
            .collect();
        assert_eq!(got_right_edge, vec![300, 400]);

        assert!(buf.range(300, 200).is_empty());
    }
}
