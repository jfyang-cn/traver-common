use std::collections::VecDeque;

use crate::time::Timestamp;
use super::TimedPointCloud;

/// 按 `start_stamp` 升序维护的带时间戳点云缓冲，用于下游激光雷达去畸变流水线。
pub struct TimedPointCloudBuffer {
    max_len: usize,
    max_age_ns: Option<i128>,
    queue: VecDeque<TimedPointCloud>,
}

impl TimedPointCloudBuffer {
    /// 创建仅限制最大帧数的 `TimedPointCloudBuffer`。
    pub fn new(max_len: usize) -> Self {
        Self {
            max_len,
            max_age_ns: None,
            queue: VecDeque::with_capacity(max_len),
        }
    }

    /// 创建同时限制最大帧数与最大保留时长（纳秒）的 `TimedPointCloudBuffer`。
    pub fn with_max_age_ns(max_len: usize, max_age_ns: i64) -> Self {
        Self {
            max_len,
            max_age_ns: Some(max_age_ns.max(0) as i128),
            queue: VecDeque::with_capacity(max_len),
        }
    }

    /// 压入一帧带时间戳点云，保持内部按 `start_stamp` 升序排列。
    ///
    /// - 单调递增时走 `push_back` 快路径。
    /// - 乱序时若仍在保留窗口内则按 `start_stamp` 插入；若早于保留窗口则记录告警并丢弃。
    pub fn push(&mut self, cloud: TimedPointCloud) {
        if self.max_len == 0 {
            return;
        }

        match self.queue.back() {
            None => self.queue.push_back(cloud),
            Some(last) if cloud.start_stamp >= last.start_stamp => {
                self.queue.push_back(cloud);
            }
            Some(last) => {
                if let Some(max_age_ns) = self.max_age_ns {
                    if let Some(age) = last.start_stamp.duration_since(cloud.start_stamp) {
                        if age > max_age_ns {
                            log::warn!(
                                "dropping out-of-order TimedPointCloud older than retention window: start_ns={}, latest_ns={}",
                                cloud.start_stamp.to_nanos(),
                                last.start_stamp.to_nanos()
                            );
                            return;
                        }
                    }
                }
                let idx = self
                    .queue
                    .partition_point(|c| c.start_stamp <= cloud.start_stamp);
                self.queue.insert(idx, cloud);
            }
        }

        self.trim();
    }

    /// 弹出最早的一帧点云。
    pub fn pop_front(&mut self) -> Option<TimedPointCloud> {
        self.queue.pop_front()
    }

    /// 取出所有 `end_stamp <= stamp` 的点云帧（按原有顺序）。
    pub fn take_before(&mut self, stamp: Timestamp) -> Vec<TimedPointCloud> {
        let mut out = Vec::new();
        while let Some(front) = self.queue.front() {
            if front.end_stamp <= stamp {
                out.push(self.queue.pop_front().unwrap());
            } else {
                break;
            }
        }
        out
    }

    /// 返回最新一帧点云的引用（避免深拷贝点云数据）。
    pub fn latest(&self) -> Option<&TimedPointCloud> {
        self.queue.back()
    }

    /// 当前缓存的帧数量。
    pub fn len(&self) -> usize {
        self.queue.len()
    }

    /// 缓冲区是否为空。
    pub fn is_empty(&self) -> bool {
        self.queue.is_empty()
    }

    /// 取出所有点云并清空缓冲区。
    pub fn drain(&mut self) -> Vec<TimedPointCloud> {
        self.queue.drain(..).collect()
    }

    /// 清空缓冲区。
    pub fn clear(&mut self) {
        self.queue.clear();
    }

    fn trim(&mut self) {
        if let Some(max_age_ns) = self.max_age_ns {
            if let Some(latest_stamp) = self.queue.back().map(|c| c.start_stamp) {
                while let Some(front) = self.queue.front() {
                    match latest_stamp.duration_since(front.start_stamp) {
                        Some(age) if age > max_age_ns => {
                            self.queue.pop_front();
                        }
                        _ => break,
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

    fn cloud(start_ns: u32, end_ns: u32) -> TimedPointCloud {
        TimedPointCloud {
            points: Vec::new(),
            start_stamp: Timestamp::new(100, start_ns),
            end_stamp: Timestamp::new(100, end_ns),
        }
    }

    #[test]
    fn push_latest_pop_and_clear() {
        let mut buf = TimedPointCloudBuffer::new(10);
        assert!(buf.is_empty());
        assert!(buf.latest().is_none());

        buf.push(cloud(100, 150));
        buf.push(cloud(200, 250));
        buf.push(cloud(300, 350));

        assert_eq!(buf.len(), 3);
        assert_eq!(buf.latest().unwrap().start_stamp.nanosec, 300);

        let first = buf.pop_front().unwrap();
        assert_eq!(first.start_stamp.nanosec, 100);
        assert_eq!(buf.len(), 2);

        buf.clear();
        assert!(buf.is_empty());
    }

    #[test]
    fn trim_and_out_of_order_handling() {
        let mut len_buf = TimedPointCloudBuffer::new(2);
        len_buf.push(cloud(10, 20));
        len_buf.push(cloud(30, 40));
        len_buf.push(cloud(50, 60));

        assert_eq!(len_buf.len(), 2);
        assert_eq!(len_buf.pop_front().unwrap().start_stamp.nanosec, 30);
        assert_eq!(len_buf.pop_front().unwrap().start_stamp.nanosec, 50);

        let mut age_buf = TimedPointCloudBuffer::with_max_age_ns(10, 25);
        age_buf.push(cloud(10, 15));
        age_buf.push(cloud(20, 25));
        age_buf.push(cloud(40, 45));

        // 10 早于 latest(40) - 25 = 15，被裁剪
        let starts: Vec<u32> = age_buf.drain().into_iter().map(|c| c.start_stamp.nanosec).collect();
        assert_eq!(starts, vec![20, 40]);

        age_buf.push(cloud(20, 25));
        age_buf.push(cloud(40, 45));
        // 乱序但在保留窗口内：插入到 20 和 40 之间
        age_buf.push(cloud(30, 35));
        // 乱序且早于保留窗口：被丢弃
        age_buf.push(cloud(5, 10));

        let starts: Vec<u32> = age_buf.drain().into_iter().map(|c| c.start_stamp.nanosec).collect();
        assert_eq!(starts, vec![20, 30, 40]);
    }

    #[test]
    fn take_before_drains_ready_frames() {
        let mut buf = TimedPointCloudBuffer::new(10);
        buf.push(cloud(100, 150));
        buf.push(cloud(200, 250));
        buf.push(cloud(300, 350));

        let ready = buf.take_before(Timestamp::new(100, 260));
        let ends: Vec<u32> = ready.into_iter().map(|c| c.end_stamp.nanosec).collect();
        assert_eq!(ends, vec![150, 250]);
        assert_eq!(buf.len(), 1);
        assert_eq!(buf.latest().unwrap().start_stamp.nanosec, 300);
    }
}
