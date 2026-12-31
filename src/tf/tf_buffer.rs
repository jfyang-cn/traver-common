use std::collections::VecDeque;
use std::sync::RwLock;
use std::time::Duration;

use nalgebra::Isometry3;

use crate::time::Timestamp;

pub struct TfBuffer {
    transforms: RwLock<VecDeque<(Timestamp, Isometry3<f64>)>>,
    capacity: usize,
    parent: String,
    child: String,
}

impl TfBuffer {
    pub fn new(capacity: usize, parent: &str, child: &str) -> Self {
        Self {
            transforms: RwLock::new(VecDeque::with_capacity(capacity)),
            capacity,
            parent: parent.to_string(),
            child: child.to_string(),
        }
    }

    /// 保存 T_parent_child
    pub fn push_frame(
        &self,
        timestamp: Timestamp,
        parent: &str,
        child: &str,
        transform: Isometry3<f64>,
    ) {
        if parent != self.parent || child != self.child {
            return;
        }

        self.push(timestamp, transform);
    }

    /// 保存 T_parent_child
    pub fn push(
        &self,
        timestamp: Timestamp,
        transform: Isometry3<f64>,
    ) {
        let mut guard = self.transforms.write().unwrap();

        guard.push_back((timestamp, transform));

        while guard.len() > self.capacity {
            guard.pop_front();
        }
    }

    /// 查询 timestamp 对应的 parent -> child
    ///
    /// 返回 timestamp 之前最近的一帧。
    pub fn lookup(
        &self,
        timestamp: Timestamp,
    ) -> Option<Isometry3<f64>> {
        let guard = self.transforms.read().unwrap();

        guard
            .iter()
            .rev()
            .find(|(t, _)| *t <= timestamp)
            .map(|(_, transform)| *transform)
    }

    /// 查询 timestamp 对应的 parent -> child（带最大时间容差）。
    ///
    /// 返回 timestamp 之前最近的一帧；若时间差超过 `max_dt` 则返回 `None`。
    pub fn lookup_with_tolerance(
        &self,
        timestamp: Timestamp,
        max_dt: Duration,
    ) -> Option<Isometry3<f64>> {
        let guard = self.transforms.read().unwrap();
        let max_dt_ns = max_dt.as_nanos();

        let (ts, transform) = guard.iter().rev().find(|(t, _)| *t <= timestamp)?;
        let dt_ns = timestamp.duration_since(*ts)?;

        if dt_ns >= 0 && (dt_ns as u128) <= max_dt_ns {
            Some(*transform)
        } else {
            None
        }
    }

    /// 获取最新位姿及其原始时间戳。
    pub fn latest(&self) -> Option<(Timestamp, Isometry3<f64>)> {
        let guard = self.transforms.read().unwrap();

        guard
            .back()
            .map(|(timestamp, transform)| (*timestamp, *transform))
    }

    /// 从 TransformStamped 转换后的数据插入 TF
    pub fn push_transform(
        &self,
        parent: &str,
        child: &str,
        timestamp: Timestamp,
        transform: &Isometry3<f64>,
    ) {
        if parent != self.parent || child != self.child {
            return;
        }

        self.push(timestamp, *transform);
    }

    pub fn parent(&self) -> String {
        self.parent.clone()
    }

    pub fn child(&self) -> String {
        self.child.clone()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn iso_x(x: f64) -> Isometry3<f64> {
        Isometry3::translation(x, 0.0, 0.0)
    }

    #[test]
    fn lookup_with_tolerance_exact_match() {
        let buf = TfBuffer::new(10, "map", "base_link");
        buf.push(Timestamp::new(10, 500_000_000), iso_x(1.0));

        let got = buf.lookup_with_tolerance(Timestamp::new(10, 500_000_000), Duration::ZERO);
        assert_eq!(got, Some(iso_x(1.0)));
    }

    #[test]
    fn lookup_with_tolerance_older_frame_within_max_dt() {
        let buf = TfBuffer::new(10, "map", "base_link");
        buf.push(Timestamp::new(10, 100_000_000), iso_x(1.0));
        buf.push(Timestamp::new(10, 200_000_000), iso_x(2.0));

        let got = buf.lookup_with_tolerance(
            Timestamp::new(10, 250_000_000),
            Duration::from_millis(50),
        );
        assert_eq!(got, Some(iso_x(2.0)));
    }

    #[test]
    fn lookup_with_tolerance_older_frame_exceeds_max_dt() {
        let buf = TfBuffer::new(10, "map", "base_link");
        buf.push(Timestamp::new(10, 100_000_000), iso_x(1.0));

        let got = buf.lookup_with_tolerance(
            Timestamp::new(10, 200_000_000),
            Duration::from_millis(50),
        );
        assert_eq!(got, None);
    }

    #[test]
    fn lookup_with_tolerance_only_newer_frames_available() {
        let buf = TfBuffer::new(10, "map", "base_link");
        buf.push(Timestamp::new(10, 500_000_000), iso_x(3.0));

        let got = buf.lookup_with_tolerance(
            Timestamp::new(10, 400_000_000),
            Duration::from_secs(10),
        );
        assert_eq!(got, None);
    }
}
