use std::collections::VecDeque;
use std::sync::RwLock;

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
