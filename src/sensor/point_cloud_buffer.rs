use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use super::PointCloud;

pub struct PointCloudBuffer {
    capacity: usize,
    queue: Mutex<VecDeque<Arc<PointCloud>>>,
}

impl PointCloudBuffer {
    pub fn new(capacity: usize) -> Self {
        Self {
            capacity,
            queue: Mutex::new(VecDeque::with_capacity(capacity)),
        }
    }

    /// 压入一帧点云
    pub fn push(&self, cloud: PointCloud) {
        let mut queue = self.queue.lock().unwrap();

        if queue.len() >= self.capacity {
            queue.pop_front();
        }

        queue.push_back(Arc::new(cloud));
    }

    /// 取出一帧点云
    pub fn pop(&self) -> Option<Arc<PointCloud>> {
        self.queue.lock().unwrap().pop_front()
    }

    /// 当前队列长度
    pub fn len(&self) -> usize {
        self.queue.lock().unwrap().len()
    }

    pub fn is_empty(&self) -> bool {
        self.queue.lock().unwrap().is_empty()
    }

    /// 取出当前队列中所有点云，并清空队列
    pub fn drain(&self) -> Vec<Arc<PointCloud>> {
        let mut queue = self.queue.lock().unwrap();
        queue.drain(..).collect()
    }
}
