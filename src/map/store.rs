use std::sync::Arc;
use arc_swap::ArcSwapOption;
use super::CostMap;

pub struct CostMapStore {
    snapshot: ArcSwapOption<CostMap>,
}

impl CostMapStore {
    pub fn new() -> Self {
        Self {
            snapshot: ArcSwapOption::empty(),
        }
    }

    /// 获取最新快照
    pub fn snapshot(&self) -> Option<Arc<CostMap>> {
        self.snapshot.load_full()
    }

    /// 更新快照
    pub fn update(&self, snapshot: Arc<CostMap>) {
        self.snapshot.store(Some(snapshot));
    }
}
