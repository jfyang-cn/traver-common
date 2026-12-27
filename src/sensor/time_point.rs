use crate::time::Timestamp;

#[derive(Debug, Clone, Copy)]
pub struct TimedPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
    /// 相对帧起点 `start_stamp` 的纳秒偏移（与 IMU buffer 统一整型）
    pub offset_ns: i64,
}

#[derive(Debug, Clone)]
pub struct TimedPointCloud {
    pub points: Vec<TimedPoint>,
    /// 帧起点时间戳（与 `pointcloud2_to_cloud` 里的 `cloud_start_time` 对齐）
    pub start_stamp: Timestamp,
    /// 帧终点时间戳（用于去畸变区间查询与对齐基准）
    pub end_stamp: Timestamp,
}
