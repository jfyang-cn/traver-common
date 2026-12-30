use crate::time::Timestamp;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameId {
    Lidar,
    Base,
    Camera,
    Local,
    Front,
    Rear,
}

#[derive(Debug, Clone)]
pub struct Point3D {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

#[derive(Debug, Clone)]
pub struct PointCloud {
    /// 点云数据
    pub points: Vec<Point3D>,
    /// 点云所处坐标系
    pub frame_id: FrameId,
    /// 时间戳（秒）
    pub timestamp: Timestamp,
}

impl FrameId {
    /// FrameId -> 字符串（稳定输出，用于日志/topic 拼接/序列化）
    pub const fn as_str(&self) -> &'static str {
        match self {
            FrameId::Lidar => "body",
            FrameId::Base => "base_link",
            FrameId::Camera => "camera_link",
            FrameId::Local => "local",
            FrameId::Front => "front",
            FrameId::Rear => "rear",   
        }
    }

    /// 字符串 -> FrameId（解析，大小写不敏感，可选）
    pub fn from_str(s: &str) -> Option<Self> {
        // 如果希望大小写敏感，删掉 to_ascii_lowercase，直接 match s
        match s.to_ascii_lowercase().as_str() {
            "body" => Some(FrameId::Lidar),
            "base_link" => Some(FrameId::Base),
            "camera_link" => Some(FrameId::Camera),
            "local" => Some(FrameId::Local),
            "front" => Some(FrameId::Front),
            "rear" => Some(FrameId::Rear),
            _ => None,
        }
    }
}
