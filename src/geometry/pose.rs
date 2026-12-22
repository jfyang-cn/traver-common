use nalgebra::{Isometry3, Translation3};

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Point2 {
    pub x: f64,
    pub y: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Pose2 {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Point3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Pose3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
}

#[derive(Debug, Clone, Default)]
pub struct Pose {
    pub timestamp: f64,
    pub seq: u32,
    pub frame_id: String,
    pub pose: Isometry3<f64>,
}

impl Pose2 {
    /// 沿当前 yaw 方向前进 distance 米（yaw 单位为弧度）
    pub fn advance(&self, distance: f64) -> Self {
        Self {
            x: self.x + distance * self.yaw.cos(),
            y: self.y + distance * self.yaw.sin(),
            yaw: self.yaw,
        }
    }
}

impl Pose {
    /// 在两个 Pose 之间进行插值
    ///
    /// alpha:
    ///   0.0 -> self
    ///   1.0 -> other
    pub fn interpolate(&self, other: &Self, alpha: f64) -> Self {
        let alpha = alpha.clamp(0.0, 1.0);

        // 1. 时间戳线性插值
        let timestamp =
            self.timestamp + (other.timestamp - self.timestamp) * alpha;

        // 2. 平移线性插值
        let translation = self.pose.translation.vector
            + (other.pose.translation.vector - self.pose.translation.vector) * alpha;

        // 3. 旋转球面插值（SLERP）
        let rotation = self.pose.rotation.slerp(&other.pose.rotation, alpha);

        // 4. 构建插值后的 Isometry3
        let pose = Isometry3::from_parts(
            nalgebra::Translation3::from(translation),
            rotation,
        );

        Self {
            seq: self.seq+1,
            timestamp,
            frame_id: self.frame_id.clone(),
            pose,
        }
    }

    pub fn distance_to(&self, other: &Pose) -> f64 {
        (self.pose.translation.vector - other.pose.translation.vector).norm()
    }

    pub fn yaw(&self) -> f64 {
        let r = self.pose.rotation.to_rotation_matrix();
        let m = r.matrix(); // 3x3
        m[(1, 0)].atan2(m[(0, 0)])
    }

    pub fn transform(&self, frame_id: &str, tf: Isometry3<f64>) -> Self {
        Self {
            timestamp: self.timestamp,
            seq: self.seq,
            frame_id: frame_id.to_owned(),
            pose: tf * self.pose,
        }
    }
}

/// 在两个 Pose 之间进行插值。
///
/// 平移使用线性插值，旋转使用四元数 SLERP。
pub fn interpolate_pose(
    a: &Pose,
    b: &Pose,
    t: f64,
) -> Pose {
    let t = t.clamp(0.0, 1.0);

    let translation = a.pose.translation.vector
        + (b.pose.translation.vector - a.pose.translation.vector) * t;

    let rotation = a.pose.rotation.slerp(&b.pose.rotation, t);

    let pose = Isometry3::from_parts(
        Translation3::from(translation),
        rotation,
    );

    Pose {
        seq: a.seq + 1,
        timestamp: 0.0,
        frame_id: a.frame_id.clone(),
        pose,
    }
}
