use nalgebra::{Isometry3, Translation3, UnitQuaternion};
use crate::geometry::pose::{
    Point2,
    Pose,
    interpolate_pose,
}; 

#[derive(Debug, Clone, Default)]
pub struct Path {
    pub timestamp: f64,
    pub frame_id: String,
    pub poses: Vec<Pose>,
}

impl Path {
    pub fn new(timestamp: f64, frame_id: &str, poses: Vec<Pose>) -> Self {
        Self {
            timestamp,
            frame_id: frame_id.to_string(),
            poses,
        }
    }

    /// 返回 Arc<Pose> 切片
    pub fn poses(&self) -> &Vec<Pose> {
        &self.poses
    }

    pub fn from_points(points: Vec<Point2>, frame_id: &str, timestamp: f64) -> Self {
        let mut poses = Vec::with_capacity(points.len());
        let mut last_yaw = 0.0;

        for (i, point) in points.iter().enumerate() {
            let yaw = if let Some(next) = points.get(i + 1) {
                let dx = next.x - point.x;
                let dy = next.y - point.y;
                if dx.hypot(dy) > 1e-9 {
                    dy.atan2(dx)
                } else {
                    last_yaw
                }
            } else if let Some(prev) = i.checked_sub(1).and_then(|j| points.get(j)) {
                let dx = point.x - prev.x;
                let dy = point.y - prev.y;
                if dx.hypot(dy) > 1e-9 {
                    dy.atan2(dx)
                } else {
                    last_yaw
                }
            } else {
                0.0
            };

            last_yaw = yaw;

            let isometry = Isometry3::from_parts(
                Translation3::new(point.x, point.y, 0.0),
                UnitQuaternion::from_euler_angles(0.0, 0.0, yaw),
            );

            poses.push(Pose {
                timestamp,
                seq: i as u32,
                frame_id: frame_id.to_owned(),
                pose: isometry,
            });
        }

        Self {
            timestamp,
            frame_id: frame_id.to_owned(),
            poses,
        }
    }

    pub fn transform(&self, frame_id: &str, timestamp: f64, tf: Isometry3<f64>) -> Self {

        Self {
            timestamp,
            frame_id: frame_id.to_owned(),
            poses: self
                .poses
                .iter()
                .map(|pose| pose.transform(frame_id, tf))
                .collect(),
        }

    }

}

/// 对当前路径按照指定间隔进行插值。
///
/// 输入路径可以是非均匀间隔的。
/// 输出相邻点的距离不超过 step_size，末尾保留原始终点。
pub fn interpolate_path(
    path: &[Pose],
    step_size: f64,
) -> Vec<Pose> {
    if path.is_empty() {
        return Vec::new();
    }

    if path.len() == 1 {
        return vec![path[0].clone()];
    }

    if !step_size.is_finite() || step_size <= 0.0 {
        return path.to_vec();
    }

    let mut result = Vec::new();
    result.push(path[0].clone());

    for pair in path.windows(2) {
        let a = &pair[0];
        let b = &pair[1];

        let distance = (b.pose.translation.vector
- a.pose.translation.vector)
            .norm();

        if distance <= 1e-9 {
            // 重合点不重复插值，避免产生无意义的点。
            continue;
        }

        let segments = (distance / step_size).ceil() as usize;

        for i in 1..segments {
            let t = i as f64 / segments as f64;
            let pose = interpolate_pose(a, b, t);

            result.push(pose);
        }

        // 每段的原始终点在下一段中作为起点，
        // 最后一段的终点在循环后统一保留。
        if !poses_equal(result.last().unwrap(), b) {
            result.push(b.clone());
        }
    }

    for (idx, pose) in result.iter_mut().enumerate() {
        pose.seq = idx as u32;
    }

    result
}

fn poses_equal(a: &Pose, b: &Pose) -> bool {
    (a.pose.translation.vector - b.pose.translation.vector).norm() < 1e-9
}
