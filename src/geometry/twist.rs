use nalgebra::Vector3;

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Twist {
    /// 线速度 (m/s)，机器人坐标系下 [vx, vy, vz]
    pub linear: Vector3<f64>,
    /// 角速度 (rad/s)，机器人坐标系下 [wx, wy, wz]
    pub angular: Vector3<f64>,
}

impl Twist {
    pub fn zero() -> Self {
        Self::default()
    }

    /// 差速底盘常用的 (v, wz)
    pub fn diff(v: f64, wz: f64) -> Self {
        Self {
            linear: Vector3::new(v, 0.0, 0.0),
            angular: Vector3::new(0.0, 0.0, wz),
        }
    }

    /// 全向 / 平面底盘常用的 (vx, vy, wz)
    pub fn planar(vx: f64, vy: f64, wz: f64) -> Self {
        Self {
            linear: Vector3::new(vx, vy, 0.0),
            angular: Vector3::new(0.0, 0.0, wz),
        }
    }

    /// 发给底盘前防呆：避免 NaN / Inf
    pub fn is_finite(&self) -> bool {
        self.linear.iter().all(|v| v.is_finite()) && self.angular.iter().all(|v| v.is_finite())
    }
}
