use nalgebra::{Matrix3, UnitQuaternion, Vector3};

/// 通用 IMU 观测数据（单位：SI — rad/s、m/s²、秒）。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Imu {
    /// 采样时间戳（秒）。
    pub timestamp: f64,
    /// 姿态四元数（无姿态解算能力时为 `None`，对应 ROS 中 `orientation_covariance[0] == -1`）。
    pub orientation: Option<UnitQuaternion<f64>>,
    /// 角速度（rad/s）。
    pub angular_velocity: Vector3<f64>,
    /// 线性加速度（m/s²）。
    pub linear_acceleration: Vector3<f64>,
    /// 姿态协方差（行主序 3x3，未知时为 `None`）。
    pub orientation_covariance: Option<Matrix3<f64>>,
    /// 角速度协方差（3x3，未知时为 `None`）。
    pub angular_velocity_covariance: Option<Matrix3<f64>>,
    /// 线性加速度协方差（3x3，未知时为 `None`）。
    pub linear_acceleration_covariance: Option<Matrix3<f64>>,
}

impl Imu {
    /// 创建不含协方差与姿态的纯 6 轴 IMU 数据。
    pub fn raw(
        timestamp: f64,
        angular_velocity: Vector3<f64>,
        linear_acceleration: Vector3<f64>,
    ) -> Self {
        Self {
            timestamp,
            orientation: None,
            angular_velocity,
            linear_acceleration,
            orientation_covariance: None,
            angular_velocity_covariance: None,
            linear_acceleration_covariance: None,
        }
    }

    /// 检查时间戳、观测值与已提供的协方差是否全部有限。
    pub fn is_finite(&self) -> bool {
        let cov_ok = |c: &Option<Matrix3<f64>>| {
            c.map_or(true, |m| m.iter().all(|v| v.is_finite()))
        };
        let quat_ok = self
            .orientation
            .map_or(true, |q| q.coords.iter().all(|v| v.is_finite()));

        self.timestamp.is_finite()
            && quat_ok
            && self.angular_velocity.iter().all(|v| v.is_finite())
            && self.linear_acceleration.iter().all(|v| v.is_finite())
            && cov_ok(&self.orientation_covariance)
            && cov_ok(&self.angular_velocity_covariance)
            && cov_ok(&self.linear_acceleration_covariance)
    }

    /// 返回欧拉角 `(roll, pitch, yaw)`，单位弧度。
    pub fn rpy(&self) -> Option<(f64, f64, f64)> {
        self.orientation.map(|q| q.euler_angles())
    }

    /// 返回偏航角 `yaw`，单位弧度。
    pub fn yaw(&self) -> Option<f64> {
        self.rpy().map(|(_, _, yaw)| yaw)
    }
}
