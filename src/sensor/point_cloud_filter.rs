/// 轴对齐立方体剔除盒（以 `center` 为中心、半边长为 `half_extent`）。
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ExclusionBox {
    /// 立方体中心 `[cx, cy, cz]`（米）。
    pub center: [f32; 3],
    /// 半边长（米），采用闭区间 `|p - c| <= half_extent`。
    pub half_extent: f32,
}

impl ExclusionBox {
    pub const fn new(center: [f32; 3], half_extent: f32) -> Self {
        Self {
            center,
            half_extent,
        }
    }

    /// 判断点 `(x, y, z)` 是否落在剔除盒内（含边界）。
    #[inline]
    pub fn contains(&self, x: f32, y: f32, z: f32) -> bool {
        let [cx, cy, cz] = self.center;
        let r = self.half_extent;
        (x - cx).abs() <= r && (y - cy).abs() <= r && (z - cz).abs() <= r
    }
}

/// 激光雷达点云双盒自遮挡过滤器（前后两个轴对齐立方体剔除盒）。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PointCloudFilter {
    pub front: ExclusionBox,
    pub back: ExclusionBox,
}

impl PointCloudFilter {
    pub const DEFAULT_FRONT_CENTER: [f32; 3] = [0.0, 0.0, 0.0];
    pub const DEFAULT_BACK_CENTER: [f32; 3] = [0.0, 0.0, -0.7];

    pub const fn new(front: ExclusionBox, back: ExclusionBox) -> Self {
        Self { front, back }
    }

    /// 使用默认中心点（前盒 `[0.0, 0.0, 0.0]`、后盒 `[0.0, 0.0, -0.7]`）和给定半边长构造过滤器。
    pub const fn from_radii(front_radius: f32, back_radius: f32) -> Self {
        Self {
            front: ExclusionBox::new(Self::DEFAULT_FRONT_CENTER, front_radius),
            back: ExclusionBox::new(Self::DEFAULT_BACK_CENTER, back_radius),
        }
    }

    /// 点是否命中任一剔除盒。
    #[inline]
    pub fn is_excluded(&self, x: f32, y: f32, z: f32) -> bool {
        self.front.contains(x, y, z) || self.back.contains(x, y, z)
    }

    /// 点是否应被保留（即不在任何剔除盒内）。
    #[inline]
    pub fn should_keep(&self, x: f32, y: f32, z: f32) -> bool {
        !self.is_excluded(x, y, z)
    }
}

impl Default for PointCloudFilter {
    fn default() -> Self {
        Self::from_radii(0.0, 0.0)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct LivoxFilterConfig {
    pub intensity: f32,      // 对齐 C++ intensity（若 msg.reflectivity 为 u8，可按需转为 u8）
    pub min_blind: f32,      // minblind
    pub max_blind: f32,      // maxblind
    pub filter_num: usize,   // filter_num（建议 > 0，避免取模除零）
}

impl Default for LivoxFilterConfig {
    fn default() -> Self {
        Self {
            intensity: 0.0,
            min_blind: 0.1,
            max_blind: 100.0,
            filter_num: 3,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exclusion_box_inside_boundary_outside() {
        let b = ExclusionBox::new([0.0, 0.0, -0.7], 0.3);
        // 内部
        assert!(b.contains(0.0, 0.0, -0.7));
        assert!(b.contains(0.1, -0.2, -0.5));
        // 边界（闭区间）
        assert!(b.contains(0.3, -0.3, -1.0));
        assert!(b.contains(-0.3, 0.3, -0.4));
        // 外部
        assert!(!b.contains(0.31, 0.0, -0.7));
        assert!(!b.contains(0.0, 0.31, -0.7));
        assert!(!b.contains(0.0, 0.0, -0.39));
    }

    #[test]
    fn point_cloud_filter_front_and_back_boxes() {
        let filter = PointCloudFilter::from_radii(0.25, 0.35);

        // 前盒内部与边界
        assert!(filter.is_excluded(0.0, 0.0, 0.0));
        assert!(filter.is_excluded(0.25, -0.25, 0.25));
        assert!(!filter.should_keep(0.1, 0.1, -0.1));

        // 后盒内部与边界（中心 [0.0, 0.0, -0.7]）
        assert!(filter.is_excluded(0.0, 0.0, -0.7));
        assert!(filter.is_excluded(0.35, 0.0, -1.05));
        assert!(!filter.should_keep(-0.35, 0.35, -0.35));

        // 两盒之外
        assert!(filter.should_keep(0.26, 0.0, 0.0));
        assert!(filter.should_keep(0.0, 0.0, -0.3));
        assert!(filter.should_keep(1.5, -0.5, 0.2));
    }
}
