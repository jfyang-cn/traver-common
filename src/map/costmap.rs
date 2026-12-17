use crate::time::Timestamp;
use crate::geometry::Point2;

#[derive(Debug, Clone)]
pub struct CostMap {
    pub width: usize,
    pub height: usize,

    /// 地图分辨率，米/格
    pub resolution: f64,

    /// 快照左下角的世界坐标
    pub origin_x: f64,
    pub origin_y: f64,

    /// 行优先存储：index = gy * width + gx
    ///
    /// 归一化浮点代价，语义：
    ///   0.0       自由
    ///   (0.0, 1.0) 膨胀/梯度代价
    ///   1.0       致命障碍（含未知区域，保守处理）
    pub costs: Vec<f32>,

    /// 地图生成时间
    pub last_update: Timestamp,
}

impl CostMap {

    pub fn default() -> Self {
        Self {
            width: 0,
            height: 0,
            resolution: 0.05, // 赋予一个合理的默认分辨率，防止除以 0
            origin_x: 0.0,
            origin_y: 0.0,
            costs: Vec::new(),
            last_update: Timestamp::default(),
        }
    }

    /// 返回 costmap 的摘要字符串：元信息 + costs 统计值（不打印整张栅格）。
    pub fn summary(&self) -> String {
        let n = self.costs.len();
        let (min, max, mean, p50, p90, p99, fatal_ratio, free_ratio) = if n == 0 {
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        } else {
            let mut min = f32::INFINITY;
            let mut max = f32::NEG_INFINITY;
            let mut sum = 0.0_f64;
            let mut fatal = 0usize; // == 1.0
            let mut free = 0usize;  // == 0.0
            for &c in &self.costs {
                if c < min { min = c; }
                if c > max { max = c; }
                sum += c as f64;
                if c >= 1.0 { fatal += 1; }
                if c <= 0.0 { free += 1; }
            }
            let mean = (sum / n as f64) as f32;

            // 分位数：排序副本（O(n log n)），仅调试用，可接受
            let mut sorted = self.costs.clone();
            sorted.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            let pick = |q: f64| -> f32 {
                let idx = ((n - 1) as f64 * q).round() as usize;
                sorted[idx]
            };
            let p50 = pick(0.50);
            let p90 = pick(0.90);
            let p99 = pick(0.99);

            (
                min, max, mean, p50, p90, p99,
                fatal as f32 / n as f32,
                free as f32 / n as f32,
            )
        };

        format!(
            "CostMap {{ {}x{} ({} cells), res={:.3} m/cell, origin=({:.3}, {:.3}), \
             update={:?} }} | costs: min={:.3}, max={:.3}, mean={:.3}, \
             p50={:.3}, p90={:.3}, p99={:.3}, free={:.1}%, fatal={:.1}%",
            self.width,
            self.height,
            n,
            self.resolution,
            self.origin_x,
            self.origin_y,
            self.last_update,
            min,
            max,
            mean,
            p50,
            p90,
            p99,
            free_ratio * 100.0,
            fatal_ratio * 100.0,
        )
    }

    /// 直接打日志的便捷方法。
    pub fn log_summary(&self, tag: &str) {
        log::info!("[costmap] {tag}: {}", self.summary());
    }

    /// 内部核心：把 ROS 的 i8/整数 data 转成归一化 f32
    #[inline]
    pub fn convert_ros_data<I>(data: I) -> Vec<f32>
    where
        I: IntoIterator<Item = i8>,
    {
        data.into_iter()
            .map(|value| match value {
                -1 => 1.0,                          // 未知 -> 保守当作障碍
                0 => 0.0,                           // 自由
                1..=100 => (value as f32) / 100.0,  // 百分比归一化
                _ => 1.0,                           // 越界值保守处理
            })
            .collect()
    }

    #[inline]
    pub fn cost_at(&self, x: f64, y: f64) -> Option<f32> {
        if !x.is_finite()
            || !y.is_finite()
            || !self.resolution.is_finite()
            || self.resolution <= 0.0
            || !self.origin_x.is_finite()
            || !self.origin_y.is_finite()
        {
            return None;
        }

        let gx = ((x - self.origin_x) / self.resolution).floor();
        let gy = ((y - self.origin_y) / self.resolution).floor();

        if !gx.is_finite() || !gy.is_finite() || gx < 0.0 || gy < 0.0 {
            return None;
        }

        // 浮点转 usize 前先确认坐标没有超出地图维度。
        if gx >= self.width as f64 || gy >= self.height as f64 {
            return None;
        }

        let gx = gx as usize;
        let gy = gy as usize;

        let index = gy.checked_mul(self.width)?.checked_add(gx)?;
        self.costs.get(index).copied()
    }


    pub fn is_valid(&self) -> bool {
        let Some(expected_len) = self.width.checked_mul(self.height) else {
            return false;
        };

        self.width > 0
            && self.height > 0
            && self.resolution.is_finite()
            && self.resolution > 0.0
            && self.origin_x.is_finite()
            && self.origin_y.is_finite()
            && self.costs.len() == expected_len
    }

}


// ------------------------------------------------------------------
// 碰撞上下文
// ------------------------------------------------------------------

pub struct CollisionCtx<'a> {
    pub map: &'a CostMap,
    /// 膨胀半径 = robot_radius + clearance，圆近似
    pub inflation: f64,
    pub lethal_threshold: f32,
}

impl<'a> CollisionCtx<'a> {
    /// 将世界坐标转换到格坐标（浮点）
    #[inline]
    pub fn world_to_grid(&self, p: Point2) -> (f64, f64) {
        (
            (p.x - self.map.origin_x) / self.map.resolution,
            (p.y - self.map.origin_y) / self.map.resolution,
        )
    }

    /// 查询某格索引的代价
    #[inline]
    pub fn cost_at(&self, gx: usize, gy: usize) -> f32 {
        self.map.costs[gy * self.map.width + gx]
    }

    /// 采样一个格代价（越界 → 视为致命，保守）
    #[inline]
    pub fn cost_at_world(&self, p: Point2) -> f32 {
        if !self.map.is_valid()
            || !p.x.is_finite()
            || !p.y.is_finite()
        {
            return 1.0;
        }

        match self.map.cost_at(p.x, p.y) {
            Some(cost) if cost.is_finite() => cost.clamp(0.0, 1.0),
            // 非有限代价、越界和无数据都按致命障碍处理。
            _ => 1.0,
        }
    }

    /// 点碰撞判定：沿膨胀圆周多点采样，任一栅格致命即碰撞
    ///
    /// 简化处理：采中心 + 圆周 8 点。
    pub fn point_in_collision(&self, p: Point2) -> bool {
        if !self.inflation.is_finite()
            || self.inflation < 0.0
            || !self.lethal_threshold.is_finite()
            || !(0.0..=1.0).contains(&self.lethal_threshold)
        {
            return true;
        }

        if self.cost_at_world(p) >= self.lethal_threshold {
            return true;
        }
        let r = self.inflation;
        if r <= 0.0 {
            return false;
        }
        const N: usize = 8;
        for k in 0..N {
            let a = std::f64::consts::TAU * (k as f64) / (N as f64);
            let q = Point2 {
                x: p.x + r * a.cos(),
                y: p.y + r * a.sin(),
            };
            if self.cost_at_world(q) >= self.lethal_threshold {
                return true;
            }
        }
        false
    }

    /// 线段碰撞：按 <= 半步长 的间距连续采样
    pub fn segment_free(&self, a: Point2, b: Point2) -> bool {
        let d = dist(a, b);
        let step = (self.map.resolution * 0.5).max(0.02);
        let n = (d / step).ceil() as usize;
        // 端点本身也要判
        if self.point_in_collision(a) || self.point_in_collision(b) {
            return false;
        }
        for i in 1..n {
            let t = i as f64 / n as f64;
            let p = Point2 {
                x: a.x + (b.x - a.x) * t,
                y: a.y + (b.y - a.y) * t,
            };
            if self.point_in_collision(p) {
                return false;
            }
        }
        true
    }
}

#[inline]
fn dist(a: Point2, b: Point2) -> f64 {
    dist2(a, b).sqrt()
}

#[inline]
fn dist2(a: Point2, b: Point2) -> f64 {
    let dx = a.x - b.x;
    let dy = a.y - b.y;
    dx * dx + dy * dy
}
