use std::cmp::Ordering;
use std::collections::BinaryHeap;

use serde::Deserialize;

use super::CostMap;

/// 代价地图膨胀层参数配置。
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub struct InflationConfig {
    /// 内切圆半径（米）：距离障碍物 `<= inscribed_radius` 的栅格代价置为 `1.0`。
    pub inscribed_radius: f64,
    /// 膨胀半径（米）：距离障碍物 `<= inflation_radius` 的栅格参与指数衰减膨胀。
    pub inflation_radius: f64,
    /// 指数衰减系数。
    pub cost_scaling_factor: f64,
    /// 判定为致命障碍的代价阈值（仅对有限值生效）。
    pub lethal_threshold: f32,
    /// 是否以 `NaN`（未知）栅格为源向外膨胀；无论该值如何，`NaN` 栅格自身始终保持为 `NaN`。
    pub inflate_unknown: bool,
}

impl Default for InflationConfig {
    fn default() -> Self {
        Self {
            inscribed_radius: 0.25,
            inflation_radius: 0.60,
            cost_scaling_factor: 5.0,
            lethal_threshold: 1.0,
            inflate_unknown: false,
        }
    }
}

#[derive(Clone, Copy, Eq, PartialEq)]
struct HeapEntry {
    dist_sq: u64,
    x: usize,
    y: usize,
    sx: usize,
    sy: usize,
}

impl Ord for HeapEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        // 最小堆：距离平方小的优先弹出；平局时按坐标确定顺序。
        other
            .dist_sq
            .cmp(&self.dist_sq)
            .then_with(|| other.y.cmp(&self.y))
            .then_with(|| other.x.cmp(&self.x))
    }
}

impl PartialOrd for HeapEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// 可复用的 `CostMap` 膨胀器，按分辨率缓存 `(dx, dy)` 欧氏距离衰减查找表（LUT）。
///
/// 未知栅格以 `f32::NAN` 表示，膨胀过程中始终保留为 `f32::NAN`（不会被覆盖）；
/// 有限栅格代价仅通过 `old.max(inflated)` 单调增大，不会降低。
pub struct CostMapInflator {
    cfg: InflationConfig,
    cached_resolution: Option<f64>,
    max_cells: usize,
    stride: usize,
    max_dist_sq: u64,
    /// 一象限代价 LUT：索引 `ady * stride + adx`，值 `< 0.0` 表示超出 `inflation_radius`。
    cost_lut: Vec<f32>,
}

impl CostMapInflator {
    pub fn new(cfg: InflationConfig) -> Self {
        Self {
            cfg,
            cached_resolution: None,
            max_cells: 0,
            stride: 0,
            max_dist_sq: 0,
            cost_lut: Vec::new(),
        }
    }

    pub fn config(&self) -> &InflationConfig {
        &self.cfg
    }

    /// 膨胀并返回一个新的 `CostMap` 副本。
    pub fn inflate(&mut self, costmap: &CostMap) -> CostMap {
        let mut out = costmap.clone();
        self.inflate_in_place(&mut out);
        out
    }

    /// 原地对 `CostMap` 执行多源欧氏距离膨胀。
    pub fn inflate_in_place(&mut self, costmap: &mut CostMap) {
        if !costmap.is_valid()
            || !costmap.resolution.is_finite()
            || costmap.resolution <= 0.0
            || !self.cfg.inflation_radius.is_finite()
            || self.cfg.inflation_radius <= 0.0
            || !self.cfg.inscribed_radius.is_finite()
            || !self.cfg.cost_scaling_factor.is_finite()
        {
            return;
        }

        self.ensure_lut(costmap.resolution);

        let w = costmap.width;
        let h = costmap.height;
        let n = w * h;
        let mut seen = vec![false; n];
        let mut heap = BinaryHeap::new();

        for y in 0..h {
            let row = y * w;
            for x in 0..w {
                let c = costmap.costs[row + x];
                let is_lethal = c.is_finite() && c >= self.cfg.lethal_threshold;
                let is_unknown_seed = self.cfg.inflate_unknown && c.is_nan();
                if is_lethal || is_unknown_seed {
                    heap.push(HeapEntry {
                        dist_sq: 0,
                        x,
                        y,
                        sx: x,
                        sy: y,
                    });
                }
            }
        }

        while let Some(entry) = heap.pop() {
            let idx = entry.y * w + entry.x;
            if seen[idx] {
                continue;
            }
            seen[idx] = true;

            if entry.dist_sq > 0 {
                let adx = entry.x.abs_diff(entry.sx);
                let ady = entry.y.abs_diff(entry.sy);
                if adx <= self.max_cells && ady <= self.max_cells {
                    let inflated = self.cost_lut[ady * self.stride + adx];
                    if inflated >= 0.0 {
                        let old = costmap.costs[idx];
                        if !old.is_nan() {
                            costmap.costs[idx] = old.max(inflated);
                        }
                    }
                }
            }

            let push_neighbor = |nx: usize, ny: usize, heap: &mut BinaryHeap<HeapEntry>| {
                let nidx = ny * w + nx;
                if seen[nidx] {
                    return;
                }
                let ndx = nx.abs_diff(entry.sx) as u64;
                let ndy = ny.abs_diff(entry.sy) as u64;
                let ndist_sq = ndx.saturating_mul(ndx).saturating_add(ndy.saturating_mul(ndy));
                if ndist_sq <= self.max_dist_sq {
                    heap.push(HeapEntry {
                        dist_sq: ndist_sq,
                        x: nx,
                        y: ny,
                        sx: entry.sx,
                        sy: entry.sy,
                    });
                }
            };

            if entry.x > 0 {
                push_neighbor(entry.x - 1, entry.y, &mut heap);
            }
            if entry.x + 1 < w {
                push_neighbor(entry.x + 1, entry.y, &mut heap);
            }
            if entry.y > 0 {
                push_neighbor(entry.x, entry.y - 1, &mut heap);
            }
            if entry.y + 1 < h {
                push_neighbor(entry.x, entry.y + 1, &mut heap);
            }
        }
    }

    fn ensure_lut(&mut self, resolution: f64) {
        if self.cached_resolution == Some(resolution) {
            return;
        }

        const EPS: f64 = 1e-9;
        let max_cells = (self.cfg.inflation_radius / resolution + EPS)
            .floor()
            .max(0.0) as usize;
        let stride = max_cells + 1;
        let max_dist_sq = (max_cells as u64).saturating_mul(max_cells as u64);
        let mut lut = vec![-1.0_f32; stride * stride];

        for ady in 0..stride {
            for adx in 0..stride {
                let d = ((adx * adx + ady * ady) as f64).sqrt() * resolution;
                let cost = if d <= self.cfg.inscribed_radius + EPS {
                    1.0_f32
                } else if d <= self.cfg.inflation_radius + EPS {
                    (-self.cfg.cost_scaling_factor * (d - self.cfg.inscribed_radius))
                        .exp()
                        .clamp(0.0, 1.0) as f32
                } else {
                    -1.0_f32
                };
                lut[ady * stride + adx] = cost;
            }
        }

        self.cached_resolution = Some(resolution);
        self.max_cells = max_cells;
        self.stride = stride;
        self.max_dist_sq = max_dist_sq;
        self.cost_lut = lut;
    }
}

/// 便捷函数：根据 `cfg` 膨胀并返回一个新的 `CostMap`。
pub fn inflate_costmap(costmap: &CostMap, cfg: &InflationConfig) -> CostMap {
    let mut inflator = CostMapInflator::new(*cfg);
    inflator.inflate(costmap)
}

/// 便捷函数：根据 `cfg` 原地膨胀 `CostMap`。
pub fn inflate_costmap_in_place(costmap: &mut CostMap, cfg: &InflationConfig) {
    let mut inflator = CostMapInflator::new(*cfg);
    inflator.inflate_in_place(costmap);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::time::Timestamp;

    fn make_map(width: usize, height: usize, resolution: f64, costs: Vec<f32>) -> CostMap {
        CostMap {
            width,
            height,
            resolution,
            origin_x: 0.0,
            origin_y: 0.0,
            costs,
            last_update: Timestamp::default(),
        }
    }

    #[test]
    fn lethal_cell_inflates_inscribed_and_decays_monotonically() {
        let cfg = InflationConfig {
            inscribed_radius: 0.2,
            inflation_radius: 0.6,
            cost_scaling_factor: 5.0,
            lethal_threshold: 1.0,
            inflate_unknown: false,
        };
        let w = 15;
        let h = 15;
        let mut costs = vec![0.0_f32; w * h];
        let cx = 7;
        let cy = 7;
        costs[cy * w + cx] = 1.0;

        let map = make_map(w, h, 0.1, costs);
        let out = inflate_costmap(&map, &cfg);

        let at = |x: usize, y: usize| out.costs[y * w + x];

        // 内切圆半径 (<= 0.2m = 2 cells) 内均为 1.0
        assert_eq!(at(cx, cy), 1.0);
        assert_eq!(at(cx + 1, cy), 1.0);
        assert_eq!(at(cx + 2, cy), 1.0);

        // (inscribed_radius, inflation_radius] 内单调递减且位于 (0.0, 1.0)
        let c3 = at(cx + 3, cy);
        let c4 = at(cx + 4, cy);
        let c5 = at(cx + 5, cy);
        let c6 = at(cx + 6, cy);
        assert!(c3 < 1.0 && c3 > 0.0);
        assert!(c3 > c4 && c4 > c5 && c5 > c6 && c6 > 0.0);

        // 超出 inflation_radius (0.7m > 0.6m) 保持为 0.0
        assert_eq!(at(cx + 7, cy), 0.0);
    }

    #[test]
    fn nan_unknown_preservation_and_inflate_unknown_flag() {
        let w = 7;
        let h = 7;
        let mut costs = vec![0.0_f32; w * h];
        costs[3 * w + 3] = f32::NAN; // 未知格
        costs[3 * w + 2] = 1.0;      // 紧邻的致命障碍

        let map = make_map(w, h, 0.1, costs);

        // inflate_unknown = false：NaN 本身不被覆盖，且不会从 NaN 向右侧 (4,3) 以 0.1m 距离膨胀
        let cfg_false = InflationConfig {
            inscribed_radius: 0.1,
            inflation_radius: 0.25,
            cost_scaling_factor: 5.0,
            lethal_threshold: 1.0,
            inflate_unknown: false,
        };
        let out_false = inflate_costmap(&map, &cfg_false);
        assert!(out_false.costs[3 * w + 3].is_nan());
        // (4, 3) 距离致命格 (2, 3) 为 0.2m -> 衰减值 < 1.0（而不是距离 NaN 0.1m 的 1.0）
        assert!(out_false.costs[3 * w + 4] < 1.0);
        assert!(out_false.costs[3 * w + 4] > 0.0);

        // inflate_unknown = true：NaN 自身仍保持 NaN，但邻居 (4,3) 被视为距 NaN 0.1m -> 1.0
        let cfg_true = InflationConfig {
            inflate_unknown: true,
            ..cfg_false
        };
        let out_true = inflate_costmap(&map, &cfg_true);
        assert!(out_true.costs[3 * w + 3].is_nan());
        assert_eq!(out_true.costs[3 * w + 4], 1.0);
    }

    #[test]
    fn never_lowers_existing_higher_cost() {
        let cfg = InflationConfig {
            inscribed_radius: 0.1,
            inflation_radius: 0.5,
            cost_scaling_factor: 5.0,
            lethal_threshold: 1.0,
            inflate_unknown: false,
        };
        let w = 9;
        let h = 9;
        let mut costs = vec![0.0_f32; w * h];
        costs[4 * w + 4] = 1.0;
        costs[4 * w + 7] = 0.95; // 高于膨胀代价，不应被拉低

        let map = make_map(w, h, 0.1, costs);
        let out = inflate_costmap(&map, &cfg);
        assert_eq!(out.costs[4 * w + 7], 0.95);
    }

    #[test]
    fn inflator_rebuilds_lut_on_resolution_change_and_matches_free_fn() {
        let cfg = InflationConfig::default();
        let mut inflator = CostMapInflator::new(cfg);

        let mut costs1 = vec![0.0_f32; 15 * 15];
        costs1[7 * 15 + 7] = 1.0;
        let map1 = make_map(15, 15, 0.1, costs1);
        let out1 = inflator.inflate(&map1);
        assert_eq!(out1.costs, inflate_costmap(&map1, &cfg).costs);

        let mut costs2 = vec![0.0_f32; 15 * 15];
        costs2[7 * 15 + 7] = 1.0;
        let map2 = make_map(15, 15, 0.2, costs2);
        let out2 = inflator.inflate(&map2);
        assert_eq!(out2.costs, inflate_costmap(&map2, &cfg).costs);

        // 分辨率变粗后，同样 3 格的距离更远，代价应明显更低
        assert!(out2.costs[7 * 15 + 10] < out1.costs[7 * 15 + 10]);
    }
}
