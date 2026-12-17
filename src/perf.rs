use std::time::{Duration, Instant};

/// 分段累计计时器：平时只累加，定期输出一次平均值
pub struct PerfTimer {
    label:    &'static str,
    interval: Duration,
    window:   Instant,
    samples:  u64,
    total:    Duration,
    sections: Vec<(&'static str, Duration)>, // 固定 key，简单场景够用
}

impl PerfTimer {
    pub fn new(label: &'static str, interval: Duration) -> Self {
        Self {
            label,
            interval,
            window: Instant::now(),
            samples: 0,
            total: Duration::ZERO,
            sections: Vec::new(),
        }
    }

    /// 记录某一段耗时
    pub fn add(&mut self, name: &'static str, d: Duration) {
        if let Some(s) = self.sections.iter_mut().find(|(k, _)| *k == name) {
            s.1 += d;
        } else {
            self.sections.push((name, d));
        }
    }

    pub fn total(&mut self, d: Duration) { self.total += d; }

    /// 每 interval 打印一次；调用开销极小
    pub fn tick(&mut self) {
        self.samples += 1;
        if self.window.elapsed() < self.interval || self.samples == 0 {
            return;
        }
        let n = self.samples as f64;
        let ms = |d: Duration| d.as_secs_f64() * 1000.0 / n;

        let parts: String = self
            .sections
            .iter()
            .map(|(k, d)| format!("{k}={:.2}ms", ms(*d)))
            .collect::<Vec<_>>()
            .join(" | ");

        log::info!(
            "{} 平均耗时 ({} 次): total={:.2}ms | {}",
            self.label, self.samples, ms(self.total), parts
        );

        self.samples = 0;
        self.total = Duration::ZERO;
        self.sections.clear();
        self.window = Instant::now();
    }
}
