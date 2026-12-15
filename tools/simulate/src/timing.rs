//! Durations on a single monotonic clock. Histograms use 64 equal subdivisions
//! per power of two, so the upper edge overestimates a quantile by at most 1.57%.

use simulator_protocol::Distribution;
use std::time::Duration;

const BINS: usize = 64 * 64;
pub(crate) struct Histogram {
    buckets: Box<[u64]>,
    count: u64,
    total: u64,
    max: u64,
}
impl Default for Histogram {
    fn default() -> Self {
        Self {
            buckets: vec![0; BINS].into_boxed_slice(),
            count: 0,
            total: 0,
            max: 0,
        }
    }
}

impl Histogram {
    pub fn record(&mut self, elapsed: Duration) {
        self.add(elapsed.as_nanos() as u64);
    }

    pub fn add(&mut self, ns: u64) {
        let exponent = ns.checked_ilog2().unwrap_or_default();
        let shift = exponent.saturating_sub(6);
        let slot = (ns >> shift) as usize;
        self.buckets[64 * shift as usize + slot] += 1;
        self.total = self.total.saturating_add(ns);
        self.count += 1;
        self.max = self.max.max(ns);
    }

    pub fn snapshot(&self) -> Distribution {
        let mut out = Distribution {
            count: self.count,
            total_ns: self.total,
            max_ns: self.max,
            ..Default::default()
        };
        if self.count == 0 {
            return out;
        }
        let ranks = [500, 950, 990, 999].map(|p| (self.count * p).div_ceil(1000));
        let mut values = [0; 4];
        let mut next = 0;
        let mut n = 0;
        for (bin, &count) in self.buckets.iter().enumerate() {
            if count == 0 {
                continue;
            }
            n += count;
            let shift = (bin / 64).saturating_sub(1);
            let upper = (((bin - 64 * shift + 1) as u128) << shift) - 1;
            while next < ranks.len() && n >= ranks[next] {
                values[next] = upper.min(self.max as u128) as u64;
                next += 1;
            }
            if next == ranks.len() {
                break;
            }
        }
        [out.p50_ns, out.p95_ns, out.p99_ns, out.p999_ns] = values;
        out
    }
}

#[test]
fn quantiles_bound_the_true_rank() {
    let mut h = Histogram::default();
    for n in 1..=10_000 {
        h.add(n);
    }
    let d = h.snapshot();
    assert_eq!(d.total_ns, 50_005_000);
    assert_eq!(d.max_ns, 10_000);
    for (estimate, exact) in [
        (d.p50_ns, 5000),
        (d.p95_ns, 9500),
        (d.p99_ns, 9900),
        (d.p999_ns, 9990),
    ] {
        assert!(estimate >= exact && estimate - exact <= exact / 64);
    }
    let mut max = Histogram::default();
    max.add(u64::MAX);
    assert_eq!(max.snapshot().p50_ns, u64::MAX);
}
