//! Group whole physical cores within each L3. Each worker computes the same
//! partition from the manifest before starting its runtime or any robot nodes.
use super::cpus;
use nix::sched::CpuSet;
use std::{collections::BTreeMap, fs, path::Path};

type Core = Vec<usize>;

pub(super) fn select(
    inherited: CpuSet,
    workers: CpuSet,
    (index, count): (usize, usize),
) -> Option<CpuSet> {
    let root = Path::new("/sys/devices/system/cpu");
    let online = cpus(&fs::read_to_string(root.join("online")).ok()?)?;
    // Explicit placement and container limits take precedence over grouping.
    if count < 4
        || online
            .iter()
            .any(|&cpu| !inherited.is_set(cpu).unwrap_or(false))
        || std::thread::available_parallelism().ok()?.get() < online.len()
    {
        return None;
    }
    let mut caches = BTreeMap::<Vec<usize>, Vec<Core>>::new();
    let mut width = None;
    for &cpu in &online {
        if !workers.is_set(cpu).ok()? {
            continue;
        }
        let base = root.join(format!("cpu{cpu}"));
        let core = cpus(&fs::read_to_string(base.join("topology/thread_siblings_list")).ok()?)?;
        if !core.contains(&cpu)
            || core.iter().any(|&id| !workers.is_set(id).unwrap_or(false))
            || *width.get_or_insert(core.len()) != core.len()
        {
            return None;
        }
        if core[0] != cpu {
            continue;
        }
        let cache = fs::read_dir(base.join("cache"))
            .ok()?
            .flatten()
            .find(|entry| {
                fs::read_to_string(entry.path().join("level")).is_ok_and(|s| s.trim() == "3")
            })?;
        let shared = cpus(&fs::read_to_string(cache.path().join("shared_cpu_list")).ok()?)?;
        if !core.iter().all(|id| shared.contains(id)) {
            return None;
        }
        caches.entry(shared).or_default().push(core);
    }
    let mut domains: Vec<_> = caches.into_values().collect();
    // Give the larger assignment to the larger domain on an uneven split.
    domains.sort_by_key(Vec::len);
    let mut mask = CpuSet::new();
    for &cpu in partition(&domains, index, count)?.iter().flatten() {
        mask.set(cpu).ok()?;
    }
    Some(mask)
}

fn partition(domains: &[Vec<Core>], index: usize, count: usize) -> Option<&[Core]> {
    // At least two workers per cache, with room for their other tasks. A
    // reserved physics core can leave one cache one core smaller than the rest.
    let total: usize = domains.iter().map(Vec::len).sum();
    let smallest = domains.iter().map(Vec::len).min()?;
    if index >= count
        || count < 4
        || count < domains.len() * 2
        || total < 8
        || total * 2 < count * 3
        || domains.iter().any(|cores| cores.len() > smallest + 1)
    {
        return None;
    }
    let mut offset = 0;
    for (i, cores) in domains.iter().enumerate() {
        let n = (i + 1) * count / domains.len() - offset;
        if index < offset + n {
            // Split a large cache into groups of two or three workers. Allocate
            // proportional core ranges, keeping SMT siblings together.
            let groups = n.div_ceil(3);
            let mut start = 0;
            for g in 1..=groups {
                let end = g * n / groups;
                if index < offset + end {
                    let boundary = |p: usize| (p * cores.len() + n / 2) / n;
                    return cores.get(boundary(start)..boundary(end));
                }
                start = end;
            }
        }
        offset += n;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cores(range: std::ops::Range<usize>) -> Vec<Core> {
        range.map(|id| vec![id, id + 16]).collect()
    }

    #[test]
    fn ten_workers_share_four_groups_without_crossing_cache_or_physics_boundaries() {
        let domains = [cores(1..8), cores(8..16)];
        for (i, range) in [(0..2, 1..4), (2..5, 4..8), (5..7, 8..11), (7..10, 11..16)] {
            for worker in i {
                assert_eq!(
                    partition(&domains, worker, 10).unwrap(),
                    cores(range.clone())
                );
            }
        }
    }

    #[test]
    fn small_or_unbalanced_assignments_use_normal_scheduling() {
        assert!(partition(&[cores(0..7)], 0, 4).is_none());
        assert!(partition(&[cores(0..8)], 0, 2).is_none());
        assert!(partition(&[cores(0..8)], 0, 10).is_none());
        assert!(partition(&[cores(0..4), cores(4..16)], 0, 6).is_none());
        assert!(partition(&[], 0, 4).is_none());
        assert_eq!(partition(&[cores(0..8)], 3, 5).unwrap(), cores(3..8));
    }
}
