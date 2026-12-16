//! Keep CPU-heavy robot tasks off the physics core on larger Linux hosts.
#[cfg(all(target_os = "linux", feature = "local"))]
pub(crate) use linux::{configure_child, restore_child};
#[cfg(all(target_os = "linux", feature = "physics"))]
pub(crate) use linux::{physics, worker};

#[cfg(all(not(target_os = "linux"), feature = "physics"))]
pub(crate) fn physics() {}
// Standalone workers inherit their process mask, set once at registration.
#[cfg(not(all(target_os = "linux", feature = "physics")))]
pub(crate) fn worker() {}
#[cfg(all(not(target_os = "linux"), feature = "local"))]
pub(crate) fn configure_child(_: &mut tokio::process::Command) {}
#[cfg(all(not(target_os = "linux"), feature = "local"))]
pub(crate) fn restore_child() {}

#[cfg(all(target_os = "linux", feature = "distributed", feature = "robot"))]
mod grouping;

#[cfg(all(
    target_os = "linux",
    any(feature = "physics", all(feature = "distributed", feature = "robot"))
))]
fn cpus(text: &str) -> Option<Vec<usize>> {
    use nix::sched::CpuSet;
    let mut cpus = std::collections::BTreeSet::new();
    for range in text.trim().split(',') {
        let (start, end) = range.split_once('-').unwrap_or((range, range));
        let start: usize = start.parse().ok()?;
        let end: usize = end.parse().ok()?;
        if start > end || end >= CpuSet::count() {
            return None;
        }
        cpus.extend(start..=end);
    }
    Some(cpus.into_iter().collect())
}

/// One optional hint in the startup handshake. CPU numbers only have meaning
/// on the same running kernel. A worker cannot infer the server's choice from
/// its own affinity mask, even when both processes share the same machine.
#[cfg(feature = "distributed")]
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct PhysicsCore {
    boot: String,
    cpus: Vec<usize>,
}

#[cfg(all(feature = "distributed", target_os = "linux"))]
mod reservation {
    use super::PhysicsCore;
    use sha2::{Digest, Sha256};

    fn boot() -> Option<String> {
        let value = std::fs::read_to_string("/proc/sys/kernel/random/boot_id").ok()?;
        let id = uuid::Uuid::parse_str(value.trim()).ok()?;
        Some(format!("{:x}", Sha256::digest(id.as_bytes())))
    }

    #[cfg(feature = "physics")]
    pub(crate) fn physics_core() -> Option<PhysicsCore> {
        Some(PhysicsCore {
            boot: boot()?,
            cpus: super::linux::reserved()?,
        })
    }

    #[cfg(feature = "robot")]
    fn exclude(
        mut mask: nix::sched::CpuSet,
        local_boot: &str,
        reserved: &PhysicsCore,
    ) -> Option<nix::sched::CpuSet> {
        if reserved.boot != local_boot {
            return None;
        }
        for &cpu in &reserved.cpus {
            mask.unset(cpu).ok()?;
        }
        // Respect cpusets and taskset, including a deliberate pin to just
        // the same core. Never widen the inherited set.
        (0..nix::sched::CpuSet::count())
            .any(|cpu| mask.is_set(cpu).unwrap_or(false))
            .then_some(mask)
    }

    #[cfg(feature = "robot")]
    pub(crate) fn standalone_worker(reserved: Option<&PhysicsCore>, slot: Option<(usize, usize)>) {
        use nix::{
            sched::{sched_getaffinity, sched_setaffinity},
            unistd::Pid,
        };
        #[cfg(feature = "physics")]
        super::linux::standalone();
        let current = Pid::from_raw(0);
        let Ok(mask) = sched_getaffinity(current) else {
            return;
        };
        let workers = reserved
            .and_then(|core| exclude(mask, &boot()?, core))
            .unwrap_or(mask);
        let grouped = slot.and_then(|slot| super::grouping::select(mask, workers, slot));
        if let Some(group) = grouped
            && sched_setaffinity(current, &group).is_ok()
        {
            return;
        }
        if workers != mask {
            let _ = sched_setaffinity(current, &workers);
        }
    }

    #[cfg(all(test, feature = "robot"))]
    #[test]
    fn only_a_shared_kernel_can_reserve_cpus_inside_the_inherited_mask() {
        use nix::sched::CpuSet;
        let mut allowed = CpuSet::new();
        for cpu in [1, 2, 5] {
            allowed.set(cpu).unwrap();
        }
        let mut server = PhysicsCore {
            boot: "compute-a".into(),
            cpus: vec![1, 5],
        };
        assert!(exclude(allowed, "compute-b", &server).is_none());
        let remaining = exclude(allowed, "compute-a", &server).unwrap();
        for cpu in 0..CpuSet::count() {
            assert_eq!(remaining.is_set(cpu).unwrap(), cpu == 2);
        }
        server.cpus.push(2);
        assert!(exclude(allowed, "compute-a", &server).is_none());
        server.cpus = vec![CpuSet::count()];
        assert!(exclude(allowed, "compute-a", &server).is_none());
    }
}

#[cfg(all(feature = "distributed", feature = "physics", target_os = "linux"))]
pub(crate) use reservation::physics_core;
#[cfg(all(feature = "distributed", feature = "robot", target_os = "linux"))]
pub(crate) use reservation::standalone_worker;
#[cfg(all(feature = "distributed", feature = "physics", not(target_os = "linux")))]
pub(crate) fn physics_core() -> Option<PhysicsCore> {
    None
}
#[cfg(all(feature = "distributed", feature = "robot", not(target_os = "linux")))]
pub(crate) fn standalone_worker(_: Option<&PhysicsCore>, _: Option<(usize, usize)>) {}

#[cfg(all(target_os = "linux", feature = "physics"))]
mod linux {
    use super::cpus;
    use nix::{
        sched::{CpuSet, sched_getaffinity, sched_setaffinity},
        unistd::Pid,
    };
    use std::{cmp::Reverse, collections::BTreeSet, fs, path::PathBuf, sync::OnceLock};

    #[cfg(feature = "local")]
    const INHERITED_CPUS: &str = "HULK_SIMULATOR_INHERITED_CPUS";
    struct Placement {
        #[cfg(feature = "local")]
        inherited: CpuSet,
        physics: CpuSet,
        workers: CpuSet,
        #[cfg(feature = "distributed")]
        reserved: Vec<usize>,
    }

    fn cache_size(cpu: usize) -> usize {
        let root = PathBuf::from(format!("/sys/devices/system/cpu/cpu{cpu}/cache"));
        fs::read_dir(root)
            .into_iter()
            .flatten()
            .filter_map(|entry| {
                let path = entry.ok()?.path();
                let level: usize = fs::read_to_string(path.join("level"))
                    .ok()?
                    .trim()
                    .parse()
                    .ok()?;
                let size = fs::read_to_string(path.join("size")).ok()?;
                let size = size.trim();
                let (number, multiplier) = if let Some(number) = size.strip_suffix('K') {
                    (number, 1024)
                } else if let Some(number) = size.strip_suffix('M') {
                    (number, 1024 * 1024)
                } else {
                    (size, 1)
                };
                Some((
                    level,
                    number.parse::<usize>().ok()?.checked_mul(multiplier)?,
                ))
            })
            .max()
            .map_or(0, |(_, size)| size)
    }

    fn discover() -> Option<Placement> {
        let allowed = sched_getaffinity(Pid::from_raw(0)).ok()?;
        let mut cores = BTreeSet::new();
        for cpu in 0..CpuSet::count() {
            if allowed.is_set(cpu).ok()? {
                let siblings = fs::read_to_string(format!(
                    "/sys/devices/system/cpu/cpu{cpu}/topology/thread_siblings_list"
                ))
                .ok()?;
                cores.insert(cpus(&siblings)?);
            }
        }
        // Leave smaller or restricted hosts to the OS scheduler. Reserve a whole
        // physical core, including its SMT siblings, within the inherited mask.
        if cores.len() < 8 {
            return None;
        }
        let core = cores
            .into_iter()
            .filter(|core| {
                !core.is_empty() && core.iter().all(|&cpu| allowed.is_set(cpu).unwrap_or(false))
            })
            .max_by_key(|core| {
                let cpu = core[0];
                let frequency = fs::read_to_string(format!(
                    "/sys/devices/system/cpu/cpu{cpu}/cpufreq/cpuinfo_max_freq"
                ))
                .ok()
                .and_then(|text| text.trim().parse::<u64>().ok())
                .unwrap_or(0);
                (cache_size(cpu), frequency, Reverse(cpu))
            })?;
        let mut workers = allowed;
        for &cpu in &core {
            workers.unset(cpu).ok()?;
        }
        let mut physics = CpuSet::new();
        physics.set(core[0]).ok()?;
        Some(Placement {
            #[cfg(feature = "local")]
            inherited: allowed,
            physics,
            workers,
            #[cfg(feature = "distributed")]
            reserved: core,
        })
    }

    static PLACEMENT: OnceLock<Option<Placement>> = OnceLock::new();

    fn placement() -> Option<&'static Placement> {
        PLACEMENT.get_or_init(discover).as_ref()
    }

    #[cfg(feature = "distributed")]
    pub(super) fn reserved() -> Option<Vec<usize>> {
        Some(placement()?.reserved.clone())
    }

    #[cfg(all(feature = "distributed", feature = "robot"))]
    pub(super) fn standalone() {
        // A combined build running the robot executable must not discover
        // a second physics core on the worker host.
        let _ = PLACEMENT.set(None);
    }

    // The owned MCP server also processes observations. Exclude it from the
    // physics core, then restore the original set before its child discovers
    // the same placement. No affinity is widened beyond that inherited set.
    #[cfg(feature = "local")]
    pub(crate) fn configure_child(command: &mut tokio::process::Command) {
        command.env_remove(INHERITED_CPUS);
        if let Some(placement) = placement() {
            let inherited = (0..CpuSet::count())
                .filter(|&cpu| placement.inherited.is_set(cpu).unwrap_or(false))
                .map(|cpu| cpu.to_string())
                .collect::<Vec<_>>()
                .join(",");
            command.env(INHERITED_CPUS, inherited);
        }
    }
    #[cfg(feature = "local")]
    pub(crate) fn restore_child() {
        let Some(cpus) = std::env::var(INHERITED_CPUS)
            .ok()
            .and_then(|text| cpus(&text))
        else {
            return;
        };
        let mut inherited = CpuSet::new();
        for cpu in cpus {
            if inherited.set(cpu).is_err() {
                return;
            }
        }
        let _ = sched_setaffinity(Pid::from_raw(0), &inherited);
    }

    pub(crate) fn worker() {
        if let Some(placement) = placement() {
            let _ = sched_setaffinity(Pid::from_raw(0), &placement.workers);
        }
    }
    pub(crate) fn physics() {
        if let Some(placement) = placement() {
            let _ = sched_setaffinity(Pid::from_raw(0), &placement.physics);
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        #[test]
        fn parses_kernel_cpu_lists_and_rejects_invalid_ranges() {
            assert_eq!(cpus("0,16\n"), Some(vec![0, 16]));
            assert_eq!(cpus("2-4,9,3"), Some(vec![2, 3, 4, 9]));
            assert_eq!(cpus("4-2"), None);
            assert_eq!(cpus(""), None);
            assert_eq!(cpus(&CpuSet::count().to_string()), None);
        }
    }
}
