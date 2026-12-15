use simulator_protocol::Process;
use std::{fs, sync::OnceLock, time::Instant};

#[cfg(feature = "physics")]
pub(super) use crate::timing::Histogram;

/// Network counters are host-wide, including loopback. Deduplicate them by host
/// before comparing placements. CPU and resident bytes are for this process.
pub(crate) fn process() -> Process {
    static HOST: OnceLock<String> = OnceLock::new();
    static START: OnceLock<Instant> = OnceLock::new();
    let mut process = Process {
        host: HOST
            .get_or_init(|| {
                let name = fs::read_to_string("/proc/sys/kernel/hostname").unwrap_or_default();
                let boot =
                    fs::read_to_string("/proc/sys/kernel/random/boot_id").unwrap_or_default();
                format!(
                    "{}-{}",
                    name.trim(),
                    boot.trim().get(..8).unwrap_or("unknown")
                )
            })
            .clone(),
        pid: std::process::id(),
        sample_wall_ns: START.get_or_init(Instant::now).elapsed().as_nanos() as u64,
        ..Default::default()
    };
    #[cfg(target_os = "linux")]
    {
        use nix::libc;
        let mut time = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        // SAFETY: time is a live writable timespec for the duration of this call.
        if unsafe { libc::clock_gettime(libc::CLOCK_PROCESS_CPUTIME_ID, &mut time) } == 0 {
            process.cpu_ns = time.tv_sec as u64 * 1_000_000_000 + time.tv_nsec as u64;
        }
    }
    if let Ok(status) = fs::read_to_string("/proc/self/status") {
        process.rss_bytes = status
            .lines()
            .find_map(|line| {
                line.strip_prefix("VmRSS:")?
                    .split_whitespace()
                    .next()?
                    .parse::<u64>()
                    .ok()
            })
            .unwrap_or_default()
            * 1024;
    }
    if let Ok(devices) = fs::read_to_string("/proc/net/dev") {
        for (_, fields) in devices.lines().filter_map(|line| line.split_once(':')) {
            let mut fields = fields.split_whitespace();
            process.net_rx_bytes += fields
                .next()
                .and_then(|n| n.parse::<u64>().ok())
                .unwrap_or_default();
            process.net_tx_bytes += fields
                .nth(7)
                .and_then(|n| n.parse::<u64>().ok())
                .unwrap_or_default();
        }
    }
    process
}
