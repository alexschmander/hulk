//! Lower bound for a single all-player barrier. Each responder is independent,
//! and every step must reach all responders before another is issued. This
//! deliberately excludes physics, worker compute and codec time.
use clap::Parser;
use serde_json::json;
use simulator_protocol::{STEP_NS, framing};
use std::{
    io::{self, Write},
    net::{SocketAddr, TcpListener, TcpStream},
    thread,
    time::{Duration, Instant},
};

// See k1_step_fixture_uses_xyz_xyzw_and_the_same_wire_layout_on_both_hosts.
// Include a camera and ordered events on every step, a 49-byte wire header,
// the enum tags, and the optional health marker. Length prefixes are additional.
const REQUEST: usize = 49 + 4 + 2024;
const REPLY: usize = 49 + 4 + 704 + 1;
const WARMUP: usize = 250;

#[derive(Parser)]
#[command(about = "Measure the framed TCP barrier, locally or on a trusted LAN")]
struct Args {
    /// Wait for external responders instead of starting local ones.
    #[arg(long, conflicts_with = "connect")]
    listen: Option<SocketAddr>,
    /// Run only responders for a separately started listener.
    #[arg(long)]
    connect: Option<SocketAddr>,
    #[arg(long)]
    lan: bool,
    #[arg(long, default_value_t = 10, value_parser = clap::value_parser!(u8).range(1..=10))]
    peers: u8,
    #[arg(long, default_value_t = 15_000, value_parser = clap::value_parser!(u32).range(1..=1_000_000))]
    steps: u32,
}

fn configure(stream: &TcpStream) -> io::Result<()> {
    stream.set_nodelay(true)?;
    stream.set_read_timeout(Some(Duration::from_secs(30)))?;
    stream.set_write_timeout(Some(Duration::from_secs(5)))
}

fn packet(length: usize) -> Vec<u8> {
    let mut buffer = vec![0x5a; length + 4];
    buffer[..4].copy_from_slice(&(length as u32).to_be_bytes());
    buffer
}

fn responders(address: SocketAddr, count: u8) -> Vec<thread::JoinHandle<io::Result<()>>> {
    (0..count)
        .map(|_| {
            thread::spawn(move || {
                let mut stream = TcpStream::connect_timeout(&address, Duration::from_secs(5))?;
                configure(&stream)?;
                let mut output = packet(REPLY);
                let mut request = Vec::with_capacity(REQUEST);
                loop {
                    match framing::read(&mut stream, &mut request, REQUEST) {
                        Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => return Ok(()),
                        Err(e) => return Err(e),
                        Ok(()) if request.len() != REQUEST => {
                            return Err(io::Error::other("Wrong input length"));
                        }
                        Ok(()) => (),
                    }
                    output[4..13].copy_from_slice(&request[..9]);
                    stream.write_all(&output)?;
                }
            })
        })
        .collect()
}

fn run(listener: TcpListener, args: &Args) -> io::Result<()> {
    let mut streams = Vec::new();
    for _ in 0..args.peers {
        let (stream, _) = listener.accept()?;
        configure(&stream)?;
        streams.push(stream);
    }
    let mut request = packet(REQUEST);
    let mut reply = Vec::with_capacity(REPLY);
    let mut times = Vec::with_capacity(args.steps as usize);
    let mut start = Instant::now();
    for i in 0..WARMUP + args.steps as usize {
        if i == WARMUP {
            start = Instant::now();
        }
        let sent = Instant::now();
        request[4..12].copy_from_slice(&(i as u64).to_le_bytes());
        for (index, peer) in streams.iter_mut().enumerate() {
            request[12] = index as u8;
            peer.write_all(&request)?;
        }
        for (index, peer) in streams.iter_mut().enumerate() {
            framing::read(peer, &mut reply, REPLY)?;
            if reply.len() != REPLY || reply[..8] != request[4..12] || reply[8] != index as u8 {
                return Err(io::Error::other("Mismatched reply"));
            }
        }
        if i >= WARMUP {
            times.push(sent.elapsed().as_nanos() as u64);
        }
    }
    let elapsed = start.elapsed().as_nanos();
    times.sort_unstable();
    let percentile = |per_mille: usize| times[(times.len() * per_mille).div_ceil(1000) - 1];
    let missed = |factor: u64| {
        times
            .iter()
            .filter(|&&t| t > STEP_NS as u64 / factor)
            .count()
    };
    println!(
        "{}",
        json!({
            "transport":"tcp-nodelay", "local_responders":args.listen.is_none(),
            "peers":args.peers, "steps":args.steps, "request_bytes":REQUEST+4, "reply_bytes":REPLY+4,
            "duration_ns":elapsed, "p50_ns":percentile(500), "p95_ns":percentile(950),
            "p99_ns":percentile(990), "p999_ns":percentile(999), "max_ns":times.last(),
            "missed_budgets":{"1x":missed(1),"2x":missed(2),"4x":missed(4),"16x":missed(16)},
            "barrier_only_speed_ceiling":args.steps as f64 * STEP_NS as f64 / elapsed as f64,
        })
    );
    Ok(())
}

fn main() -> io::Result<()> {
    let args = Args::parse();
    let addr = args
        .connect
        .or(args.listen)
        .unwrap_or_else(|| ([127, 0, 0, 1], 0).into());
    if !addr.ip().is_loopback() && !args.lan {
        return Err(io::Error::other("Non-loopback operation requires --lan"));
    }
    let threads = if args.connect.is_some() {
        responders(addr, args.peers)
    } else {
        let listener = TcpListener::bind(addr)?;
        eprintln!("Listening on {}", listener.local_addr()?);
        let threads = if args.listen.is_none() {
            responders(listener.local_addr()?, args.peers)
        } else {
            Vec::new()
        };
        run(listener, &args)?;
        threads
    };
    for thread in threads {
        thread
            .join()
            .map_err(|_| io::Error::other("Responder panicked"))??;
    }
    Ok(())
}
