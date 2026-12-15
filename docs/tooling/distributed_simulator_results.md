# Distributed simulator qualification on Linux

**Start with the server and all workers on one compute host.** Attach Twix
from the laptop. For development, assign a single workspace slot to the
laptop. For speed, measure that placement and the alternatives on the target
machines before moving any computation. The [operator guide](../../tools/simulate/distributed/README.md)
covers both setups.

On 15 December 2026 a single shared Ryzen 9 7950X3D host with 16 cores,
32 hardware threads and 64 GiB of RAM ran the tests below. Processes
communicated over IPv4 loopback or virtual Ethernet between Linux network
namespaces. There was **no second physical host**. These results establish
an achievable local rate and exercise the placement protocol. They cannot
establish LAN latency, laptop cost or a speed advantage for any physical
split.

On this host, also try [four CPU groups](#cpu-placement-with-the-extracted-packages)
for the workers. Keep the physics core free and check the actual CPU and
cache topology before assigning masks.

## 5v5 Localization with one worker process per player

Five 12-trial series passed. The first sustained 2× and the next four
sustained 1× in all four cases. None sustained 4×. The shared 100 ms watchdog
and the 2 ms simulation step were unchanged. All 180,000 steps exceeded
the 125 µs wall budget for 16× in each series. The playback control is a ceiling.

These are results of the main series under their observed loads. Counting
the [separate viewer experiments](#native-twix-and-cpu-allocation) as well,
the second and third builds each passed five of six identical standing
trials with MCAP and Twix off. The ranking tool then withholds a sustained rate
and a viewer comparison for that configuration.

Each trial used a fresh match, the hsl_middle field, large competition,
external referee in Initial, five simulated seconds of warm-up and an
uninterrupted 30 simulated seconds of measurement. The second repeat ran
the cases in reverse order. No additional Twix instance ran in this series.
The test client polled throughout. Speed divides the measured 30 seconds
by elapsed time on the server's monotonic clock.

### Final Linux packages

The fifth series used the same server and worker binaries as the extracted
Linux packages. All 12 trials ran faster than real time. Only standing
without MCAP reached 2× on every repeat. Load increased toward the end of
the series. The median for walking with MCAP is higher than that without
MCAP, but the individual trials overlap.

| Motion | MCAP | Achieved × in trial order | Median × | CPU cores | RSS MiB | RX Mbit/s | Startup s | MCAP MiB |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Standing | Off | 2.502, 2.919, 2.568 | 2.568 | 17.28 | 1,295 | 307 | 2.753 | 0 |
| Standing | On | 2.127, 2.609, 1.077 | 2.127 | 18.93 | 1,322 | 258 | 2.961 | 860 |
| Walking | Off | 3.198, 2.472, 1.469 | 2.472 | 17.32 | 1,293 | 296 | 2.790 | 0 |
| Walking | On | 2.667, 2.722, 1.342 | 2.667 | 20.20 | 1,305 | 319 | 2.796 | 868 |

Across 180,000 steps, 1,800,000 body samples matched 1,800,000 new motor
packets with no stale ticks. All 105,840 due camera frames arrived. The
48,530 player observations were at most 132 ticks apart. Maximum localization
age was 190 ms, position error 0.03172 m and yaw error 0.01250 rad. All
recordings finalized, with 5,477,397,668 MCAP bytes and no reported drops.
No watchdog fired. CPU pressure ranged from 3.2% to 19.2%.

The table gives wall microseconds from fan-out until all ten responses
arrived. Each percentile is the median of the three per-trial histograms.
Maximum is the largest individual wait.

| Motion | MCAP | p50 | p95 | p99 | p99.9 | Maximum |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Standing | Off | 475 | 1,147 | 3,703 | 7,799 | 41,192 |
| Standing | On | 631 | 1,262 | 3,703 | 4,981 | 22,151 |
| Walking | Off | 516 | 1,343 | 3,441 | 5,243 | 13,750 |
| Walking | On | 557 | 942 | 1,671 | 4,456 | 20,276 |

### CPU placement with the extracted packages

A separate experiment paired the extracted server and worker packages under
two CPU assignments. Both reserved CPUs 0 and 16 for physics. The default
launcher left the remaining 15 cores available to every worker. The second
assignment used [four fixed groups](../../tools/simulate/distributed/README.md#optional-cpu-placement-on-one-host)
within the two L3 cache domains. Each trial used ten worker processes on one
host, with no viewer. The order of the two assignments changed after each
pair. The workloads ran in reverse order for the second round and started
with recorded walking in the third.

The table gives all speeds in trial order and the change in the median.
Wait times are the medians of the three per-trial barrier p99 values in
microseconds. The two ranking files stay separate because both CPU
configurations have the same physical host identity.

| Motion | MCAP | Default × | Four groups × | Median ×, default → grouped | Change | p99 µs, default → grouped |
| --- | --- | --- | --- | --- | ---: | ---: |
| Standing | Off | 3.502, 3.071, 3.014 | 3.855, 3.078, 3.158 | 3.071 → 3.158 | +2.83% | 1,442 → 926 |
| Standing | On | 2.827, 2.308, 2.431 | 3.165, 3.096, 2.608 | 2.431 → 3.096 | +27.34% | 1,376 → 1,040 |
| Walking | Off | 3.771, 3.727, 3.158 | 3.930, 3.960, 3.287 | 3.727 → 3.930 | +5.44% | 950 → 770 |
| Walking | On | 2.980, 2.551, 2.479 | 3.170, 2.752, 2.625 | 2.551 → 2.752 | +7.88% | 2,163 → 3,080 |

The groups were faster in all 12 pairs, with overlapping ranges in every
case. Recording while walking gives an example of a trade-off. The grouped
median wait fell from 573 to 496 µs but the p99 increased. Both placements
sustained 2× and neither reached 4×. Linux CPU pressure was 2.64–8.80%.
This was a lighter load than parts of the main series. The same-host results
support trying cache-local groups on this machine. A split across physical
hosts still needs a separate measurement.

All 24 trials passed. There were 360,000 steps, 3,600,000 body samples,
3,600,000 new motor packets and 211,680 camera frames. All matched,
with zero stale commands or skipped frames. Across 68,350 player
observations the largest gap was 138 ticks. Maximum localization age
was 210 ms, position error 0.04511 m and yaw error 0.01916 rad.
The workers finalized 10,809,795,584 MCAP bytes. No watchdog fired
and no recorder reported a lost sample or log entry.

### Current worker with behavior checks during warm-up

The fourth series also checks the age of behavior requests on the private
warm-up clock. One earlier startup had fresh low-level commands while the
last behavior decision was already 120 ms old. The current worker gives
behavior time to catch up above 60 ms of lag and rejects a latched emergency
stop before admission. This changes neither the 100 ms maximum production
command age nor the 40 ms inference timeout.

| Motion | MCAP | Achieved × in trial order | Median × | CPU cores | RSS MiB | RX Mbit/s | Startup s | MCAP MiB |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Standing | Off | 3.520, 1.474, 1.966 | 1.966 | 16.25 | 1,296 | 240 | 2.830 | 0 |
| Standing | On | 2.400, 1.971, 1.741 | 1.971 | 18.24 | 1,325 | 240 | 2.823 | 858 |
| Walking | Off | 2.072, 2.286, 2.895 | 2.286 | 17.07 | 1,289 | 281 | 2.786 | 0 |
| Walking | On | 2.737, 2.159, 1.534 | 2.159 | 19.09 | 1,319 | 262 | 2.844 | 875 |

The 12 clean trials paired 1,800,000 body samples with 1,800,000 fresh motor
sequence increments. There were 105,840 due camera frames. No stale controls,
skipped frames, watchdogs or sample and log drops were reported. The 48,160
player observations were at most 132 ticks apart. Maximum localization age
was 218 ms, position error 0.03278 m and yaw error 0.01322 rad. Recording
totalled 5,447,068,271 MCAP bytes. CPU pressure ranged from 3.6% to 14.6%.
Only walking with MCAP off reached 2× in all three trials.

The median per-trial barrier p99 ranged from 2.589 to 3.441 ms. The longest
single barrier took 37.249 ms while standing with MCAP enabled. The next
section gives the same workload on an earlier build under different host
load. Comparing series cannot isolate the effect of a software change.

### First series

| Motion | MCAP | Achieved × in trial order | Median × | CPU cores | RSS MiB | RX Mbit/s | Startup s | MCAP MiB |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Standing | Off | 3.071, 3.488, 3.501 | 3.488 | 18.74 | 1,286 | 411 | 2.772 | 0 |
| Standing | On | 2.304, 2.901, 2.813 | 2.813 | 20.67 | 1,321 | 336 | 2.722 | 848 |
| Walking | Off | 3.239, 3.634, 3.716 | 3.634 | 18.98 | 1,287 | 436 | 2.773 | 0 |
| Walking | On | 2.935, 2.933, 3.040 | 2.935 | 21.21 | 1,322 | 349 | 2.811 | 864 |

The remaining columns are medians. CPU counts occupied logical cores across
the server and ten players. Summed endpoint RSS can count shared pages more
than once. RX uses one network counter per host, including loopback, headers,
the private router and observation traffic. Loopback TX equals RX. Startup
covers server initialization through match readiness. MCAP includes the
workers' warm-up files. CPU pressure over individual trials, including launch
and cleanup, ranged from 3.0% to 10.4%.

The 1,800,000 advancing body samples matched 1,800,000 motor sequence
increments. Every active Custom reply carried a new command stamped at the
granted logical time. No sample showed a stale motor tick. This checks SDK
freshness and does not infer which observation an asynchronous policy used.
The run captured 105,840 due camera frames, zero producer skips, no
watchdogs, no reported sample or log drops and 5,388,439,986 bytes of MCAP.
All 120 committed workers finalized their segment reports.

The 33,610 per-player observations included samples during playback and at
the end, with at most 136 ticks between observations. Maximum field pose
age was 234 ms. Maximum position and yaw error were 0.04873 m and 0.01739
rad. All sampled players remained upright. Walking displaced each robot
2.629–2.641 m over the measured interval.

### Second series after integration fixes

The second series used the same methodology and different build fingerprints.
It completed all 180,000 steps. The first four trials varied from 1.511× to
2.247×. The last four ranged from 2.740× to 3.530× on the same binaries.
CPU pressure ranged from 3.4% to 14.9%. Carry the full range when planning
capacity on a shared host.

| Motion | MCAP | Achieved × in trial order | Median × | CPU cores | RSS MiB | RX Mbit/s | Startup s | MCAP MiB |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Standing | Off | 1.581, 2.757, 3.388 | 2.757 | 17.52 | 1,297 | 329 | 2.804 | 0 |
| Standing | On | 2.247, 1.828, 2.882 | 2.247 | 18.97 | 1,324 | 272 | 2.812 | 857 |
| Walking | Off | 1.802, 2.345, 3.530 | 2.345 | 17.23 | 1,295 | 282 | 2.798 | 0 |
| Walking | On | 1.511, 2.167, 2.740 | 2.167 | 18.98 | 1,324 | 262 | 2.881 | 875 |

This repeat matched 1,800,000 advancing samples with 1,800,000 fresh motor
sequence increments and 105,840 due camera frames. There were no skipped
frames, stale motor ticks, watchdogs or sample and log drops. MCAP totalled
5,443,399,624 bytes. The 45,810 player observations were at most 134 ticks
apart. The largest localization age was 210 ms, with worst position error
0.04088 m and yaw error 0.01915 rad.

### Third series with the longer wait for a late estimate

The third series used the same server and a worker with the revised solver
wait. All 12 trials passed. Only walking with MCAP stayed above 2× in all
three repeats. CPU pressure ranged from 2.7% to 13.7%. A higher median when
walking does not establish that walking is cheaper than standing.

| Motion | MCAP | Achieved × in trial order | Median × | CPU cores | RSS MiB | RX Mbit/s | Startup s | MCAP MiB |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Standing | Off | 3.285, 1.818, 2.649 | 2.649 | 17.46 | 1,294 | 317 | 2.817 | 0 |
| Standing | On | 2.809, 1.396, 2.130 | 2.130 | 18.96 | 1,314 | 259 | 2.780 | 858 |
| Walking | Off | 3.854, 3.688, 1.984 | 3.688 | 19.15 | 1,286 | 433 | 2.870 | 0 |
| Walking | On | 2.934, 2.944, 2.500 | 2.934 | 20.96 | 1,319 | 349 | 2.760 | 865 |

Across 180,000 steps, all 1,800,000 body samples matched fresh motor sequence
increments with no stale ticks. All 105,840 due camera frames were present.
The 41,750 player observations were at most 138 ticks apart. The largest
localization age was 220 ms. Maximum position error was 0.04449 m and maximum
yaw error was 0.01672 rad. All recordings finalized, totalling 5,426,179,111
MCAP bytes. There were no watchdogs or sample and log drops.

The ranking command reports the median of each trial's barrier percentiles.
These are wall microseconds from fan-out until all ten responses arrive.
The maximum is the worst individual barrier across the three trials.

| Motion | MCAP | p50 | p95 | p99 | p99.9 | Maximum |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Standing | Off | 500 | 1,008 | 2,359 | 4,325 | 7,251 |
| Standing | On | 606 | 1,475 | 3,211 | 4,850 | 24,424 |
| Walking | Off | 393 | 696 | 950 | 3,211 | 8,279 |
| Walking | On | 532 | 877 | 1,147 | 3,965 | 18,210 |

### Where the time went in the first series

Durations are in µs. Each percentile is the median of three per-trial
histogram estimates. The maximum is the worst of all three runs. Bins use
64 subdivisions per power of two. Integration and preparation of the next
step overlap waiting for replies, so the component durations overlap.

| Motion | MCAP | Span | p50 | p95 | p99 | p99.9 | Max |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| Standing | Off | Complete step | 500 | 1,196 | 2,392 | 3,277 | 11,412 |
| | | Physics | 197 | 295 | 373 | 434 | 4,290 |
| | | Camera and sample assembly | 1 | 180 | 557 | 680 | 4,080 |
| | | Barrier | 393 | 737 | 2,294 | 2,818 | 8,775 |
| Standing | On | Complete step | 647 | 1,229 | 1,753 | 4,325 | 14,864 |
| | | Physics | 199 | 295 | 365 | 426 | 8,093 |
| | | Camera and sample assembly | 1 | 193 | 631 | 786 | 5,474 |
| | | Barrier | 541 | 877 | 1,180 | 3,899 | 13,421 |
| Walking | Off | Complete step | 492 | 918 | 1,311 | 3,965 | 8,676 |
| | | Physics | 170 | 283 | 393 | 438 | 503 |
| | | Camera and sample assembly | 1 | 184 | 299 | 442 | 7,887 |
| | | Barrier | 401 | 705 | 1,016 | 3,867 | 5,145 |
| Walking | On | Complete step | 623 | 1,147 | 1,491 | 3,375 | 18,231 |
| | | Physics | 170 | 244 | 311 | 356 | 6,140 |
| | | Camera and sample assembly | 1 | 207 | 365 | 524 | 956 |
| | | Barrier | 524 | 868 | 1,147 | 3,277 | 18,091 |

The table below gives the median of each player's per-trial round-trip
percentiles over the 12 trials, in µs, and how often that player's response
was last. The counts sum to 180,000. No player consistently dominated.

| Player | p50 | p99 | p99.9 | Last to reply |
| --- | ---: | ---: | ---: | ---: |
| H1 | 217 | 799 | 1,196 | 15,417 |
| H2 | 216 | 819 | 1,106 | 15,223 |
| H3 | 219 | 795 | 1,057 | 15,116 |
| H4 | 223 | 807 | 1,098 | 15,744 |
| H5 | 224 | 811 | 1,163 | 18,868 |
| O1 | 226 | 799 | 1,073 | 18,592 |
| O2 | 228 | 811 | 1,114 | 19,490 |
| O3 | 230 | 811 | 1,163 | 19,175 |
| O4 | 232 | 840 | 1,147 | 20,937 |
| O5 | 231 | 803 | 1,098 | 21,438 |

Mean observation and response sizes across cases were 1,981–1,985 and
770–773 bytes. The median player p50 for encoding and decoding was about
5 µs. With recording off, publication took about 11 µs, SDK synchronization
91–95 µs and the socket interval 158–166 µs. With recording on, these grew
to 33–34 µs, 127–133 µs and 229–231 µs. The socket interval includes worker
execution. Host clocks were never subtracted from each other.

In a separate lower-bound experiment ten concurrent TCP responders exchanged
2,081-byte requests and 762-byte responses for 15,000 steps. The barrier took
59 µs at p50, 84 µs at p95, 110 µs at p99, 266 µs at p99.9 and 752 µs at
maximum. This omitted the simulator and robot graph. Overlapping the next
MuJoCo position and velocity calculations with the barrier improved the
median of three alternating standing pairs from 2.58× to 2.97×. Fresh
commands are still required before applying the next controls.

### Synthetic network cost

The same echo executable also ran on opposite ends of a private Linux
bridge. Ten responders shared one virtual Ethernet link to the server.
Each row covers 15,000 exchanges after warm-up. Linux `netem` applied the
specified rate and fixed delay to both ends of that link. Each latency is
the time in microseconds until **all ten** replies arrived.

| Rate per direction | Added delay per direction | p50 | p95 | p99 | p99.9 | Maximum | Echo ceiling × |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Unrestricted | 0 µs | 97 | 104 | 114 | 121 | 154 | 21.14 |
| 1 Gbit/s | 0 µs | 213 | 222 | 232 | 378 | 1,454 | 9.34 |
| 1 Gbit/s | 100 µs | 411 | 432 | 595 | 3,197 | 6,837 | 4.72 |
| 1 Gbit/s | 250 µs | 706 | 713 | 720 | 748 | 1,264 | 2.83 |
| 1 Gbit/s | 500 µs | 1,207 | 1,219 | 1,231 | 1,249 | 2,199 | 1.66 |

These are single trials on one kernel, with no physics or inference. At
250 µs of delay per direction the median exchange alone exceeds the 500 µs
budget for 4×. Measure the actual link using the [two-host echo command](../../tools/simulate/distributed/README.md#test-and-choose-a-placement)
before moving production workers.

## Player counts and estimator presets

The shorter screen used one fresh trial per cell, five simulated seconds
of warm-up and six seconds of standing without MCAP. The final two columns
give the range across player counts of the mean encoded size per advancing
player, in bytes. All 12 cells passed. A single screening trial does not
establish a sustained rate.

| Preset | 1v1 × | 3v3 × | 5v5 × | Observation | Result |
| --- | ---: | ---: | ---: | ---: | ---: |
| MotionBehavior | 11.612 | 9.869 | 6.328 | 1,956–1,962 | 764–766 |
| Filtering | 9.815 | 6.365 | 4.433 | 1,977–1,985 | 765–768 |
| BodyStateOdometry | 8.994 | 6.606 | 5.295 | 1,977–1,985 | 765–767 |
| Localization | 7.463 | 5.121 | 3.428 | 1,977–1,985 | 766–770 |

With one HULK and no opponents, one fresh 30-second Localization trial per
case reached 8.552× standing and 8.497× walking without MCAP, and 7.536×
and 7.931× with it. All 60,000 steps had fresh commands. Peak age was
228 ms, position error 0.04088 m and yaw error 0.01672 rad. The four runs
used 2.38–2.66 CPU cores and 414–440 MiB of summed endpoint RSS.

All eight estimator flag combinations passed three seconds each of standing
and walking. All combinations with localization acquired a field pose within
the five-second warm-up.
The tests counted 24,000 body samples, 24,000 fresh motor sequence advances
and 1,408 camera frames without skips. The worst sampled localization age,
position error and yaw error were 82 ms, 0.01792 m and 0.00907 rad.

All eight also passed a separate 1× motion exercise. H1 walked 0.255–0.259 m
over three seconds and turned 0.577–0.580 rad. A kick moved the ball
0.909–1.190 m. Maximum ball position and velocity error in the tracking
probe were 0.00068 m and 0.0212 m/s. Each robot detected the induced fall,
reset its camera epoch, reached upright Prepare and returned to Custom
control in Initial. The eight recordings contained 2,312,825 paired samples
and receipts in 269,903,458 bytes. Matching 12,006 walking odometry samples
by their source timestamps gave a maximum displacement error of 0.11635 m
and maximum yaw error below 0.000001 rad.

### Comparing the same moves in each backend

A [second exercise](../../tools/simulate/tests/distributed/local_motion.py)
paired the eight distributed runs with eight fresh sessions on each local
MCP build. The first version let ROS-Z discovery determine when to pause
after looking at the ball. One kick travelled 0.279 m farther than in the
original simulator. The revised test uses a fixed observation window on
both backends, starts walking at tick 2,001 and applies the same commands
at the same ticks through the kick. Each range covers the eight profiles.

| Backend | Walk in 3 s, m | Turn in 2 s, rad | Kick travel in 2 s, m | Detected fall | Recovered |
| --- | ---: | ---: | ---: | ---: | ---: |
| Local `34a15daf1` | 0.2569–0.2576 | 0.5769–0.5793 | 0.8728–0.9409 | 8/8 | Untested after tap failure |
| Local with changes | 0.2569–0.2599 | 0.5760–0.5793 | 0.8637–1.0242 | 8/8 | 8/8 |
| Distributed on loopback | 0.2541–0.2592 | 0.5761–0.5835 | 0.8706–0.9717 | 8/8 | 8/8 |

Against the original local build the largest paired differences were
0.00326 m walking, 0.00658 rad turning and 0.08495 m kick travel. Against
the updated local build the largest kick difference was 0.1536 m. Even
the two local runs differed by up to 0.0969 m. All kicks moved the ball.
These checks do not establish deterministic contact trajectories. In the
separate ball tracking probe, each backend's largest position error was
below 0.0007 m and velocity error below 0.022 m/s. The independent probes
sample at different points in the same stationary observation window.

On the original build, tapping Stand during recovery panicked inside the
async MCP input task. The baseline comparisons consequently ended at fall
detection. The updated MCP task awaits each button publication. Tap, hold
and cancellation passed in the rendered smoke test. The distributed runs
also passed the source-time odometry audit with 12,006 paired walking
samples. Across all eight recordings the audit checked 2,577,395 sample
and receipt pairs in 302,396,198 bytes. Maximum displacement error was
0.12188 m and yaw error below 0.000001 rad.

## Placement on virtual Ethernet

These are individual screening runs on **one kernel**, with five seconds
of warm-up and six measured seconds of standing in 5v5 Localization. The
server and all workers shared the processor. The server's network namespace
provided the traffic counters, so bridge traffic and loopback are included.
CPU and memory cover all 11 processes. The ranking tool excludes these runs
from physical placement comparisons.

| Placement | × | CPU cores | RSS MiB | RX / TX Mbit/s | Startup s | Barrier p99 µs |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| All on server | 3.392 | 18.11 | 1,279 | 392 / 392 | 2.747 | 1,868 |
| Only H3 across bridge | 3.660 | 18.35 | 1,277 | 404 / 437 | 2.714 | 942 |
| All players across bridge | 3.280 | 18.31 | 1,269 | 241 / 534 | 2.770 | 2,048 |
| Separate teams | 3.555 | 18.63 | 1,279 | 336 / 497 | 2.740 | 2,163 |
| Mixed teams | 3.630 | 18.61 | 1,275 | 338 / 500 | 2.772 | 942 |
| 4+5+1, reference H3 | 3.471 | 18.31 | 1,281 | 310 / 496 | 2.786 | 1,294 |
| 4+5+1, candidate H3 | 3.170 | 18.19 | 1,280 | 301 / 459 | 2.712 | 1,933 |

### Current worker on virtual links

These are fresh 5v5 Localization matches with five seconds of warm-up and
six uninterrupted simulated seconds at a 16× request. In each limited-link
trial, Linux added 100 µs of delay and a 1 Gbit/s rate limit **per direction
per virtual host**. Players on compute A still used loopback. One trial
per cell checks routing and timing sensitivity. Changing load prevents a
speed ranking across these runs.

| Placement | Unrestricted standing × | Limited standing × | Limited walking with MCAP × | Limited walking barrier p99 µs |
| --- | ---: | ---: | ---: | ---: |
| All on server | 0.999 | 2.005 | 2.741 | 1,196 |
| Only H3 across bridge | 0.769 | 1.761 | 2.280 | 1,425 |
| All players across bridge | Failed | 1.712 | 1.859 | 3,932 |
| Separate teams | 1.124 | 1.974 | 2.169 | 1,540 |
| Mixed teams | 1.221 | 1.446 | 2.401 | 1,196 |
| 4+5+1, reference H3 | 0.565 | 1.479 | 2.399 | 1,950 |
| 4+5+1, candidate H3 | 2.707 | 1.522 | 2.213 | 1,720 |

In the unrestricted screen O4's walk inference timed out 2.16 simulated
seconds into warm-up. The checker rejected the fallen player at tick 2,509.
Both limited-link screens passed all seven layouts. The 420,000 samples
across them matched 420,000 fresh motor sequence increments and 24,640
camera frames with zero skips. Worst localization age was 144 ms. The
walking screen finalized 2,211,223,255 MCAP bytes without reported drops.
Reading all 70 recordings verified 18,520,852 sample and receipt pairs.
Runner CPU pressure was 3.6–11.7% in the limited standing trials and
2.4–8.6% in the limited walking trials. The co-located control alone varied
by more than 2× even though it never traversed a limited link.

Repeating the unrestricted screen with a ten-peer echo immediately before
the matches yielded a median echo time of 82.9 µs. All seven passed. In
table order the rates were 2.575×, 2.570×, 2.576×, 2.877×, 2.762×, 2.727×
and 2.336×. CPU pressure ranged from 5.9% to 10.5%. The 210,000 samples
matched fresh commands, all 12,320 camera frames arrived and localization
age peaked at 232 ms. The earlier failed run still rules out a claim of
repeatable success.

With all ten workers on the far side of the bridge, 250 µs per direction
and 1 Gbit/s, the echo median rose to 708 µs. A 30-second standing trial
achieved **1.015×**. Its actual worker barrier measured 1,425 µs at p50,
3,867 µs at p95 and 5,767 µs at p99. All 150,000 commands were fresh,
8,820 camera frames arrived and localization age peaked at 48 ms. The mean
rate just cleared real time in this trial. The long tail and lack of
repeats leave very little evidence of headroom. The echo alone exceeded
the 500 µs budget for 4×.

Repeating that 30-second test with the final Linux binaries gave a 707 µs
echo median and **1.614×** playback. The worker barrier measured 1,016 µs
at p50, 1,475 µs at p95 and 2,228 µs at p99. All 150,000 commands were
fresh. The 8,820 camera frames arrived without skips. Maximum localization
age was 106 ms. CPU pressure was 2.3%, compared with 9.8% in the earlier
1.015× trial. With virtually identical echo times, a different host load
still left a wide spread in achieved speed. Neither trial sustained 2×.

## Native Twix and CPU allocation

These are separate, interleaved 5v5 standing trials with the same warm-up,
duration, profile and speed request. MCAP was off. This experiment used the
builds before the CPU placement change, server `8151342e528f6ddb` and worker
`0b80afd510057098`. The additional viewer was the actual remote Twix
executable under Xvfb with Mesa's CPU Vulkan renderer and three
llvmpipe threads. It selected H3. All 15 trials passed. Twix CPU and memory
are separate from the server and worker counters. CPU sampling here includes
the viewer's attached warm-up interval.

| Workload | Achieved × | Median × | Change | Twix cores | Twix RSS MiB |
| --- | --- | ---: | ---: | ---: | ---: |
| No Twix | 3.020, 3.115, 3.009 | 3.020 | — | — | — |
| Viewport only | 2.646, 2.711, 2.535 | 2.646 | −12.38% | 2.94 | 680 |
| Parameter and log panels | 2.756, 2.781, 2.703 | 2.756 | −8.75% | 2.48 | 524 |
| Four high-rate text panels | 2.716, 2.704, 2.378 | 2.704 | −10.47% | 2.71 | 528 |
| Workers off CPUs 0 and 16, no Twix | 3.265, 3.321, 3.192 | 3.265 | +8.12% | — | — |

Under shared software rendering the ordinary viewer **missed** the 5%
overhead target. The viewport fills the available window, so the viewport-only
case also rasterized more pixels than the panel cases. Test again with a
hardware-accelerated viewer on a different host.

An additional trial series restricted the match to 13 physical cores and
the renderer to three other cores on this same machine. Eleven of 12 passed.
With no Twix the three trials achieved 2.966×, 1.031× and 2.321×. With
ordinary panels they achieved 1.865×, 2.907× and 1.025×. The second viewport
trial hit the step deadline at tick 390. The variation in the control alone
precludes a useful overhead estimate from this series.

CPUs 0 and 16 were the two hardware threads of the server's chosen core.
Keeping the workers off them helped in every pair. The server now advertises
that reservation at registration. Workers apply it only on the same Linux
boot, within the CPU set they inherited. A separate compute host keeps its
whole allocation.

A second experiment rotated three CPU assignments on the second build of
the server and worker. Each trial ran 5v5 Localization standing without MCAP
or Twix for 5 + 30 simulated seconds. All nine passed.

| CPU allocation for the ten workers | Achieved × | Median × |
| --- | --- | ---: |
| All CPUs except 0 and 16 | 3.555, 3.455, 2.795 | 3.455 |
| One L3 cache per team | 3.881, 3.435, 3.123 | 3.435 |
| Four groups of two, three, two and three players | 3.905, 3.728, 3.413 | 3.728 |

The four groups won all three rounds, with a 7.9% median improvement on this
CPU. The ranges overlap. The [operator guide](../../tools/simulate/distributed/README.md#optional-cpu-placement-on-one-host)
gives the exact masks so operators can test placement on their own hardware.
No machine-specific grouping is selected automatically.

In another interleaved viewer series on the second build, all nine Twix runs
passed. Only two of three controls passed. At tick 9,440 H1 had an estimate
270 ms old, above the 250 ms gate. This disqualifies the control series.
The worker had been allowing up to 2 ms of wall time for a recent, lagging
estimate. A regression test with a 4 ms delay failed before increasing that
allowance to 8 ms during the last camera interval, then passed.

A separate series on the third build passed six of 12. Its first round
passed all four cases. Of the remaining eight trials, four failed the
100 ms deadline and two had motion emergency stops. One emergency stop was
in a no-viewer control. Runner CPU pressure over the failing trials ranged
from 24.1% to 48.2% and memory pressure reached 22.7%. These failures
preclude a reliable viewer comparison. A subsequent H1 profile check under
contention also triggered the deadline in three trials and motion emergency
stops in four. The server retained the last acknowledged tick throughout.

On the current worker all 12 interleaved viewer trials passed. The same
Xvfb and software Vulkan setup rendered H3 on the match host.

| Workload | Achieved × | Median × | Change | Twix cores | Twix RSS MiB |
| --- | --- | ---: | ---: | ---: | ---: |
| No Twix | 2.605, 2.510, 2.144 | 2.510 | — | — | — |
| Viewport only | 2.533, 2.100, 2.129 | 2.129 | −15.17% | 2.94 | 691 |
| Parameter and log panels | 2.233, 2.192, 2.056 | 2.192 | −12.67% | 2.53 | 536 |
| Four high-rate text panels | 2.389, 2.132, 1.677 | 2.132 | −15.05% | 2.76 | 540 |

The ordinary viewer again missed the 5% target in this configuration. The
median includes the cost of rendering on the same CPU as the match. The
control also slowed across rounds. These figures cannot isolate the cost of
serving snapshots and ROS-Z inspection to a separate laptop.

For the final package comparison we reserved 13 physical cores for the match
and three for native Twix. The match used CPUs 0–12 and 16–28. The viewer
used CPUs 13–15 and 29–31. These processes still shared memory, power
limits and one kernel. All 12 trials passed.

| Workload | Achieved × | Median × | Change | Twix cores | Twix RSS MiB |
| --- | --- | ---: | ---: | ---: | ---: |
| No Twix | 2.835, 2.714, 2.751 | 2.751 | — | — | — |
| Viewport only | 2.354, 2.564, 2.544 | 2.544 | −7.54% | 2.96 | 630 |
| Parameter and log panels | 2.546, 2.909, 2.531 | 2.546 | −7.46% | 2.58 | 511 |
| Four high-rate text panels | 2.437, 2.475, 2.582 | 2.475 | −10.04% | 2.74 | 516 |

Two of the three ordinary panel trials were slower than their no-viewer
controls. The median missed the 5% goal even with separate CPU sets.
Use a hardware-accelerated viewer on a different physical host for the
remaining acceptance measurement.

## In-process controls

The [local performance harness](../../tools/simulate/tests/performance.py)
alternated a release build from `34a15daf1` with the modified local MCP
worker on the same host, with the same warm-up, duration, player count,
profile and speed ceiling. All 36 trials passed their local localization
and recording checks. The local harness checks end-of-run localization.
The distributed series also sampled while running.

| Motion | MCAP | Pairs | Base median × (range) | Modified median × (range) |
| --- | --- | ---: | --- | --- |
| Standing | Off | 9 | 4.730 (0.454–4.973) | 4.522 (3.202–5.498) |
| Standing | On | 3 | 2.789 (2.278–3.994) | 3.774 (3.694–4.091) |
| Walking | Off | 3 | 3.256 (2.856–5.047) | 4.762 (4.621–4.946) |
| Walking | On | 3 | 3.573 (2.915–3.922) | 4.063 (2.872–4.063) |

Standing without MCAP missed the 5% regression target after the first three
pairs. The nine-pair comparison passed at a 4.4% median slowdown. Background
load varied substantially. These measurements do not establish an improvement
to local execution. For an owned, single-machine experiment the existing
in-process path remains the faster measured option.

A fresh standing comparison without MCAP after the startup diagnostic fix
missed the target. In trial order the original build achieved 1.911×,
3.735× and 3.746×. The modified build achieved 2.539×, 3.119× and 4.337×.
All ten poses met the accuracy requirements in both builds. The modified
build won two individual pairs but its median across the three trials
was **16.5% slower**. The rising rates for both builds make the small
sample sensitive to trial order.

The longer repeat used the same two binaries for nine fresh pairs with
recording off. Median speed was **5.475×** (5.049–5.672×) on `34a15daf1`
and **5.392×** (5.124–5.680×) on this branch. The modified build was
faster in six of nine pairs. The **1.51% median slowdown** passes the
local 5% target in this run. Both builds acquired all ten field poses.
Linux CPU pressure ranged from 3.83% to 4.81% between each trial's
`START` and `RESULT` lines, excluding process startup. This repeat gives
a more stable estimate under light load. The shorter failed comparison
still matters when budgeting time on a busy machine.

## Lifecycle and isolation

- The [live developer rebuild](../../tools/simulate/tests/distributed/README.md#measurements)
  kept the reference H3 and the other nine processes running during
  compilation. The fixture changed path-following speed and added
  `behavior/workspace_command`. Cargo recompiled the behavior node and
  simulator worker in 25.67 s with cached dependencies. From starting the
  fixture to build completion took 25.83 s. The match advanced from tick 62
  to 12,010. All ten original instances and PIDs were still present when
  the match paused at tick 12,023.

  H3 switched to the edited stack in **1.548 s**. The first verified Twix
  subscription to its new topic came **29.35 s** after starting the build,
  including the pause, preflight, private warm-up, handover, rebinding and
  graph queries. H3 moved to compute A in 1.561 s at tick 12,123. The
  diagnostic disappeared. Neither commit advanced time or moved the nine
  peers or ball. All 12 recordings passed the audit of 7,060,185 pairs in
  943,305,915 bytes. Compilation ran in the developer network namespace on
  the same CPU as the match. A real laptop can have a different build cost.
- The Linux x86-64 role archives passed both archive checksums and all
  extracted-file checksums. The host used glibc 2.41. ELF version tables
  for all three packages reference symbols up to `GLIBC_2.39`. Rebuild on
  a compatible system if the target has an older runtime. Each single-role
  package also passed the CLI check with system libraries selected. The
  four installed example manifests all reached tick 500 after extraction.
- In 5v5 Localization the candidate changed the path-following behavior and
  added `behavior/workspace_command`. H3 switched to it at tick 51 in 1.549 s
  and back to the reference at tick 151 in 1.546 s. The nine other processes,
  instances and articulated poses and the ball stayed unchanged at each
  handover. The diagnostic appeared only with the candidate. A deep audit
  validated 767,789 sample and receipt pairs in 62,059,045 MCAP bytes across
  the 12 committed instances.
- With the final Linux binaries the developer slot changed to the edited
  build in 1.641 s at tick 50 and moved back to compute A in 1.614 s at
  tick 150. Twix followed both changes. Nine other player PIDs, instance
  IDs and poses stayed unchanged. Suspending the operator at tick 841
  expired the lease. It reconnected by tick 3,677 with the match still
  running. The 12 recordings passed the audit of 2,164,208 pairs in
  260,009,001 bytes. These times exclude compilation and come from virtual
  Ethernet on one host.
- A [virtual Ethernet test](../../tools/simulate/tests/hsl/README.md#native-twix-and-a-workspace-player)
  kept native Twix on the developer network across both commits. At tick 50
  H3 changed builds on that network in 1.781 s. The ROS-Z graph showed Twix
  subscribed to the new diagnostic. At tick 150 H3 moved to compute A in
  2.071 s. Twix selected the new instance and the diagnostic was absent.
  The match reached tick 251 after viewer exit. All 12 recordings passed
  the audit, with 838,061 paired samples and receipts in 68,725,967 bytes.
- In a repeat, a second Twix process took the operator lease during play.
  Suspending that process at tick 976 let both the lease and its old socket
  expire. Play advanced to tick 3,868 while Twix was suspended. The same
  operator reconnected and reacquired control by tick 4,116. After viewer
  exit the fixture regained control and paused at tick 4,183. The 12
  recordings passed a deep audit of 2,338,229 sample and receipt pairs.
- A 5v5 automatic match replayed a goal request and penalized H3 for
  pushing. At tick 3,500 H3 changed builds in 1.805 s. Repositioning was
  blocked. The score stayed 1–0, the message budgets stayed at 11,980 and
  the penalty clock at 44 seconds. The new player remained in the penalty
  position, received the penalty and then its release. All 11 recordings
  passed a deep audit of 2,361,674 paired samples and receipts. The same
  checks passed for O1 in a 1v1 BodyStateOdometry run with MCAP disabled.
- A second test used H1 and O1 with BodyStateOdometry. O1 switched to the
  candidate and back in 1.550 s and 1.557 s. Killing a newly committed O1 at
  a clean pause prevented playback until another instance joined. In both
  tests replacement times measure staging through commit, excluding compilation.
- The current 5v5 worker passed both H3 cases again. With a deliberately
  shortened motion timeout in a private parameter tree, a candidate entered
  emergency stop before admission. The server refused it and the original
  H3 could continue. Across the two cases, 23 joined instances produced
  346,330,761 MCAP bytes. The recording audit verified 3,150,969 pairs.
  Rejected attempts without a join boundary were excluded.
- Repeating the virtual network handover on the current build with native
  Twix took 1.557 s to load the modified H3 at tick 50 and 1.547 s to move
  H3 to compute A at tick 150. All nine other processes stayed in place.
  The operator suspended at tick 939, expired and reconnected by tick 3,980.
  The audit verified 2,277,465 pairs in 12 recordings. A separate 5v5
  Localization test with MCAP disabled changed O5 to the modified build
  and back, and verified another handover during an active O5 penalty.
- The [native desktop exercise](../../tools/twix/REMOTE_SIMULATOR.md)
  also covered H3 selection, logs, a parameter write, candidate topic
  discovery, drag cancellation and operator reconnection. A separate
  installed-package test mounted only the viewer package and host graphics
  libraries in its client namespace. Twix joined at tick 50, bound to H1,
  stayed attached for 500 ticks and closed. The server advanced to tick 551
  afterward. The installed server and workers separately passed a pinned
  500-tick match with MCAP and no checkout.
- In the 1v1 fault suite, jitter remained visible without lost steps. A
  suspended worker during an advance failed the session with the last
  acknowledged poses and the blocking player. Stop during a blocked request
  returned before the 100 ms watchdog. A killed server caused local recorder
  finalization and allowed immediate restart on the same address. An old
  request could not mutate the new match. Private-router loss was exercised
  independently with a live ONNX worker.
- Two matches with the same H1 name had distinct scopes, router discovery,
  clocks and referee state. Bad contracts, duplicate claims, missing weights,
  unusable recording roots and occupied replacement positions were rejected.
  Cancelling during warm-up preserved the active player. An MCAP file limit
  and a failed final worker receipt were reported separately from other
  players' complete recordings. A failed backend index write was visible
  while the match advanced and cleared after the destination recovered.

## Team traffic

The [upstream GameController test](../../tools/simulate/tests/hsl/README.md)
used revision `a6cc98b` and 1× playback. A Linux bridge separated the backend,
two compute groups, a developer worker and the upstream controller. In Ready
the test moved H3 between network namespaces at ticks 33 and 65 in 1.557 and
1.548 seconds. It checked the new process's network namespace and current
controller state before resuming.

Both teams received the right sides, kickoff and player-specific penalties and
releases. The controller's wall clock continued during a physics pause. It
marked returns stale and accepted new returns from all ten players after
resume. The final snapshot showed 100 originals and 400 teammate injections
over 40 directed routes. Each team spent 50 of its 12,000 messages. A fresh
match on the same network with the automatic referee produced 120 originals,
480 deliveries, 130 return packets and remaining budgets of 11,940 per team.

On loopback a 5v5 automatic Localization match with MCAP ran through 120
simulated seconds of activity. All ten players walked or kicked. The live
ball edit at tick 34,031 preserved running playback. At the final pause the
teams had sent 2,280 originals and delivered 9,120 teammate messages, with
1,260 controller returns and 10,860 messages left per team. A paused edit
and one exact step brought the match to tick 64,038. No watchdog fired.
Reading all ten MCAP sets verified 25,213,717 sample and receipt pairs in
3,437,228,796 bytes, with no gaps or dropped samples.

Repeating the 120-second match on the current worker ended 1–1 at tick
64,018 after a live edit at tick 34,023 and the final paused edit and step.
All ten players walked or kicked. The backend counted 1,208 broadcasts,
4,832 teammate deliveries and 1,260 controller returns. Remaining budgets
were 11,397 and 11,395. No watchdog fired. The ten recordings contained
25,491,113 verified sample and receipt pairs in 3,532,942,990 bytes.

## Failed trials and limits

These results include development runs on a shared machine. Earlier, a
fast single-player run outpaced the asynchronous solver. An estimator
check now gives a recently lagging solver bounded wall time. It does not feed
field truth to the estimator. A camera publication race also delayed initial
acquisition. The worker now waits briefly for matching body geometry when
that geometry comes from the production body-state nodes.

The [development log](distributed_simulator_progress.md) preserves runs
which failed before and after those changes. Under contention, some 5v5
series passed only six or seven trials of twelve. Failure logs included
production inference timeouts, motion emergency stops and the shared step
deadline. An earlier viewer comparison passed ten trials out of twelve.
Two no-viewer trials fell below 1×. These trials used a 40 ms walk inference
timeout and 100 ms shared deadline. The [later recovery change](../../tools/simulate/distributed/README.md#recovering-from-a-slow-frame)
extends the wall wait for distributed playback. A clean series establishes what this
machine achieved under those conditions. It cannot guarantee that speed
under unrelated CPU, storage or memory load.

In a later 1v1 fault run, ten cases passed and one stopped before the
requested injection. O1's walk inference had exceeded 40 ms during
warm-up. At higher load the six opt-in local simulator fixtures also failed.
Runner CPU pressure was 41–55% and memory pressure reached 31%. The local
logs showed the same 40 ms timeout in four cases. In two, joining the
initializers in roster order hid the original error behind a teammate's
cancellation. Local startup now reports every failing slot and its cause.
This changes diagnostics only. The blocked-stop case passed in isolation
at tick 60 and again at tick 57 in a clean run of all 11 control and fault
cases. All six local fixtures passed again at 0.4–8.1% CPU pressure,
including the full estimator and gamepad exercise. These repeats used the
same production timers. A successful retry does not remove a failed trial
from the qualification record.

## Reproduce the comparison

Use the [qualification commands](../../tools/simulate/tests/distributed/README.md)
and [real controller procedure](../../tools/simulate/tests/hsl/README.md).
The measured release builds used Rust 1.100.0, MuJoCo 3.9.0, ONNX Runtime
1.27.1 and this worktree on top of `34a15daf1`. The table gives SHA-256
prefixes for matching the series with its per-session manifests.

The final Linux packages contain server `3d4dfa593a35ba06`, reference
worker `c0f42c1cfa5b040b` and Twix `d3e0f2d7f68d00ca`. The workspace fixture
was `056a8f29af9ba879`. The server digest changed on rebuilding after the
local startup diagnostic fix. The last three binaries stayed byte-identical.

| Input | First series | Second series | Third series | Current worker |
| --- | --- | --- | --- | --- |
| Server | `d692fcd9a134b3f6` | `107439a6360e08ec` | `107439a6360e08ec` | `107439a6360e08ec` |
| Reference worker | `9cbc9ad0396c00e6` | `d69446f0e902bfcb` | `83f71948af04ab8a` | `c0f42c1cfa5b040b` |
| Worker models | `fa325c41173c37b2` | `fa325c41173c37b2` | `fa325c41173c37b2` | `fa325c41173c37b2` |
| Field | `5552943889d2b28f` | `5552943889d2b28f` | `5552943889d2b28f` | `5552943889d2b28f` |
| Step and required schemas | `c068d4cfea23af38` | `c068d4cfea23af38` | `c068d4cfea23af38` | `c068d4cfea23af38` |
| Remote Twix | `d1e665b5fd9ddf6d` | `d3e0f2d7f68d00ca` | `d3e0f2d7f68d00ca` | `d3e0f2d7f68d00ca` |
| Candidate worker | `bfb1a982fd5626fc` | `1fa6788e99c034f2` | `9bae22d53759b2a2` | `056a8f29af9ba879` |
