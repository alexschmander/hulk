# Distributed simulator implementation log

The target is the trusted-LAN release in [the plan](distributed_simulator_plan.md), on top of `34a15daf1`. This log separates checks actually run from release conditions still to verify. No separate physical LAN machines are configured in this worktree. A process split on this host counts as loopback only.

## Where to resume

The [operator guide](../../tools/simulate/distributed/README.md) starts a
match. The [qualification report](distributed_simulator_results.md) records
the hardware, workloads, failed trials, speed distributions and accuracy
checks. All phases have working code. The table distinguishes the checks
performed here from the physical-machine work still needed.

| Phase | Verified here |
| --- | --- |
| 0. Feasibility | Local step timings, ten-peer TCP echo, a real remote stack over loopback and two isolated instances of one namespace |
| 1. Match session | Shared physics, world settings, automatic referee, local Twix and owned MCP including rendering and replay |
| 2. Remote scene | Separate viewer package with embedded assets, late join and real 3D rendering without the backend libraries |
| 3. Interaction | Native desktop edits, referee controls, robot panels, lease recovery after suspension and disconnect during a drag |
| 4. Workers | The eight estimator selections, fresh standing and walking commands, fall recovery, camera epochs and per-worker recordings |
| 5. Match traffic | Ten returns and same-team routing with the upstream GameController and automatic referee in separate Linux network namespaces |
| 6. Replacement | Changed H3 behavior and diagnostic, moved H3 between virtual networks, retained nine peers, tested cancellation, penalties and failed processes |
| 7. Qualification | Independent build graphs, installed packages, fault injection, sustained 5v5 play, CPU placement and playback measurements |

### Remaining physical checks

1. Deploy the independent packages to the wired compute hosts and a
   hardware-accelerated laptop. Run the echo and single-player checks first.
2. Use the [placement matrix](../../tools/simulate/tests/distributed/README.md#measurements)
   and preserve all attempts, including failed repeats. Compare the fastest
   valid co-located run with each real split. Measure the effect of normal
   and high-rate panels with the actual laptop GPU.
3. Perform the [developer handover](../../tools/simulate/tests/distributed/README.md#replacing-the-laptop-player)
   on the laptop, then move that player back. Check discovery, recordings,
   controller traffic and recovery across the real interfaces. The bridge
   runs cannot demonstrate independent schedulers, LAN cost or GPU overhead.

### Implementation entry points

- The [protocol crate](../../crates/simulator-protocol/src/lib.rs) defines
  identities, wire frames and scene messages. The [server](../../tools/simulate/src/distributed/server.rs)
  serializes edits, referee actions, control leases and roster changes. The
  [viewer client](../../crates/simulator-protocol/src/client.rs) uses a separate
  framed connection so ROS-Z discovery and panel traffic can reconnect
  independently of match control.
- The [physics loop](../../tools/simulate/src/simulation.rs) and
  [robot initialization](../../tools/simulate/src/worker.rs) serve local
  and distributed sessions. To investigate a stall, start at the
  [barrier](../../tools/simulate/src/distributed/barrier.rs), then check
  the [sample and command contract](../../tools/simulate/src/exchange.rs)
  and the [worker](../../tools/simulate/src/distributed/robot.rs).
- The [UDP relay](../../tools/simulate/src/relay.rs) carries team and
  controller traffic. The [index](../../tools/simulate/src/distributed/index.rs)
  tracks the separate recordings across handovers. For a wrong selection or
  a stale panel after a handover, compare the [server roster](../../tools/simulate/src/distributed/server/roster.rs)
  with [Twix's instance binding](../../tools/twix/src/remote.rs).

## 2026-12-15 09:19 UTC

- Read the worktree instructions and copied only the missing plan from the base checkout. Verified K1 motion ONNX files, MuJoCo 3.9, ONNX Runtime 1.27.1, Rust 1.100.0 and local Cargo sources. Started an offline build with an isolated target directory.
- Defined session, roster, scene, participant state, control and bounded frame contracts in `simulator-protocol`. Parallel work is underway on the worker, headless scene, UDP adapters, remote Twix and qualification fixtures.
- The match owns a private Zenoh router for scoped ROS-Z. The viewer uses an independent framed JSON connection with bounded latest snapshots, also usable by Python acceptance clients. Each robot has its own binary tick socket and addressed UDP route. This adapts the proposed Zenoh control queries so control and inspection retries have independent lifetimes.
- Remaining work includes integration into the authoritative physics loop, startup and handover, benchmarking, packaging, regression and live validation. No performance or correctness results yet.

## 2026-12-15 09:46 UTC

- Built the physics server, robot executable and client-only Twix with separate feature sets on Linux. The server owns a private router and UDP gateway. Registration now checks the manifest, roster, field, protocol, models and reserved builds. A single shared tick deadline gates logical time. Control, editing, replacement, per-worker recording output and the backend index are wired.
- The first real server and ONNX H1 worker run used loopback, automatic referee, MotionBehavior, no recording and a 16× request. Startup took 2.20 s here. The exact-step smoke test requested 1, 100 and 1000 steps in succession. The sampled scene and worker clocks agreed at ticks 1, 101 and 1101. Each additional step produced a new motor sequence. This short run during concurrent builds is not a throughput trial.
- Latest focused results include 122 local simulator tests with six opt-in tests deferred, 55 headless world and referee tests, six physics exchange tests, 37 worker tests, seven shared protocol tests, seven relay tests and 165 remote-only Twix tests. The local real GameController roundtrips passed for one player and 5v5. A live worker fixture ran two H3 instances, cancellation and recording with ONNX. A scene rebuild regression initially lost ball state. Its position and velocity now survive model reconstruction and the test passes.
- Next checks include real multiplayer and handover runs, recording and disconnect failures, namespace-separated virtual Ethernet, local MCP regressions, installation away from the source tree, benchmarks and physical LAN qualification where resources permit. Untested features remain provisional.

## 2026-12-15 09:52 UTC

- Real local smoke passed with rendering. The stdio MCP worker handled paused images, video, observation, history, parameter transactions, dynamic publication and service calls, discovery of a new robot, cancellation, stopped-session history, cleanup and worker-crash reporting. The opt-in local suite passed all eight estimator settings, dynamic teams with Localization, live additions and disabled MCAP, walking localization and the high-speed panel responsiveness test. Local 2v2 automatic-referee tests passed all four presets and finalized all 16 recordings with zero reported drops.
- Distributed 5v5 passed with the real upstream GameController, first on loopback and then across network namespaces on this same Linux kernel. In the latter run H3 moved between namespaces at ticks 34 and 68 while the controller was Ready. Handover took 1.55 s and 1.62 s respectively. The two sides sent 80 original broadcasts and received exactly 320 teammate injections. Each team used 40 budget units. Automatic mode on the same virtual bridge received all ten return streams, with 120 original broadcasts, 480 deliveries and 60 budget units per team.
- The remote-only desktop ran under Xvfb with software Vulkan against two actual workers. H3 selection, reading a live behavior parameter, stepping, playback, lease handoff, detachment and continued simulation worked. Both recordings reported zero drops.
- Live checks passed for an empty model directory, an invalid recording destination, a bad contract hash, duplicate registration, cancellation, loss while paused, jitter, a stalled worker, stop during a blocked step and recording failure while play continued. The BodyStateOdometry run reported 313,509 paired MCAP samples and receipts without gaps or drops, a walk and turn, a moving ball, fall and recovery. Qualification of the alternate worker build and the broader performance matrix is in progress.

## 2026-12-15 10:04 UTC

- Found and fixed a race during cancelled ONNX startup. Dropping the robot runtime had left a native model load running during process teardown. A regression test failed before the fix and passed afterward. Repeated 24 live cancellations at delays from zero to 150 ms after registration. Each exited with status 1 instead of a signal, and the original player then advanced one tick.
- Built an independent worker with path-following speed scaled to 75% and a new `behavior/workspace_command` publisher using [the candidate fixture](../../tools/simulate/tests/distributed/build_candidate.py). The loopback 5v5 test replaced H3 at tick 51 and restored the original binary at tick 151. Nine peers and the ball stayed put. A repeat audited all 12 committed instances, 656,513 paired MCAP messages and receipts, with zero reported drops. H1 standing and walking passed all eight estimator settings with a fixed five-second warm-up. See [the recorded checks](../../tools/simulate/tests/distributed/README.md#loopback-verification-on-2026-12-15) for the diagnostic, motion, age and pose results, including the earlier acquisition delay.
- Using real native Twix under Xvfb, the operator changed a parameter, inspected logs, staged and committed H3 at tick 50, saw the new topic appear only after commit, switched H3 to H1 and back, dragged the ball, used the referee, stepped and resumed. The three recorded instances finalized cleanly. The original owner resumed after Twix disconnected.
- A ten-peer echo lower bound on this host took 53 µs median and 74 µs p99 over 15,000 loopback exchanges. It excluded physics and worker computation. The first relocatable packaging test passed with source and development libraries hidden in a private mount namespace. The installed host launcher ran two players with MCAP through tick 500. The packaged Twix help exposed the attach option.
- Added a shared playback boundary and revision-aware propagation for live ball parameters, and made failure snapshots preserve the final watchdog counters. Release builds and verification of these changes are underway. Current implementation still needs placement trials, the operator guide, final source and dependency checks and any resulting fixes.

## 2026-12-15 10:24 UTC

- Linked the [operator guide](../../tools/simulate/distributed/README.md) from the simulator README. A real 1v1 run with MCAP and replacement verified shared ball parameter changes both while paused and during an advance of 1,000 ticks. Both teams agreed on the updated mass and reached exactly tick 1040. The backend preserves the remaining step count across a rebuild.
- Ran the current opt-in local dynamic team, profile, localization and panel tests. Ran the local automatic referee on all four presets with recording. The native Twix disconnect-during-drag test restored the original ball and left play paused. A different viewer regained control and advanced to tick 60.
- The latest feature test run passed 73 server, 38 robot, 146 combined, 125 default local simulator and 157 local Twix tests, with opt-in tests counted separately. The local real UDP pipeline timed out once in the shared network namespace and passed in a private loopback namespace. The release MCP smoke test, including EGL rendering, passed with optional step timing enabled. A long temporary directory initially exceeded the Unix socket path limit. A shorter temporary path fixed this without changing the existing MCP API.
- Fixed a worker reservation that could remain pending after a dropped registration reply. Added a deadline across the entire bootstrap, deferred the initial recording join marker until acceptance and made the last acknowledged motor sequence and tick consistent with each scene snapshot.
- Initial optimized screening passed ten of twelve standing cases. One 1v1 and one 5v5 Localization trial lacked field poses at the start of measurement. They are excluded. The initial local 5v5 standing comparison without MCAP missed the 5% regression target with large variation and host CPU pressure. More alternating repeats are needed. Distributed timing now includes gaps between ticks for uninterrupted trials and per-player framed payload sizes. Further measurements must use the updated build.
- In progress are fault tests for independent router loss and abrupt server exit with immediate restart, longer qualification trials, final packaging and role audits. Separate physical LAN machines and a laptop remain unavailable here.

## 2026-12-15 10:45 UTC

- Server termination and immediate port reuse passed with a new session and fresh instance IDs. The old request was rejected and both disconnected workers finalized locally after tick 30. A live test isolated two copies of H3 and closed their private router during operation. The workers detected loss and shut down. A waiting controller now gets the next available step boundary. This fixed observer timeouts under sustained 16× requests.
- Reproduced delayed Localization acquisition in 5v5 and traced it to publication of synthetic frames before the production camera transform was available. For profiles that derive the transform through body state, a bounded wait now gives the production camera geometry subscriber the matching capture time after calibration. It never advances the logical clock. In two diagnostic runs all ten workers acquired field poses by 236 ms standing and 172 ms walking.
- The first complete 5v5 Localization series after that fix passed 12 of 12 fresh trials on loopback. Each ran for 5 simulated seconds of warm-up and 30 uninterrupted seconds with a 16× ceiling. For standing the median was 1.67× without recording and 1.83× with recording. Walking medians were 2.22× and 1.80× respectively. Across 1.8 million advancing motor acknowledgements and 53,770 sampled player observations, worst pose age was 194 ms, maximum position error 2.63 cm and maximum yaw error 0.0128 rad. No stale control, skipped synthetic frames or reported recording drops. These figures precede the next optimization.
- Began overlapping MuJoCo position and velocity preparation with outstanding worker replies. The next control application still requires the complete barrier. If the exchange fails, restore only the view of the last accepted step and terminate. All 75 server tests passed including all four integrators, sensor comparison and a new scene restoration test. Live bounded controls, parameter changes, stall, jitter and stop during a blocked step passed. Paired timings, stricter failure checks, the viewer matrix and sustained automatic match are next.

## 2026-12-15 10:59 UTC

- In three alternating pairs the early position and velocity preparation improved the median 5v5 standing result from 2.58× to 2.97× on this machine. All six sessions passed the fixed correctness gates. The 1v1, 3v3 and 5v5 screen passed all four presets. The extended in-process standing comparison without recording reached 4.52× versus 4.73× for the original checkout across nine pairs, a 4.4% median slowdown. The other three in-process comparisons cleared the 5% regression limit over three pairs each.
- The next 5v5 series passed its first six trials. With severe CPU and memory contention on this shared host, the other six ended at the 100 ms shared deadline. Retain all six as failed trials. The processes stopped without applying a stale packet. A separate stop-during-stall run left the suspended worker waiting past its actuator deadline because the service was waiting on the physics lock before answering Stop. The service now interrupts the pending barrier first and skips a display refresh if it cannot acquire the world within 4 ms. An explicit interrupt does not count as a watchdog. The index includes the logical origin and final acknowledged tick, even if a worker recorded an outstanding grant.
- At a 16× request all four one-player timing trials exceeded the localization age limit before a solver pacing change. Workers now allow up to 2 ms of wall time for a recent, lagging production estimate every four ticks. Disabled or unacquired estimators never trigger this. The policy does not use position error or ground truth. Times are reported separately and the step contract digest distinguishes this revision. One H1 with Localization passed all four reruns. Over 5 + 30 simulated seconds the speeds for standing and walking were 7.63× and 6.45× without MCAP, 6.87× and 7.49× with it. Worst measured age was 214 ms, position error 4.21 cm and yaw error 0.0162 rad. All 60,000 advancing samples and motor checks passed.
- Added a reproducible single-kernel network namespace matrix and native Twix observation workloads. The ranking tool excludes virtual-network rows from host comparisons. All 12 Python qualification tests pass. Pending verification includes repeated suspended stops, updated 5v5 timing, native viewer workload, virtual placement, sustained referee, packaging, alternate build, faults and role regressions. Use the same binaries across trials. Real wired LAN measurements still require separate machines.

## 2026-12-15 11:19 UTC

- Twelve consecutive suspend-then-stop tests passed. Each Stop returned within 90 ms and all workers finalized. A subsequent long-stall trial stopped at the agreed tick but caught one worker inside its own actuator timeout. Its files finalized locally, yet the server knew only about the stack failure. Added a terminal reply carrying the stack error and recording acknowledgement separately, retained draining peers until the socket thread finishes and refreshed recorder state in failure snapshots. This changes the contract digest. Rebuild all workers before the next test.
- The four Cargo role graphs passed the dependency audit. Protocol, server, robot and viewer respectively contained 16, 353, 388 and 640 distinct package names. Installation with the checkout and development libraries hidden passed the grouped two-player MCAP test and viewer CLI check. Build tracking now covers robot dependency edits and Git reference changes.
- The paced worker passed 6/12 of the first long 5v5 series under variable load, then 11/12 in a separate series. The latter loss was a viewer timeout while physics advanced, with I/O pressure of 29% during the trial. Moved atomic index writes off the control thread, keeping one pending complete snapshot. A deliberately blocked index path produced a visible error while play continued and cleared after the path was restored. Subsequent failed long trials under shared-host contention included 40 ms production inference timeouts and 100 ms barrier misses. The runner now preserves bounded per-worker structured log tails and samples CPU, memory and I/O pressure. Do not rank failed trials or extend the deadlines.
- All seven single-kernel network namespace trials passed. Layouts were co-located, one remote, all remote, teams split, mixed teams and a 4+5+1 assignment with H3 first on the reference binary and then on a distinct behavior build. Only H3's executable changed. These rows are excluded from physical LAN ranking.
- A 5v5 Localization automatic-referee match with 120 simulated seconds of activity and recording reached tick 64,004. Both teams and all ten players walked or kicked. The live ball edit completed at tick 34,019 and the match finished 1–0. The relay counted 1,687 broadcasts and 6,748 teammate deliveries. Budget charges were 842 and 845. All ten recordings passed a message and receipt audit with 25,360,664 pairs and zero gaps or reported drops. A separate 5v5 candidate-and-return test passed at ticks 51 and 151. The twelve committed recordings passed the same audit over 768,474 pairs.
- The first simultaneous-match test assumed a second automatic referee would stay in Initial when advanced. It starts its own kickoff. The revised test disables automatic calls in that second match. Pending checks include that correction, the new failure receipt, updated role tests, viewer overhead, final timings, packaging and documentation. No separate physical LAN hosts or laptop have been measured.

## 2026-12-15 11:28 UTC

- Two simultaneous matches passed with separate routers, scopes, clocks and referee state. A backend index write failure was visible while playback continued. Removing the fault restored the index.
- A failed in-flight step now keeps its frozen scene and accepts the worker's terminal recording receipt separately. The test initially treated the expected Failed phase as an immediate end to polling. After fixing the check, nine recorded SIGSTOP trials passed, including the final receipt and scope removal checks. Seven stops during blocked steps also passed. Controls, parameter propagation, restart, jitter, lost-worker recovery and a real worker file-size limit passed in the same 1v1 fault series.
- Rebuilt both service roles and the candidate. The isolated pinned package test reached 500 ticks with MCAP and complete recordings. Twelve Python unit tests, formatting and lint checks passed. The ranking tool now withholds sustained-rate and placement claims for variants with a known failed repeat.
- The previous long series passed 7 of 12 under varying host load. Of twelve native viewer comparison runs ten passed. Two of the three no-Twix trials slowed below 1×. CPU pressure during those trials was 19–22%, compared with 8% in the other no-Twix run. This series cannot establish ordinary viewer overhead.
- Remaining verification includes a fresh long series and profile matrix, a full Rust rerun with the changes to shutdown and recording status, mixed builds on virtual links and a final release report. Physical-LAN throughput and laptop results require other hosts.

## 2026-12-15 11:44 UTC

- Wrote the [measured results](distributed_simulator_results.md), including test conditions, build fingerprints and limitations. The first 12-run 5v5 Localization series after the recording fixes passed with medians of 2.896× standing and 3.189× walking without MCAP, 2.588× and 2.551× with it.
- A separate 15-run interleaved comparison passed. Rendering in software on the compute host cost 8.75% for ordinary panels. Keeping workers off the physics core improved median speed by 8.12% in three pairs. A new registration hint uses the same Linux boot and the actual server core to restrict co-located workers. A worker on another host keeps its CPU set. Checked all ten running masks and tested disjoint, empty and invalid CPU sets.
- The revised release passed another 12/12 long 5v5 trials. Median rates were 3.488× and 3.634× without recording and 2.813× and 2.935× with it. All 1.8 million body samples had fresh motor replies. Maximum sampled age was 234 ms, position error 4.88 cm and yaw error 0.0174 rad. A single H1 passed all four cases at 7.536–8.552×.
- The release test run passed nine protocol, 77 server, 40 worker, 125 default local simulator, 152 combined simulator, 157 local Twix, 168 remote Twix, 169 dual-feature Twix and three egui_bevy tests. The opt-in GPU remote match and real worker/private-router tests also passed. Test sets overlap. The bubblewrap install check passed again.
- Reproduced a missing terminal report when the worker could not write segment.json. After the fix, the worker sent the precise recording error and the peer finalized cleanly. The fault, stall, worker file limit and stop while blocked all passed with recording on.
- Next checks include exercise of every estimator combination, the actual candidate in both teams, isolated rendering, the upstream controller and the split network matrix on the latest builds. The developer acceptance test and physical performance comparison on distinct machines remain external checks.

## 2026-12-15 12:10 UTC

- All eight estimator combinations passed the H1 walking, turning, ball tracking, kick, fall and recovery exercise. Audited 2,312,825 recording samples with paired receipts and 12,006 source-time walking odometry comparisons. The 120-second automatic 5v5 match reached tick 64,038 including warm-up and edits. The ten recordings passed a deep audit of 25,213,717 paired samples and receipts in 3,437,228,796 MCAP bytes.
- All seven single-machine network placements passed the bridge screen. The upstream controller and automatic referee roundtrips passed twice on isolated virtual networks. The first trial with three cores reserved for software rendering passed 11 of 12. One viewport trial failed the step deadline and even the controls varied from 1.031× to 2.966×.
- Added a repeatable [native Twix handover](../../tools/simulate/tests/hsl/README.md#native-twix-and-a-workspace-player) across virtual networks. Twix remained in the developer namespace. H3 changed builds there at tick 50, then moved to compute A at tick 150. The ROS-Z graph confirmed Twix's subscription to the new diagnostic. Both runs passed, including deep checks of all 12 recordings in each. The second handovers took 1.614 s and 1.613 s, with 789,919 paired samples across the recordings.
- Built and packaged each role independently. All four example manifests passed 500 steps with pinned installed roles, including the direct H3 workspace binary. The isolated installed viewer and server tests passed. Repeated all 11 control and fault cases with MCAP. The dependency checks passed for all four graphs. Clippy is clean for the protocol, server, worker and viewer. The default local build reports three prior warnings in the MCP ROS-Z adapter.
- After the manifest additions, nine protocol, 78 server, 41 worker, 125 local and 153 combined simulator tests passed, plus 157 local, 168 remote and 169 combined Twix tests, three egui_bevy tests, the opt-in GPU and real worker tests and six opt-in local runs. The sets overlap.
- The new [motion comparison](../../tools/simulate/tests/distributed/local_motion.py) reproduced a pre-existing runtime panic on a local MCP Stand tap, including on the unchanged baseline. The new smoke test failed before the change. The worker now awaits raw button publications directly in its async task. Tap, hold and interrupted hold passed with rendering and crash recovery enabled.
- Continuing with the local and distributed motion comparison, final release builds and longer timing series. Separate physical LAN and laptop qualification remains outstanding.

## 2026-12-15 12:37 UTC

- Repeated the motion comparison with the same commands in the original local worker, the modified local worker and a distributed H1. The [measurements](distributed_simulator_results.md#comparing-the-same-moves-in-each-backend) include the variability of ball tracking. Verified all eight distributed configurations and 2,577,395 pairs of samples and receipts. Kept the clock, walking and pose gates unchanged.
- The reconnect regression test exposed a half-open old link holding the operator lease. The client now waits for positive confirmation on the new link, including after laptop suspend, and does not replay an old lease operation. Ten protocol tests passed. Native Twix suspended for six seconds, rejoined the same match, reacquired control and paused at tick 4,183. The handover run passed with 2,338,229 pairs in 12 recordings.
- The new active penalty handover test changed H3 in 5v5 and O1 in 1v1, with and without MCAP respectively. At tick 3,500 in the first test, score 1–0, budgets 11,980 and a 44-second penalty survived replacement. A blocked move failed safely. The new player observed penalty and release. Audited 2,361,674 pairs across 11 recordings.
- The second complete 5v5 Localization timing series passed 12 of 12. CPU allocation experiments passed nine of nine. On this host four manually placed groups ran 7.9% faster at the median than the default. Another viewer series passed 11 of 12. A **no-viewer** trial failed H1 localization age at 270 ms. No ranking is drawn from those controls.
- A focused test reproduced an insufficient wait for a solver delayed by 4 ms with a pose 244 ms old. It passed after giving a recent acquired estimate up to 8 ms of wall time to catch up once its lag reaches 216 ms. This keeps the 100 ms barrier, control freshness and 250 ms localization age requirements. Installed pinned server and workers passed 500 steps in an isolated filesystem. Rechecking the full graph, replacement, examples, fault handling and timing on this build. Physical split validation still needs independent machines.

## 2026-12-15 12:51 UTC

- Rebuilt and staged the roles. The installed server, worker and workspace build ran all four example manifests to tick 500. The isolated native Twix joined at tick 50, inspected H1 and closed without interrupting play. The latest bridge handover moved H3 twice and recovered from operator suspension. Its 12 recordings passed the deep audit of 2,233,812 samples and receipts. Both 5v5 Localization replacement cases and all 11 control and fault cases passed.
- Reran the Rust matrix in an isolated network. Ten protocol, 78 server, 41 worker, 125 local and 153 combined simulator tests passed, as did 157 local, 168 remote and 169 combined Twix tests, three egui_bevy tests, the opt-in GPU test and the live worker and router test. The tests overlap. Dependency checks passed for all four independent builds. The three prior local MCP Clippy warnings remain.
- The [third main series](distributed_simulator_results.md#third-series-with-the-longer-wait-for-a-late-estimate) passed 12 of 12 at 1.396–3.854× and up to 220 ms age. All 1,800,000 advancing samples had fresh commands. No watchdogs, frame skips or recording drops were reported. The rank output now includes the sessions, median host rates, individual player timings, maximum command ages and accuracy figures.
- Under higher CPU and memory pressure, the separate interleaved viewer series passed six of twelve. Four runs failed the 100 ms shared deadline and two had motion emergency stops, including a control. Another single-player estimator repeat passed just one of eight under this load. Four reported motion emergency stops. Three stopped at the shared deadline. Two of those lost the underlying reason in the test driver's cleanup error. Verified their server logs at ticks 4,573 and 4,001.
- The regression test for reporting the original player and tick failed before fixing the test driver. Cleanup now uses the original revision and instance of every live override, skips retired sessions and reports both errors on a revision conflict. All 15 Python unit tests pass. Added optional one-way delay and rate limits on new private virtual Ethernet interfaces. Confirmed Linux applied both settings at either end of the developer link. The virtual link screen and reruns with available headroom are next. No physically separate host has been measured.

## 2026-12-15 13:13 UTC

- In addition to the documented role builds, checked the common library and the physics, robot and distributed features separately. The physics-only subset had no player endpoint variant. Matching by value with borrowed fields fixed those compilation errors. All four library checks pass. These internal feature subsets have unused-code warnings. Release executables were byte-identical after that change.
- Two further H1 profile repeats passed five and seven of eight under varying load. The final failure had a fresh low-level command but an old behavior request about seven seconds before joining. The production motion node saw a 120 ms request against its 100 ms limit. The earlier guard let the warm-up clock advance from 100 ms of lag. A focused test reproduced that problem. Catch-up now waits once lag exceeds 60 ms and aborts on a latched emergency stop. The test and the live frozen-clock worker passed. No step duration, production timer or active-match freshness requirement changed.
- The [current worker](distributed_simulator_results.md#current-worker-with-behavior-checks-during-warm-up) passed the full 12-run 5v5 Localization series, 1.474–3.520×, at most 218 ms of localization age, 3.28 cm position error and 0.01322 rad yaw error. All 1,800,000 advancing samples matched fresh commands. All eight H1 estimator combinations passed standing and walking with the normal five seconds of warm-up. Across them, 24,000 body samples matched 24,000 motor increments with 1,408 camera frames, zero skips and 170 ms maximum age.
- A candidate with a private 1 ms motion-command age limit produced the intended emergency stop. The service refused it before commit. Cancellation preserved the old player. Both 5v5 replacement scenarios passed on the updated binaries. The worker and combined simulator suites passed 42 and 154 tests respectively. A local UDP test timed out once and passed five times in isolation. Starting the behavior node after the first filtered packet exposed the missed address announcement deterministically. The fixture now continues announcing like the real controller. The delayed-start test failed before and passed after the fixture fix, using the same eight-second timeout.
- Built local x86-64 Linux archives for all three roles. Verified archive checksums and every installed file after extraction, then ran the pinned MCAP case, isolated native viewer and all four example manifests from those extracted packages. The separate system-library option also passed startup and checksum checks for each role. A second packaging attempt into an existing directory was refused.
- The ten-peer delay sweep passed over virtual Ethernet. Running the new worker through the full virtual placement screen, additional viewer trials and the remaining local regressions. Real physical host validation is still required.

## 2026-12-15 13:26 UTC

- The [virtual placement screen](distributed_simulator_results.md#current-worker-on-virtual-links) passed six of seven unrestricted standing runs. O4 timed out in walk inference and failed the posture gate. A fresh unrestricted repeat passed seven of seven. At 1 Gbit/s and 100 µs each way all seven standing and seven recorded walking runs passed. The walking audit read 18,520,852 sample and receipt pairs from all 70 recordings. The fixture now records runner pressure and can measure a ten-peer echo before starting the match.
- With all ten players across a 1 Gbit/s virtual link at 250 µs per direction, the median echo took 708 µs. A 30-second standing trial achieved 1.015× with 150,000 fresh motor responses and no missed camera frames. All of these links used the same Linux kernel.
- The [current native viewer comparison](distributed_simulator_results.md#native-twix-and-cpu-allocation) passed 12 of 12. The ordinary panels and CPU-rendered viewport reduced median throughput by 12.67%. That misses the 5% goal on this host. Hardware-accelerated laptop cost is still unknown.
- A 120-second 5v5 Localization match ended 1–1. All ten players walked or kicked. The live edit at tick 34,023 preserved playback and the match finished at tick 64,018. Both teams' budgets matched the 1,208 original broadcasts and all 4,832 expected deliveries arrived. The ten recordings contained 25,491,113 verified sample and receipt pairs. Separately verified 3,150,969 pairs in the 23 joined recordings across both H3 replacement scenarios.
- The 126 default and 154 combined simulator tests passed, including the delayed GameController subscriber. The UDP test also passed ten consecutive standalone repeats. Continuing with the local fixtures, native handover, faults and controller checks.

## 2026-12-15 13:36 UTC

- Ten protocol, 78 server, 42 worker, 157 local Twix, 168 remote Twix, 169 combined Twix and three egui_bevy tests passed. The separate GPU viewport and frozen-clock worker and router cases also passed. Rust formatting, whitespace, shell syntax, 106 local Markdown links and 16 Python unit tests checked out. The rendered MCP smoke test passed, including button gestures, recording recovery and worker crash reporting.
- The upstream and automatic controllers passed over the private bridge again. Native Twix followed both H3 handovers at ticks 50 and 150. It recovered after a six-second suspension. All 12 recordings passed the audit. The O5 workspace slot passed both replacement scenarios including penalty preservation. Ten of eleven fault scenarios passed. The blocked-stop run never reached the injection point because O1 timed out in walk inference during warm-up.
- Four of six opt-in local fixtures passed in the combined library. The profile test saw Damping during gamepad control and the dynamic localization test refused a warm-up emergency stop. All six failed on the next default-library attempt under 41–55% CPU pressure. Retained local logs show 40 ms walk inference timeouts in the three dynamic fixtures and the panel fixture. Two callers reported only cancellation of a different worker, masking the failure. Fixing how concurrent startup errors are reported and repeating those tests with the original timeouts.

## 2026-12-15 13:55 UTC

- Reproduced the masked startup error with an H1 cancellation and an O2 failure. The regression test now passes after collecting all initializer errors with their player IDs. All six opt-in local fixtures passed at 0.4–8.1% CPU pressure. The blocked-stop case passed individually and in the complete run of 11 control and fault cases. Kept all timers and motor gates unchanged.
- Rechecked 10 protocol tests, 78 server, 42 worker, 127 default and 155 combined simulator tests, 157 local, 168 remote and 169 combined Twix tests, three egui_bevy tests, the separate GPU test and live router test. All passed. These feature sets overlap. Independent dependency graphs passed. Clippy passed with three existing local MCP warnings. The rendered MCP smoke and the real upstream controller passed again, including a 5v5 local dynamic-team run and the distributed upstream and automatic cases.
- Rebuilt the server after the local diagnostic fix. The unpublished Linux archives contain server `3d4dfa593a35ba06`, worker `c0f42c1cfa5b040b` and Twix `d3e0f2d7f68d00ca` by SHA-256 prefix. The archive and extracted checksums, both isolated package tests and all four example manifests passed. The native H3 handover moved between virtual networks twice and recovered from suspension. Its 12 recordings passed the audit of 2,164,208 sample and receipt pairs.
- The [final package timing series](distributed_simulator_results.md#final-linux-packages) passed 12 of 12. All 1,800,000 advancing samples matched fresh commands. Worst localization age was 190 ms, position error 3.18 cm and yaw error 0.01251 rad. The slowest run achieved 1.077×. In a separate local comparison both builds passed all accuracy gates, but the modified median was 16.5% slower across three pairs. A longer comparison and a new trial separating the viewer's CPU cores are next.
- Added `--rebuild-candidate` to the [developer exercise](../../tools/simulate/tests/distributed/README.md#measurements) to measure from compilation while playing to Twix subscription after handover. The new negative checks reject a frozen clock or a changed process during compilation. All 17 Python tests and invalid-argument checks passed. The live build test is next.

## 2026-12-15 14:03 UTC

- The [live 5v5 rebuild](distributed_simulator_results.md#lifecycle-and-isolation) ran on a virtual developer network with cached Cargo dependencies. The match advanced 11,948 ticks during the 25.83 s build. Twix verified H3's new topic after 29.35 s including the build. The paused swaps at ticks 12,023 and 12,123 took 1.548 s and 1.561 s. Nine peers retained their instances, processes and poses. The ball and clock stayed fixed across each handover. All 12 recordings passed the audit of 7,060,185 sample and receipt pairs in 943,305,915 bytes.
- All 12 [native viewer trials on separate cores](distributed_simulator_results.md#native-twix-and-cpu-allocation) passed their correctness gates. Ordinary log and parameter panels lowered median speed from 2.751× to 2.546×, a 7.46% cost. This misses the 5% goal. The viewer used software Vulkan on the same host as the match.
- The [nine-pair local repeat](distributed_simulator_results.md#in-process-controls) measured 5.475× on the baseline and 5.392× here. The 1.51% slowdown passes the target at 3.83–4.81% CPU pressure. The earlier failed three-pair result remains in the report.
- The next qualification step requires physical hosts. Use the [wired LAN steps](#remaining-physical-checks) above before selecting a multi-machine placement. Keep the explicit launch options and the existing in-process path available. The Linux archives and verification bundle are local to the build directory.

## 2026-12-15 14:12 UTC

- The [installed CPU placement experiment](distributed_simulator_results.md#cpu-placement-with-the-extracted-packages) passed 24 of 24 trials. The four worker groups beat the default in all 12 paired runs on this 16-core host. Walking medians rose from 3.727× to 3.930× without recording and from 2.551× to 2.752× with recording. Both placements sustained 2× under this load. Neither reached 4×. With recorded walking the grouped barrier p99 rose from 2.163 to 3.080 ms.
- Independently checked binary identities, 360,000 steps, 3.6 million matching motor increments and body samples, 211,680 camera frames, 68,350 localization observations, 240 final recording reports and the two separate rankings. The verification bundle includes the trial order, CPU masks, raw results, an offline checker and the source patch against `34a15daf1`. Its source manifest covers 57 changed and 85 added files. Physical LAN and hardware-accelerated laptop measurements remain outstanding.

## 2026-12-15 15:52 UTC

- Restored the local simulator's resizable referee desk in [remote Twix](../../tools/twix/REMOTE_SIMULATOR.md#operate-and-inspect). The scoreboard, desk, player controls and badge drawing now use the same presentation code in both modes. The viewer still receives match state and sends operator commands through the existing protocol. The shared UI is absent from both headless roles.
- Moved snapshot age to the clock details and Workers. The toolbar layout test checks six pane widths while playback, elapsed time, speed and the limiting player change. The desk test opens it with the button and with R, checks side and bottom docking, and verifies that the field regains the space on close. The WGPU test covers field framing, manual zoom, dragging and selecting the top of two overlapping badges. Each badge stays anchored to its own robot.
- Checked native 2v2 and 5v5 sessions on isolated loopback with Xvfb and Mesa lavapipe. Resized both desk layouts, changed players, applied a penalty, released and reacquired control, and verified that a spectator could inspect players without advancing the referee. The extracted viewer (binary SHA-256 prefix `fc058b5438626b0f`) inspected H1 against the earlier server and worker packages and left the match running on disconnect. The rendered MCP smoke test passed. These checks used one machine. The physical LAN checks above remain open.

## 2026-12-15 16:35 UTC

- In a 5v5 Localization match the last complete tick was 2,239. O2 missed
  the 100 ms barrier and its worker reported an actuator timeout. Its motion
  logs also showed a walk inference timeout and a Damping request. Those
  logs do not establish why execution stalled. Suspending O2 for 250 ms on
  the previous release reproduced a terminal failure at the preceding tick.
- Distributed playback now allows two seconds across the entire roster for
  the original grant. A successful response after 100 ms is logged. The
  worker extends its actuator and inference wall waits, keeping the logical
  inference deadline, motor freshness checks and 2 ms integration step.
  [Operator recovery instructions](../../tools/simulate/distributed/README.md#recovering-from-a-slow-frame)
  cover mixed builds, interruption and terminal failures.
- On isolated loopback the packaged 5v5 match recovered O2 on tick 2,240
  after a 1.15 s suspension, then again after 350 ms during playback. All
  ten original players reached tick 5,198 together. In a separate test-only
  O2 build we slept for 1.15 s inside inference after reading the start
  clock. The node clock stayed fixed with 40 ms remaining. Tick 2,240 took
  1,152 ms. All ten players kept the same command generation, received
  1,500 fresh commands each and paused at tick 3,739 with no watchdogs.
- With MCAP enabled, 5v5 Localization passed `jitter`, `stall`, `stop_blocked`,
  `controls` and `replacement`. A stalled worker failed at the last complete
  snapshot and finalized reachable recordings. Stop interrupted the wait
  after the original threshold. The 1v1 delay test passed all eight estimator
  combinations. The separate Rust library runs passed 5 motion, 43 worker,
  78 server, 128 local and 155 combined tests. These runs overlap. Physical
  multi-host timing and host-specific scheduling remain unverified.

## 2026-12-16 21:54 UTC

- Fetched `twix/simulator-integration` at `d81ff7938` and rebuilt Twix and
  both release roles. Added the [manager CLI](../../tools/simulate/distributed/README.md#manage-a-match-from-a-checkout)
  and [Twix setup workspace](../../tools/twix/REMOTE_SIMULATOR.md#start-or-restart-a-match).
  Deployment goes through `scripts/remote_workspace`. The existing operator
  connection carries live edits, playback and ordinary match shutdown.
- Ran 115 plain Twix tests, 116 local-simulator Twix tests, 134 remote Twix
  tests including the software Vulkan test, and 3 simulator-ui tests. The
  Twix suites overlap. Clippy with warnings denied, Rust formatting, Ruff,
  shell syntax and whitespace checks passed.
- All 23 distributed Python tests passed with packaged roles. The live
  [manager test](../../tools/simulate/tests/distributed/README.md#test-managed-deployment)
  used disposable directories, a local SSH stand-in, real rsync, a private
  network namespace and a second address on loopback. It checked scene
  coordinates, advancing after handoff, status without syncing, preserving
  the old match on a fingerprint mismatch, split restart and stale stop.
  A separate SSH daemon on loopback verified a detached 1v1 localization
  launch, status and shutdown through the real workspace script.
- In Twix under Xvfb, dragged H1 and the ball, saved and ran a 5v5 preset,
  checked the worker and referee tiles, cancelled a replacement, dismissed
  and confirmed Stop, and restarted a 1v1 match from the 1024×728 layout.
  Inspected setup at widths from 428 to 1280 pixels.
- Physical multi-host startup, firewall configuration, host-specific
  performance and real GPU behavior remain unverified. These runs used one
  machine. No throughput conclusions follow from the loopback tests.

## 2026-12-16 23:10 UTC

- Implemented [live robot deployments](../../tools/simulate/distributed/README.md#deploy-code-to-a-live-match)
  and the [Twix deployment editor](../../tools/twix/REMOTE_SIMULATOR.md#deploy-robot-code)
  on `twix/simulator-integration`. The default updates all unpinned players
  on their existing hosts. Scope and destination are independent. Remote
  staging and launch use `scripts/remote_workspace`. Twix uses its own
  operator connection for the handover.
- The server checks all placements together and gates activation on every
  candidate reaching `PrimaryState::Initial` at the frozen tick. A stationary
  observation may immediately move a worker to the current referee state.
  Verified that a live Ready referee, score, penalties, budgets, time, ball
  and unselected instance survive the switch. Partial cancellation and a
  rejected binary left the old roster usable.
- The 23 distributed Python tests passed with both package options in the
  [managed deployment test](../../tools/simulate/tests/distributed/README.md#test-managed-deployment).
  They include a recorded split 5v5 deployment to a different build inside
  a 5,000-tick advance. Legacy acceptance cases `controls`, `replacement`,
  `penalty_swap` and `lost` passed. A real SSH daemon on loopback exercised
  1v1 deploy, team pins, status and stop through the workspace script.
- In a separate split run all ten changes landed at tick 1,184 and the
  bounded advance stopped at tick 3,000. The MCAP audit passed for twenty
  recordings with 2,050,147 samples and zero reported drops. An earlier
  observer had exceeded the five-second idle timeout while the CLI ran.
  The test now reconnects after CLI operations.
- Tested native Twix with Xvfb and software Vulkan. Built and deployed
  source with pinned opponents, moved a stack to the local checkout,
  switched both robots during playback and verified inspection rebinding.
  Built a fresh 5v5 match from source, cancelled a pending deployment,
  verified the server acknowledgement, then redeployed all ten players.
- Passed 135 remote Twix tests, 8 protocol tests, 82 physics role tests
  and 48 robot role tests including the separately enabled frozen-clock
  startup test. The role suites overlap. Skipped the manual MuJoCo timing
  benchmark. Rust formatting, Ruff, shell syntax and whitespace checks
  passed. Clippy passed for Twix, protocol and physics. The robot test
  target retains an unrelated item-order warning in `src/reference.rs`.
- All runs used one Linux machine. Separate workspace directories and
  loopback addresses exercised placement. Physical LAN performance,
  cross-host CPU placement and laptop hardware remain unverified. All
  disposable matches are stopped. No live server was updated.

## 2026-12-17 13:38 UTC

- Moved the eight management commands to the [Rust CLI](../../tools/simulator/src/main.rs).
  The root `./simulator` script only locates the checkout and runs Cargo.
  Twix calls the [shared Rust library](../../tools/simulator/src/lib.rs) on
  worker threads and receives acknowledgements for its own requests on the
  live viewer connection. The viewer wire format is unchanged.
- Reproduced the zoxide failure with a missing SSH-relative directory.
  Quiet workspace commands now use literal paths. A missing workspace and
  a stopped match give different guidance. See the [startup instructions](../../tools/simulate/distributed/README.md#manage-a-match-from-a-checkout).
- Passed all 24 distributed tests with packaged roles, including the split
  match and recorded 5v5 replacement. Passed 135 remote Twix tests with
  software Vulkan, four manager tests and ten protocol tests.
  Clippy with warnings denied, Rust formatting, Ruff,
  shell syntax and whitespace checks passed.
- Used a temporary SSH daemon on loopback to start a 1v1 match, inspect it,
  deploy to both teams, pin one team, redeploy the other, unpin and stop.
  Exercised native Twix under Xvfb with a source build and a pinned team.
  Repeated with a packaged 1v1 match, switched both players and verified
  inspection followed a new instance in the same session before stopping.
- All matches used one machine and are stopped. A physical LAN trial with
  a separate laptop and compute host remains outstanding.
