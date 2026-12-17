# Qualify a distributed simulator build

Run these commands from the repository root in the simulator runtime environment.
Use Linux, Python 3.11 or newer, the simulator assets and matching builds of
`simulator-server`, `simulator-robot` and `rosz`. The deep recording audit uses
the Python `mcap` package and the local MCP comparison uses `jsonschema`.
Use release builds and idle machines for performance runs.
The examples assume separate output paths for each run.

```sh
tests=tools/simulate/tests/distributed
bin=${CARGO_TARGET_DIR:-target}/release
out=target/distributed-evidence
mkdir -p "$out"
python3 -m unittest discover -s "$tests"
```

All launchers keep the server and workers in separate processes. Loopback
uses an ephemeral match port. External referee fixtures need UDP ports 3838,
10024 and 10005 on the server. Keep them separate from any other simulator
or GameController using those ports. Use a private test network for LAN runs.
The attached benchmark and replacement helper take the operator lease. Release
the lease in Twix first. Only use fresh benchmark sessions with no live edits.

## Test managed deployment

Run `cargo test --locked -p simulator-manager -p simulator-protocol` for
scenario, workspace and viewer tests. The Python acceptance suite drives
the Rust CLI through `./simulator`. It also checks that a remote shell's
custom `cd` cannot redirect commands or obscure a missing workspace.

Set `SIMULATOR_TEST_PACKAGE` to an absolute directory containing packaged
`server/` and `robot/` roles. The test uses disposable checkouts under
`target/`, real rsync, a local SSH stand-in and the packaged processes.
It exercises a saved starting scene, clock alignment, operator handoff,
read-only status, failed restart, profile change and session-guarded stop.
It also tests cancelling a partly staged group, rejecting the wrong binary,
team pins, keeping a live referee in Ready, moving one robot onto the laptop
and back, and replacing every unpinned player while running. The split test
checks fresh instances, retained groups and Initial at tick zero.
Optionally set `SIMULATOR_TEST_CANDIDATE` to an absolute package directory
with a compatible, different robot binary. This adds a recorded 5v5 match,
a switch of all ten instances during a 5,000-tick advance and a check of the
handover tick and all twenty recording entries in the server index.

For split deployment use an isolated Linux network namespace with a test
address. The following command requires unprivileged user namespaces.

```sh
export SIMULATOR_TEST_PACKAGE="$PWD/target/roles"
unshare --user --map-root-user --net sh -ec '
  ip link set lo up
  ip address add 192.0.2.1/32 dev lo
  SIMULATOR_TEST_LAN_IP=192.0.2.1 python3 -B -m unittest discover tools/simulate/tests/distributed
'
```

Without `SIMULATOR_TEST_LAN_IP`, both groups run on loopback in one workspace.
Without a package the live test is skipped. Neither configuration measures
performance on physical hosts.

## Local acceptance

```sh
python3 "$tests/acceptance.py" --server "$bin/simulator-server" \
    --robot "$bin/simulator-robot" --rosz "$bin/rosz" \
    --directory "$out/acceptance" \
    controls isolation replacement lost jitter stall stop_blocked restart disk segment_fault index_fault profiles motion
python3 "$tests/acceptance.py" --server "$bin/simulator-server" \
    --robot "$bin/simulator-robot" --rosz "$bin/rosz" \
    --directory "$out/all-motions" --all-profiles --record motion
python3 "$tests/acceptance.py" --server "$bin/simulator-server" \
    --robot "$bin/simulator-robot" --rosz "$bin/rosz" \
    --directory "$out/team" --hulks 5 --opponents 5 \
    --profile localization --record --seconds 120 automatic replacement penalty_swap
```

Each case starts a fresh match. Results go to `results.jsonl`, with server
and worker logs, the manifest, recording files and failure tracebacks in the
case directories. The runner exits unsuccessfully if any check fails.

To compare the one-player motion trials above against the in-process
simulator, point the following command at a local `simulator-mcp` build.
Use a short temporary directory so the worker's Unix socket fits.

```sh
uv run --no-project --with jsonschema python "$tests/local_motion.py" \
    --binary "$bin/simulator-mcp" --distributed "$out/all-motions/results.jsonl" \
    --output "$out/local-motion.jsonl"
```

The comparison launches a new owned H1 session per profile. It uses the
same head, walk, turn and kick commands at 1×. Both sessions start walking
at tick 2,001 regardless of ROS-Z discovery time. It checks ball tracking,
displacement, positive turn, kick travel, fall and recovery independently.
The output includes each paired observation and the signed differences
in metres and radians, distributed minus local. Use `--until-fall` for
older builds such as `34a15daf1` whose MCP button task panics on tap.
This stops after detecting the fall and leaves `recovered` null.

- `controls` checks the single operator, exact single steps at each speed,
  duplicate requests, stale revisions, drag commit and disconnect, observer
  detach, reset, whistle and holding a button during pause.
- `isolation` starts two automatic matches with the same H1 name on one
  network. It cross-checks the router scopes, applies kickoff to just one
  match and verifies independent clocks and shutdown.
- `parameters` uses `--rosz` to change the ball mass live. Run with
  `--hulks 1 --opponents 1` to check mirroring to the opposite team,
  propagation into a replacement process and exact step counts across edits.
- `replacement` targets H3 when present and H1 in smaller rosters. It checks
  blocked placement, repositioning, incompatible contract, missing models,
  unwritable output, duplicate and stale joins, warm-up cancellation and two
  committed replacements. Use `--candidate /path/to/other/simulator-robot
  --diagnostic relative/topic` for the different-build check. The default uses
  a fresh process from the reference executable for both replacements.
  The target defaults to H3 when present and H1 otherwise. For an opposing
  player use e.g. `--hulks 1 --opponents 1 --slot opponents/1 replacement`.
- `penalty_swap` scores once using a retried goal request, penalizes the
  selected player and changes its stack under the automatic referee. It
  verifies the penalty placement and timer, score, team budgets, peer
  identities and the new player's response to the penalty and its release.
- `lost` terminates the new child after a clean commit, checks the vacant
  slot blocks play and recovers with a fresh process.
- `jitter` suspends one worker for 1.15 seconds across a single step. It
  checks for one sample and a fresh command from every original player at
  the same clock boundary, then repeats shorter delays during playback.
  `stall` keeps the worker suspended through the shared two-second deadline
  and checks the final scene and recordings. `stop_blocked` checks that Stop
  interrupts a pending tick after 150 ms.
- `restart` abruptly kills the owned server, verifies worker
  shutdown and reuses the endpoint for a fresh match. The new server must
  reject a request addressed to the previous session.
  `disk` uses a temporary per-process file limit on an owned MCAP
  writer to reproduce a write error. No system disk needs to be filled.
  `segment_fault` blocks one worker's final local receipt and verifies the
  server still receives the specific recording failure.
  `index_fault` blocks the server's index destination, checks that the error
  is visible during playback and restores it before shutdown.
- `profiles` uses all eight estimator combinations. It samples standing over
  three seconds after a five-second warm-up. This functional check allows up
  to ten extra simulated seconds to acquire a field pose and records the
  actual warm-up. With `--rosz` it also measures walking. `motion` checks
  private graphs, ball observations, walking, turning,
  a kick, a fall and reset. Add `--all-profiles` to repeat other cases for all
  estimator selections.
- `automatic` checks kickoff, game returns, side assignments, budget changes,
  sustained play and a paused ball edit. At ten seconds or longer it also
  moves the ball midway through play and verifies automatic resumption.
  For the real external GameController run
  [roundtrip.sh](../hsl/roundtrip.sh) with its `--distributed`, `--namespaces`
  or `--attach` mode at 1×. Linux network namespaces exercise routing on a
  single machine. They supply no evidence of real LAN speed.

## Inspect recording contents on the worker

The launchers verify clean stop, worker and server metadata, per-instance
boundaries, logging and parameter output, drop counts, MCAP inventory and
file footers. Disabled recording must produce no MCAP. The following deeper
check reads each message and pairs it with its receipt. It checks schemas,
publisher sequences, logical and wall clocks and the warm-up boundary.
Give it a clean worker instance directory, or the root of a clean run without
failed or cancelled instances. Keep the failed attempts for diagnosis.

```sh
python3 "$tests/acceptance.py" --server "$bin/simulator-server" \
    --robot "$bin/simulator-robot" --rosz "$bin/rosz" \
    --directory "$out/walk" --profile body_state_odometry --record motion
start=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["motion"]["walking_start_ns"])' "$out/walk/results.jsonl")
uv run --no-project --with mcap python "$tests/audit_recording.py" \
    "$out/walk" --walking-start-ns "$start"
```

The optional three-second walking window compares truth and estimated
odometry at matching source times. It requires over 5 cm movement, position
error below 15 cm and yaw error below 0.05 rad. For a retained walking
benchmark use its `start_ns`. When attached, the controller process reads only
the backend index. Run the MCAP audit locally on each worker machine.

## Replacing the laptop player

To reproduce a distinct build locally, the fixture copies the behavior node
into an isolated workspace. It scales that worker's path-following speed by
0.75 and publishes its assembled motion command on an additional topic.
The reference checkout stays unchanged. Use matching build modes for the
reference and fixture, omitting `--release` for debug.

```sh
python3 "$tests/build_candidate.py" --release
python3 "$tests/acceptance.py" --server "$bin/simulator-server" \
    --robot "$bin/simulator-robot" --rosz "$bin/rosz" \
    --candidate "$bin/candidate-robot" --diagnostic behavior/workspace_command \
    --directory "$out/candidate" --hulks 5 --opponents 5 --profile localization \
    --record replacement penalty_swap
```

The negative cases include a candidate with a private 1 ms motion-command
age limit, shorter than one physics tick. The production motion node signals
an emergency stop. The test checks that the server reports the warm-up
failure, refuses commit and lets the old player continue after cancellation.
This temporary parameter tree lives in the test output directory.

Run a 5v5 match with `hulks/3` reserved as the workspace slot. Change only
that worker's behavior and add a diagnostic topic. Rebuild while the old
process remains alive. Pause the match, release the operator lease, select H3
in Twix, then run the helper from a machine that can reach the private router.

```sh
python3 "$tests/replacement.py" sim.lan:7600 --slot hulks/3 --host laptop \
    --rosz "$bin/rosz" --diagnostic debug/candidate
```

Run the printed single-use command with the candidate executable on the
target host. The helper waits for private startup, verifies the frozen world,
commits and leaves the match paused. Check the build and new topic in Twix,
inspect the other players and resume explicitly. Pause and run the helper
again with `--host compute_a` and without `--diagnostic`, using the reference
executable this time. Keep both JSON results and the final server index.
Check the machine identities as well as the declared host labels. Verify that
the previously selected Twix panels cleared old data, and that switching
between both teams reconnects logs, parameters, plots and truth subscriptions.
Use a real laptop and lab host for this workflow before signing off a release.

## Measurements

Start with the existing [local baseline](../performance.py). For a local
regression check compare the old and new in-process binaries using its
`--require-speedup before after 0.95`. Keep the same recording and motion
options, initial poses, source and model digests, machine load, duration,
field, settings and seed where applicable. The distributed runner uses
`hsl_middle`, the Large competition and an external referee kept in Initial,
matching the baseline. Its standard workload is a 16× ceiling, five simulated
seconds of warm-up and thirty uninterrupted seconds of measurement.

```sh
python3 "$tests/benchmark.py" loopback --server "$bin/simulator-server" \
    --robot "$bin/simulator-robot" --rosz "$bin/rosz" \
    --players 1 3 5 --profiles motion_behavior filtering body_state_odometry localization \
    --output "$out/screen.jsonl"
python3 "$tests/benchmark.py" loopback --server "$bin/simulator-server" \
    --robot "$bin/simulator-robot" --rosz "$bin/rosz" \
    --players 5 --profiles localization --motion standing walking \
    --recording off on --repeats 3 --output "$out/final.jsonl"
python3 "$tests/benchmark.py" manifests "$out/matrix" --players 5 \
    --profiles localization --motion standing walking --recording off on --repeats 3
```

For one isolated walking robot add `--players 1 --opponents 0 --motion walking`
to a loopback command. Loopback discards temporary run directories after
validation and keeps stderr logs on failure. Add `--artifacts NEW_DIRECTORY`
to retain all output. MCAP can require substantial space.

On a Linux desktop, add `--twix "$bin/twix" --viewer panels` to a loopback
run to launch a native observer with the viewport, behavior parameters and
logs visible. Use `idle` for the viewport alone or `heavy` for four live
truth and motor topics alongside the viewport. The fixture uses temporary
Twix settings, checks the selected instance before warm-up and records the
viewer process CPU usage and RSS separately. Its sampling interval includes
warm-up. Omit both flags for the control. Alternate the order for at least
three fresh repeats of each workload.

For a routing check of the placement matrix on one Linux host, install
util-linux and iproute2 and enable unprivileged user and network namespaces.
The following command creates a private bridge, tests each placement,
then tests a different H3 executable in the laptop namespace. It uses
the candidate built above. Omit `--candidate` for reference builds only.

```sh
python3 "$tests/../hsl/virtual_matrix.py" --directory "$out/virtual" \
    --server "$bin/simulator-server" --robot "$bin/simulator-robot" \
    --candidate "$bin/candidate-robot"
```

The virtual hosts share one kernel, CPU and physical memory. Each network
namespace has separate interface counters. The JSON Lines rows retain the
assignment and identify their source as `virtual`. Ranking excludes them.

For a sensitivity test, add a fixed one-way delay and rate limit to both
ends of each virtual Ethernet link. This needs `tc` and Linux `netem`. The
limits apply per link and direction. The backend and compute A still use
the same loopback. A 100 µs delay adds at least 200 µs per remote round trip.
Kernel scheduling, actual packet sizes and queuing also affect the result.
Neither switch changes any interface outside the private test namespaces.
The optional `--barrier-echo` runs the ten-peer example on compute B's link
first and writes its separate timing distribution to `echo.json`.

```sh
cargo build --locked --release -p simulator-protocol --example barrier_echo
python3 "$tests/../hsl/virtual_matrix.py" --directory "$out/delayed" \
    --server "$bin/simulator-server" --robot "$bin/simulator-robot" \
    --candidate "$bin/candidate-robot" --rosz "$bin/rosz" \
    --barrier-echo "$bin/examples/barrier_echo" \
    --delay-us 100 --rate-mbit 1000 --motion walking --record \
    --layouts colocated one_remote all_remote teams mixed developer
```

Omit `--layouts` to run the full list. Omit `--record` to keep just logs and
parameter snapshots. The fixture retains all worker files for auditing. Use
a new directory for each run. Keep the requested link settings with your
results and repeat the physical LAN tests before choosing a placement.

To test the complete developer workflow on those virtual networks, run the
following from a Linux desktop, or prefix the first command with
`xvfb-run -a -s '-screen 0 1450x940x24'` on a headless host with Vulkan.
The [network fixture](../hsl/README.md#native-twix-and-a-workspace-player)
checks which process subscribes to the new topic.

```sh
python3 "$tests/../hsl/virtual_matrix.py" --handover --directory "$out/handover" \
    --server "$bin/simulator-server" --robot "$bin/simulator-robot" \
    --candidate "$bin/candidate-robot" --twix "$bin/twix" --rosz "$bin/rosz" \
    --diagnostic behavior/workspace_command
uv run --no-project --with mcap python "$tests/audit_recording.py" "$out/handover"
```

To time a rebuild during playback, use a fresh directory and replace
`--candidate` and `--diagnostic` with `--rebuild-candidate release`. The
fixture builds the edited node in the developer network namespace using
the offline Cargo cache. Keep the worker's build environment set, including
`CARGO_TARGET_DIR` if it differs from `target`. This writes the generated
candidate workspace and Cargo output while preserving reference sources.
Use `debug` for a debug match.

```sh
python3 "$tests/../hsl/virtual_matrix.py" --handover --directory "$out/rebuild" \
    --server "$bin/simulator-server" --robot "$bin/simulator-robot" \
    --twix "$bin/twix" --rosz "$bin/rosz" --rebuild-candidate release
```

In `handover.json`, `rebuild.build_s` includes the fixture setup and Cargo
build while the match advances. `rebuild.build_to_inspection_s` runs from
starting that build through verifying that Twix has subscribed to the new
topic. The first entry in `swaps` reports the paused handover separately.
Inspect `handover/rebuild.log` to distinguish a cache hit from compilation.
The test rejects a stopped clock or changed player process during the build.

The manifest command writes the ordered trials to `matrix.json`. It alternates
placement order and includes all on compute A, one remote, all remote,
a team split, mixed teams and 4+5+1 with H3 on the laptop, first with a
reference executable and then with a workspace build. Start one new match
per entry. Put the server on compute A, and run `simulator-robot --host NAME`
on each host listed in that manifest. Follow the [distributed deployment
guide](../../README.md) for addresses and LAN flags. Run the benchmark from the
server host with the same output root as `simulator-server --output`.

```sh
python3 "$tests/benchmark.py" attach sim.lan:7600 --motion walking \
    --rosz "$bin/rosz" --stop-index-root /path/to/server-output \
    --viewer none --output "$out/lan-001.jsonl"
python3 "$tests/benchmark.py" rank "$out"/*.jsonl > "$out/comparison.json"
```

Without `--stop-index-root` the runner leaves the session paused and the
trial remains provisional. Repeat each finalist with no additional viewer,
an idle Twix, ordinary panels and heavy inspection. Use `--viewer` to label
the Twix load actually applied. The harness itself polls the match viewer in
every case. Walking uses the behavior node's live motion override with a
revision check. Existing nonempty overrides are rejected, and the previous
layer is restored on completion.

Each JSON Lines result includes the settings, builds, initial scene,
per-player timing distributions and command age, backend startup time,
achieved speed, quality samples and recorder outcomes. CPU usage is average
cores per process over its own monotonic interval. RSS is an endpoint sample.
Network counts include loopback and other traffic on the host. One process per
host supplies the network delta. The host identity combines hostname with a
Linux boot identifier. Save machine specifications, link details and relevant
background load alongside the results. On Linux, `runner_stall_fraction`
uses pressure stall information for CPU, memory and I/O on the machine running
the benchmark. These samples cover the entire trial including launch and
cleanup, even on failure. They are separate from the timed worker counters.

Ranking excludes failed and provisional trials from speed medians and rejects
duplicate successful sessions. A failed or provisional trial with a known
configuration disqualifies that variant from speed recommendations. A null
`sustained` result means at least one such failure or fewer than three clean
repeats. Check the excluded list for failures before the first snapshot too.
The comparison keeps differing builds, fields, scenes, durations, motions and
recording policies separate. Each result lists the successful session IDs
in the same order as the speeds, as well as any failed sessions.
The `measurements` object shows median startup time, host CPU and RSS, RX and
TX in bits per second, the overall barrier and each player's round trip.
Latency percentiles are medians of the trial percentiles. Maxima retain the
worst individual measurement. Limiting ticks, samples, camera frames and
drops are totals across successful runs. Localization errors are null when
that estimator is disabled.

Quality gates include exact sensor counts, fresh Custom commands,
upright posture and zero sample or log loss. Where localization is enabled,
the sampled age must stay at most 250 ms, the position error below 15 cm and
the yaw error below 0.1 rad. The benchmark always preserves its fixed warm-up.
It counts samples without recent field marks separately and applies the same
pose gates to predictions. Results show individual speeds, median and whether
every repeat reaches 1×, 2× and 4×. Compare ordinary viewer overhead against
5%. A split earns a speed recommendation only when all its trials beat every
comparable co-located trial and each has at least three repeats. Keep workspace
placement available even if it is slower.

## Loopback verification on 2026-12-15

These are functional measurements on one shared Linux machine during
development. Debug executables were built from the modified checkout at
`34a15daf1`. The SHA-256 prefixes were `6f97118a8379` for the server,
`2e8992bf0f53` for the reference worker and `af4b4f06f52d` for the fixture.

- All eight estimator combinations passed the H1 standing and walking checks
  at a 4× ceiling. Each used the initial five seconds of warm-up with no
  extension. The 16 three-second measurement windows contained 24,000 body
  samples, 24,000 motor sequence advances, 1,408 camera frames and no skipped
  frames. Walking displacement ranged from 0.267 to 0.269 m. Across localized
  profiles, sampled maxima were 80 ms, 0.022 m and 0.0108 rad. Of 436 viewer
  samples, 17 lacked recent field marks while still meeting the pose gates.
- In the BodyStateOdometry motion case at 1×, H1 walked 0.258 m, turned
  0.579 rad, kicked the ball 0.909 m, detected a fall and returned to
  upright Custom control through Prepare. The recording contained 322,618
  sample and receipt pairs. Its 1,501 paired walking odometry samples had a
  maximum displacement error of 0.1161 m and yaw error below 0.000001 rad.
- In the 5v5 MCAP fixture, H3 changed to the candidate at tick 51 in 1.53 s
  and back at tick 151 in 1.56 s. All nine other instances, processes and
  poses stayed unchanged at each handover. The ROS-Z graph showed the new
  diagnostic only while the candidate was active. All 12 committed recordings
  passed deep inspection, with 656,513 sample and receipt pairs, 48,541,608
  MCAP bytes and no reported drops.
- The controls, jitter, stalled worker, stop while blocked, file-limit error
  and lost-worker recovery cases passed. A separate 1v1 attach check ran
  walking with MCAP, one simulated second of warm-up and three measured at
  a requested 4×. It achieved 3.53× and both worker recordings passed the
  source-time odometry audit.

An earlier trial exceeded the startup timeout under host load, and a
localization probe needed about seven simulated seconds to acquire a field
pose. Preserve failed trials when repeating this work. The separate
[Twix desktop run](../../../twix/REMOTE_SIMULATOR.md) covers native controls,
replacement and inspection on loopback. A physical laptop handover and
multi-machine LAN measurements still require separate machines.
