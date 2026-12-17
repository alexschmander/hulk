# Run one match on a trusted LAN

Start with the server and all players on the same Linux compute host. Attach
Twix from the laptop. Move players to other hosts when measurements for your
match justify it, or move one player to a development checkout to test a change.
The laptop can close Twix without stopping the server.

**Use an isolated, trusted network.** Participants can issue commands, inspect
the match and write parameters. The protocol provides no user authentication or
encryption. The operator lease controls simulator commands only. Keep the match
and its private ROS-Z router off public networks and live robot networks.

## Manage a match from a checkout

Run `./twix --manage-simulator` to open [Match setup](../../twix/REMOTE_SIMULATOR.md#start-or-restart-a-match).
Twix and the Rust CLI share the [simulator manager](../../simulator/src/lib.rs).
Twix calls it directly on a background thread. The `./simulator` launcher
forwards arguments to the [Rust CLI](../../simulator/src/main.rs) via Cargo.
The default preset
is a 5v5 match with the localization profile, automatic referee, middle field
and a 16× speed limit. Physics and all ten robot stacks run on the server.

**Use a dedicated directory for each workspace.** Start, restart and deploy use
[`scripts/remote_workspace`](../../../scripts/remote_workspace) to mirror
the current checkout, including local source edits. Its `rsync --delete`
removes remote-only source files. Never point it at a home directory or a
checkout containing work you want to keep. The script excludes the root
`target/` directory, which holds managed sessions and recordings.

Install Rust with Cargo, rsync and tar. Configure noninteractive SSH
access from the laptop. The Linux server needs the [build environment below](#build-each-role)
in its noninteractive shell, including Cargo, Python 3.11 or newer for role
packaging, and the MuJoCo and ONNX Runtime
dependencies. Fetch Git LFS assets in the laptop checkout before deployment.
The CLI uses `--remote`, then `REMOTE_WORKSPACE`, then the repository's
`.REMOTE_WORKSPACE` file. Use a path relative to the SSH home or an absolute path.

```sh
export REMOTE_WORKSPACE=operator@sim-a:hulk-simulation
./twix --manage-simulator
```

For example, a `.REMOTE_WORKSPACE` containing `remote-compiler:hulk-simulator`
uses `~/hulk-simulator` in the SSH account on `remote-compiler`. Paths are
literal, independent of zoxide and shell aliases. Run `./simulator start`
first to sync the checkout, create the workspace and start the match.
`./simulator deploy` replaces robots in a running match. It checks the
managed session before syncing code. If the directory is missing, verify
the SSH account and path before starting a new match.

For the same workflow at the terminal, create a local file, deploy it, and
use the address printed by the CLI to attach. The example uses two players
per side. `plan` is local and `--save` only creates a new file.

```sh
./simulator plan --hulks 2 --opponents 2 --profile localization \
    --location hsl_middle --competition middle --referee automatic \
    --ball-at=1,0 --pose hulks/1=-2,0,45 --save formation.toml
./simulator start --scenario formation.toml
./simulator status
# Use the actual host and port printed by start.
./twix --connect-simulator sim-a:7600
```

The CLI builds separate release binaries in the server workspace and stages
their runtime files. To use an existing [role package](#install-on-other-linux-hosts),
give `--package target/roles` on each start or restart. This path is on the
server and must contain both `server/` and `robot/`. The checkout still syncs.
To avoid compiling the management helper on the server, include
`simulator-host` at the package root. Build it for the server with
`cargo build --locked --release -p simulator-manager --bin simulator-host`
before running the packager, which includes it from the same binary directory.
Additional robot hosts receive the helper with the robot package.
The server binds the SSH server's IPv4 address on port 7600 by default.
Choose `--listen auto:0` for a free port, or give a reachable IPv4 address and
port on a multihomed server. The private router and relay select free ports.
Use `--router-port` and `--relay-port` to specify them.

### Save and place players

Load a local TOML file or a bundled preset with `--scenario`. The presets
`colocated`, `match`, `developer` and `local` describe groups and players.
Even the small `local` preset runs on the specified remote workspace.
Use `./simulator plan --help` for available overrides. All players use the
same profile. Choose a preset with `--profile` or supply a custom combination
such as `--estimators filtering,body_state`. `--workspace-player hulks/3`
permits a different build for that slot during [replacement](../../twix/REMOTE_SIMULATOR.md#replace-one-player).
The managed launch starts that player on the reference build too.

The existing manifest sections accept two optional additions in a saved
scenario. The CLI keeps these sections out of the server manifest. Positions
are field coordinates in metres, with headings in degrees about the vertical
axis. Unspecified players retain their touchline starts. The CLI places the
ball and players at tick zero through the server's edit commands, waits for
the paused clocks to agree and releases control before Twix attaches.

```toml
[server]
listen = "auto:7600"
threads = 1
router_port = 0
relay_port = 0

[scene]
ball = [1.0, 0.0]

[scene.robots]
"hulks/1" = [-2.0, 0.0, 45.0]
```

For a split match, map each additional placement group to a separate
workspace. The unassigned group runs with physics. This example puts the
opponents on a second machine.

```sh
./simulator start --scenario match --record \
    --worker compute_b=operator@sim-b:hulk-simulation
```

The CLI transfers the server's robot package through the workspace script
and starts the same build on each worker. The laptop briefly stages the
archive. Each worker writes its own recordings. Hosts must be able to run
the same binaries and reach the advertised endpoints. Workspace addresses
and package paths stay outside the preset. Repeat them when restarting.

### Manage the session

Each server workspace tracks one managed session under
`target/managed-simulator/`. A run directory contains the resolved
`scenario.toml`, server manifest, logs and role outputs. Keep previous
directories for post-match analysis or remove them after those sessions end.
Check status after the first deployment. Status and stop use the script's
`--no-sync` mode. They leave manually launched matches alone.

```sh
./simulator status --json
./simulator restart --session SESSION_ID --profile filtering
./simulator stop --session NEW_SESSION_ID
```

Restart uses the previous starting scenario unless supplied another one.
It checks the requested session and prepares the build before ending the
old match. A restart always starts a fresh match. If startup fails after
the old server exits, inspect the logs and start again. The session guard
prevents a stale command from ending someone else's newer match.

Twix uses the existing live connection for play, pause, referee calls,
scene edits, robot inspection, replacement and **Stop match**. These controls
do not sync files. The CLI's status and stop commands work independently of Twix.
All subcommands support `--json` on stdout and send progress to stderr.
For automation, `--scenario -` reads a scenario as JSON from stdin.

### Deploy code to a live match

Use **Settings → Deploy robot code…** in Twix or release control in **Workers**
before using the terminal. By default, `deploy` builds the current checkout
on the server and replaces **every unpinned robot on its current host**.
The server process, field, roster, profile and referee stay in place.
Use `restart` to change the starting scenario or the server executable.

```sh
./simulator deploy
./simulator deploy --team hulks
./simulator deploy --player hulks/1 --player opponents/2
./simulator status
```

Keep the opponents on a particular build for the current match by deploying
that build and pinning it. Pinning requires a common binary and model digest
on that team. The server rejects explicit changes to pinned teams, including
manual replacements. Pins end when the match ends.

```sh
./simulator deploy --team opponents --package target/baseline-roles
./simulator pin opponents
./simulator deploy
./simulator unpin opponents
```

Repeat the `--worker` mappings for additional groups when deploying to a
split match. Each group needs its own dedicated workspace. The one unmapped
group runs on the server. Choose `--host` to change placement. Use `--local`
to build in this checkout and run the selected whole stacks here. This needs
the Linux worker build environment and access to the match, router and relay.
The host label `laptop` identifies this placement. A later deployment to
current hosts checks this checkout for the local instance before using it.

```sh
./simulator deploy --worker compute_b=operator@sim-b:hulk-simulation
./simulator deploy --player hulks/3 --local
./simulator deploy --player hulks/3 --host compute_a \
    --worker compute_b=operator@sim-b:hulk-simulation
```

The CLI uses `scripts/remote_workspace` for remote sync, packaging, transfers
and process launch. It builds once and distributes the same robot package,
including to any existing laptop players in a mixed deployment. To skip the
build, give `--package` a directory containing `robot/` on the build host.
Use `--server ADDRESS` to target a live server directly and `--session ID` to
guard against attaching to a different match. A remote build still needs a
workspace. The managed CLI uses the live viewer protocol for the handover.
Twix passes its existing connection and lease to the same deployment function.

The match can keep playing while the package is built and distributed. The
server then pauses at a completed tick. Each candidate runs the normal
`Damping → Prepare → Initial` startup privately. The server checks its
primary state, clock, fresh motor command, binary, models and compatibility.
It checks all new poses together before switching any robot. Each selected
robot stands upright at its current field position and heading, with fresh
joints, zero velocity and fresh internal state. The first observation can
immediately move it from `Initial` to the live referee state. Ball motion,
score, penalties, match time and unselected stacks carry over. Each new
worker starts its own recording when recording is enabled.

If standing upright causes a collision, move the obstruction and retry.
If a candidate fails, the operator disconnects or the 90-second group
deadline expires before the switch, the old roster remains paused. A
successful deployment restores the previous playback mode, including any
remaining steps of a bounded advance. Inspect the live assignments, builds
and previous deployment with `./simulator status --json`. A deployment has
its own directory under `target/managed-simulator/` on each participating
host, named for the token in the deployment report.

## Build each role

Use the repository Rust toolchain, locked dependencies and the normal Linux
build prerequisites. Run commands from the repository root. Build each role
separately so Cargo selects only its dependencies. Use the same build of the
worker on all reference hosts. The following commands assume the standard
Cargo output directory.

| Host | Needed at runtime | Build command |
| --- | --- | --- |
| Simulation server | MuJoCo 3.17.0, K1 collision model, parameters | `cargo build --release --locked -p simulate --no-default-features --features physics,distributed --bin simulator-server` |
| Compute host or one development player | CPU ONNX Runtime, K1 motion ONNX models, parameters | `cargo build --release --locked -p simulate --no-default-features --features robot,distributed --bin simulator-robot` |
| Laptop viewer | Desktop and a WGPU graphics adapter | `cargo build --release --locked -p twix --features remote-simulator --bin twix` |

For the server set `MUJOCO_DOWNLOAD_DIR` to the MuJoCo cache when building.
Include `$MUJOCO_DOWNLOAD_DIR/mujoco-3.17.0/lib` in `LD_LIBRARY_PATH` when
running the unbundled server. Automatic referee dependencies need libclang at
build time. On supported hosts the first worker build downloads and caches
ONNX Runtime automatically. To use a local shared library, set `ORT_LIB_PATH` to its
library directory and `ORT_PREFER_DYNAMIC_LINK=1` when building the worker.
Include that library directory in `LD_LIBRARY_PATH` at runtime. Use Git LFS
to fetch the actual model and mesh files. The [local simulator guide](../README.md)
covers the repository development environment.

Unset `ROS_Z_NAMESPACE`, `ROS_Z_ROUTER`, `ZENOH_CONFIG`,
`ZENOH_CONFIG_OVERRIDE`, `ZENOH_ROUTER` and `ZENOH_LISTEN` in every role.
The match configures its own router, endpoints and scopes.

To tune [MuJoCo threads](../README.md#mujoco-threads), set
`HULK_SIMULATOR_MUJOCO_THREADS` on the server. It defaults to one. The remote
viewer and robot workers do not run MuJoCo.

Linux robot workers [group automatically by L3 cache](#optional-cpu-placement-on-one-host)
on suitable hosts. Pass `--no-cpu-grouping` to `simulator-robot` to disable grouping.

Rebuild the server and workers together when upgrading to the smaller sensor
packets (K1 step contract 3). The server rejects incompatible workers during
registration, including paused replacements. Regenerate any pinned worker
fingerprints. The manifest format and Twix viewer protocol are unchanged.

## Try it on one host

Run the following commands in separate terminals. The [small manifest](local.toml)
starts H1, H3 and one opponent with the automatic referee. The server prints
one JSON line with the address, session, router and relay. Use the `server`
address for both the worker and viewer.

```sh
target/release/simulator-server --manifest tools/simulate/distributed/local.toml
target/release/simulator-robot --server 127.0.0.1:7600 --host local
target/release/twix --connect-simulator 127.0.0.1:7600 /hulks/3
```

The host launcher starts a separate child per assigned player. Each uses its
own recording directory, writable parameter layer and 20 seconds of private
logical warm-up. Warm-up runs concurrently. During catch-up a fresh low-level
command can still reflect an old behavior decision. If the behavior stamp
falls more than 60 ms behind, the private clock waits for that producer.
An emergency stop disqualifies a warming worker, including a replacement.
After every player joins, the match starts paused at tick zero. Check
**Workers** in Twix. Warm-up confirms an initial standing command. Live
estimator readiness and field-pose acquisition can require playback.

## Install on other Linux hosts

With the three executables built, stage relocatable directories on the build
machine. The script uses Python 3.11+, `ldd` and `patchelf` and expects a new
output directory. Package just one role with `--role server`, `--role robot`
or `--role viewer`. Use `--system-libraries` to rely on separately installed
matching runtimes. Native libraries must be visible to `ldd` when packaging.

```sh
tools/simulate/tests/distributed/dependencies.sh
python3 tools/simulate/distributed/package.py --bin-dir target/release --output target/lan
# Optional isolation test on Linux with bubblewrap and user namespaces
tools/simulate/tests/distributed/packaged.sh target/lan
# Optional native viewer isolation test with Xvfb and software Vulkan
tools/simulate/tests/distributed/packaged_viewer.sh target/lan
```

The dependency check runs Cargo once per role. The packager also checks
runtime libraries and the role's command-line options. Build a remote-only
Twix for the viewer package. A plain Twix build lacks the attach option.

Copy each host's directory, including its `bin`, `libexec`, `lib` and data
subdirectories. Check `sha256sum --check SHA256SUMS` inside it. Add that
directory's `bin` to `PATH`. Use the wrappers so the files can live anywhere.
The server and worker need no checkout or network filesystem. Each host
needs a compatible Linux architecture, glibc and libgcc. The viewer still
uses the system graphics stack. The isolation test uses the host kernel and
userland, hides the checkout and development libraries, checks the viewer CLI
and runs a two-worker match.

For example, to transfer just the viewer from an x86-64 build, create an
archive on the build host. Extract it into an empty directory on the laptop.

```sh
# Build host
tar -C target/lan -czf simulator-viewer-linux-x86_64.tar.gz viewer
# Laptop
tar -xzf simulator-viewer-linux-x86_64.tar.gz
(cd viewer && sha256sum --check SHA256SUMS)
viewer/bin/twix --connect-simulator sim.lan:7600 /hulks/3
```

Use the same procedure with the `server` and `robot` directories on compute
hosts. A developer running a workspace robot needs that checkout and the
worker dependencies on the laptop as well.

The second test starts the installed services, advances to tick 50, mounts
only the viewer package in a separate filesystem namespace, connects its
H1 panels and advances another 500 ticks. It closes the viewer and advances
again to verify the server stayed alive. Install Xvfb, xauth, libxkbcommon-x11,
fontconfig and Mesa lavapipe. When the X11 keyboard libraries live outside
`/usr`, point `XKB_LIBRARY_DIR` at their library directory.

For manual asset deployment, `HULK_SIMULATOR_ROOT` contains `parameters/` and
the server's `assets/`. `HULK_DATA_ROOT` contains `parameters/{base,location}/`
and the worker's `neural_networks/`. Use `--parameter-root` to select an alternate
parameter tree on either role, and `--model-directory` to select worker weights.
The bundled model set covers the stock K1 policies. Install any additional
workspace models on the development host.

## Start a 5v5 match

Choose a manifest and adapt the placement labels. The labels identify worker
assignments. They do not resolve host addresses or launch remote commands.

- Start with [colocated.toml](colocated.toml) for a single compute host. Run
  the server and the `compute_a` group there. The laptop runs only Twix.
- [match.toml](match.toml) puts five HULKs on compute A and five opponents
  on compute B. The laptop still runs only Twix.
- [developer.toml](developer.toml) reserves H3 for the laptop, leaving four
  players on A and five on B. To develop another slot, move that name in
  `placement` and change the single `workspace` entry in `build`.

Each match requires one to five HULKs and zero to five opponents. Use player
numbers 1–5, including sparse selections. The names in TOML have no leading
slash. Each match uses one common preset, `motion_behavior`, `filtering`,
`body_state_odometry` or `localization`. A custom choice can turn any of the
three estimator groups on or off.

```toml
profile = { custom = { filtering = true, body_state = false, localization = true } }
```

Use a field location installed on all hosts. Ball choices are `location`,
`mini`, `size3`, `size4`, `size5`. Competition choices are `small`, `middle`,
`large` and the three corresponding `_foundation` names. Choose `automatic`
or `external` for the referee. `record_mcap` defaults to false. Both structured
logs and parameter snapshots are retained in either case.

For a repeatable reference, generate pins using the deployed worker and the
chosen unpinned manifest, then put the resulting manifest on the server.

```sh
manifest=colocated.toml
cp "$manifest" pinned.toml
simulator-robot --fingerprint "$manifest" >> pinned.toml
```

Without a `[reference]` table the first reference registration sets the binary
and model digests for the rest of that session. A reserved workspace player
may have different code, weights and private settings. Every player must
agree on the match contract, joint order, units, timestep, shared field and
required ROS-Z schemas. Optional topics are discovered on the selected
instance. The server records each attempt's commit, dirty flag, binary,
per-model hashes and parameter fingerprint.

In this example `sim.lan` resolves to the server's LAN address
`192.168.10.10`. Use a reachable IPv4 address. Run each line on the host
named above it.

```sh
# Simulation host
simulator-server --manifest pinned.toml --lan \
    --listen 192.168.10.10:7600 --advertise sim.lan:7600 \
    --router-port 7601 --relay-port 7602 --output /data/matches

# Compute A
simulator-robot --server sim.lan:7600 --lan --host compute_a --output /data/players
# Compute B, only for match.toml and developer.toml
simulator-robot --server sim.lan:7600 --lan --host compute_b --output /data/players

# Laptop, when using developer.toml, from its own compatible checkout
target/release/simulator-robot --server sim.lan:7600 --lan --robot /hulks/3
# Laptop, for all manifests
twix --connect-simulator sim.lan:7600 /hulks/3
```

The default service listener is loopback. Non-loopback service roles require
`--lan` and the LAN server requires `--advertise`. Permit the TCP match
service, private TCP router and UDP relay between participants. Only the
server needs a fixed listener on each port. Omitting the last two ports
selects free ones. For independent local matches use `--listen 127.0.0.1:0`.
Use the emitted endpoints. Discovery and gossip are disabled.

On Linux the server reserves a physical core for physics when its allowed
CPU set contains at least eight physical cores and a whole core is available.
Workers on the same kernel leave that core and its SMT siblings free when
their inherited CPU set permits it. Other hosts retain their full allocation.
An explicit CPU restriction is never widened.

The backend alone receives external GameController state on UDP 3838, returns
to 3939 and accounts once per original team message on 10024 and 10005. Run
one external match per isolated network. Automatic mode has private ports.
The external controller's wall clock continues during pauses. Worker-local
adapters carry the real production datagrams and keep the opposing team out
of each teammate channel.

## Inspect, replace and stop

Follow the [Twix controls and inspection guide](../../twix/REMOTE_SIMULATOR.md).
Use **Run** and **Pause**, exact steps or a bounded advance, and the speed
selector from ¼× through 16×. The backend always integrates at 2 ms.
When editing the ball from the selected robot's simulator parameters, the
server applies the change to the shared physics model and mirrors it to the
other workers. Observation settings remain local to the selected player.

For ordinary code updates, [deploy to a live match](#deploy-code-to-a-live-match).
The following manual workflow gives you a placement preview and explicit
commit for one player.

1. Build the new worker in the development checkout while the old one runs.
   In Twix select the player and choose **Replace…**. The server pauses at a
   completed tick, releases held inputs and previews an upright placement.
2. Use **Copy command** on the new host with the just-built worker, the
   selected namespace and the single-use `--replace` ID. For a move between
   hosts pass `--host` with its new label. The old process stays bound while
   the candidate warms up privately.
3. Review both builds and the proposed pose. If blocked, explicitly choose a
   vacant location or cancel. Cancel a failed attempt and start a fresh one.
4. Commit after the candidate is ready. This replaces its command stream,
   relay and inspection scope together, and finalizes the previous recording.
   The player retains its team, number, field identity and penalties. Its
   estimators, controller and writable layer start fresh. The match stays
   paused until explicitly resumed. Repeat with the reference executable to
   move the player back.

Only one viewer holds simulator controls. Closing it releases the lease and
held buttons and cancels any in-progress drag or replacement. The server
continues to own the match. A lost player at a confirmed pause leaves a
vacant slot. Replace it before resuming.

### Recovering from a slow frame

During playback the server waits up to **two seconds of wall time** for all
players together. It keeps the original tick open. A delayed worker can
return its fresh command and play continues automatically. No grant is
resent, no step is skipped and the simulation still advances by 2 ms.
The server logs `Recovered slow tick` with the last player to reply and
the delay when a step recovers after 100 ms. Check that player's round-trip
and actuator wait times in **Workers** if this happens often.

Update the server and every worker together, including any laptop worker.
Older workers can still time out locally after 100 ms. The distributed
worker gives motion inference the same wall-time allowance as the actuator
wait. The configured inference deadline still applies in simulation time
(40 ms by default). Local simulation and physical robots keep their existing
timeouts. Twix uses the same protocol as before.

An invalid reply, a disconnect during a step or a missing reply at the
two-second deadline fails the session at the last complete tick. Start a
fresh match after such a failure. **Stop** interrupts the wait. Leave spare
CPU capacity on every participant and pause before suspending a laptop that
owns a player. If the motion panel reports an emergency stop, inspect that
instance's structured logs and the slowest player's timing.

For a failure at tick zero, inspect the failed instance's `logs.jsonl`
on the worker. A cancelled sibling can have a different error. Look for
the first motion error before the transition to Damping. For example, from
the instance directory on Linux run

```sh
grep -Ei 'timed out|command is too old|emergency stop' logs.jsonl | head
head -n 1 /proc/pressure/cpu /proc/pressure/memory /proc/pressure/io
```

The pressure counters cover the whole host. A high `some avg10` means
tasks stalled during the last ten seconds. Compare the same roster on an
idle host, keeping the timestep, production timers and motor checks fixed.

Use **Stop** in Twix, SIGINT or SIGTERM on the server for orderly shutdown.
Wait for recording finalization before shutting down worker hosts. Each
server session has `manifest.json`, `endpoints.json` and an atomically
updated `index.json`. Every worker writes under
`OUTPUT/SESSION/TEAM/NUMBER/INSTANCE/`. Consult `build.json`, `assignment.json`,
`robot.json`, `logs.jsonl`, `parameters/`, `finished.json` and `segment.json`.
With MCAP enabled, `warmup.json` identifies private pre-join segments. Use
instance IDs and the join and retirement ticks in the index when reading
overlapping recordings. Worker paths refer to their own machines. Missing
acknowledgements, drops and file errors mean the recording is incomplete.
The authoritative end of the session is `origin_ns + last_acknowledged_tick
* 2_000_000` in the server index. A stop or fault can leave one later
granted tick in a worker file. Exclude this tail from match playback.
An instance failure and a recording error are independent. A failed worker
can still report a complete recording. A missing terminal acknowledgement
leaves the server entry incomplete even when a local segment survives.

## Test and choose a placement

See the [measured results](../../../docs/tooling/distributed_simulator_results.md),
[qualification and benchmarks](../tests/distributed/README.md) and
[GameController tests](../tests/hsl/README.md). Check a known-good reference
on the intended hardware before changing placement. Measure one field and
record both end-to-end playback and accuracy. Check the slowest player and
barrier tails. More compute hosts add one network round trip to every step.

```sh
# Synthetic lower bound with ten independent loopback responders
cargo run --locked --release -p simulator-protocol --example barrier_echo
# For a two-host test start a listener, then ten responders on the other host
barrier_echo --lan --listen 192.168.10.10:7610 --peers 10
barrier_echo --lan --connect 192.168.10.10:7610 --peers 10
```

For opt-in local MCP and embedded Twix timing, set `SIMULATOR_STEP_TIMINGS`
to a directory. Stopping the match writes one histogram file with local
monotonic durations, including work before pacing and total paced step time.
The distributed server publishes per-player timing, camera, physics, barrier
and paced step statistics. Integration overlaps the barrier. The socket
interval includes remote computation. Subtracting clocks from different
machines would give misleading estimates.

A small, fast match can run ahead of the asynchronous localization solver.
Every four advancing ticks the worker checks the time of its latest acquired
field pose. At 180 ms of lag it allows up to 2 ms of wall time to catch up.
At 216 ms it allows 8 ms, since the next camera frame could put the pose
past the accuracy limit. At 500 ms it stops waiting. The wait ends early
when the solver catches up. It never advances the logical clock and uses no
position truth. It is measured separately as `estimate_wait`. An unacquired
or lost estimator cannot hold the barrier indefinitely. Qualification still
rejects any sampled field pose older than 250 ms.

### Optional CPU placement on one host

The Linux server reserves a physical core when possible. Workers on the same
kernel exclude that core and its SMT siblings. Workers on another host use
their own CPU topology.

By default, each distributed worker uses its position in the manifest's host
list to share whole physical cores with one or two nearby players in the
same L3 cache. Use one placement label per physical worker host for automatic
grouping. This applies to both `--host` and direct `--robot` launches.

Grouping requires at least four assigned players, at least eight available
physical cores after the reservation, and at least three cores per two players
on average. Each L3 must have at least two players. The groups require
uniform SMT widths and L3 domains that differ by at most one available core.
Deployments that retain the original host label keep this grouping. Missing
topology, restricted CPU masks, reduced available parallelism, moves and
manual replacements without an explicit host use normal worker scheduling.

Grouping can improve throughput but can increase the wait for the slowest
robot under uneven load. To let all workers share the available CPUs, pass
`--no-cpu-grouping` to the host launcher or individual worker. This retains
the physics reservation. Local `./twix --simulator` uses its existing scheduler.

```sh
simulator-robot --server sim.lan:7600 --lan --host compute_a --no-cpu-grouping
```

For manual placement, inspect `lscpu -e=CPU,CORE,CACHE` and your allowed CPU
set first. Use one placement label per group and set its mask with `taskset`.
These example masks are specific to the
[measured 16-core host](../../../docs/tooling/distributed_simulator_results.md#native-twix-and-cpu-allocation)
with CPUs 0 and 16 reserved for physics.

```toml
[placement]
home_a = ["hulks/1", "hulks/2"]
home_b = ["hulks/3", "hulks/4", "hulks/5"]
away_a = ["opponents/1", "opponents/2"]
away_b = ["opponents/3", "opponents/4", "opponents/5"]
```

Start these four groups in separate terminals on that host.

```sh
taskset -c 1-3,17-19   simulator-robot --server sim.lan:7600 --lan --host home_a --output /data/players
taskset -c 4-7,20-23   simulator-robot --server sim.lan:7600 --lan --host home_b --output /data/players
taskset -c 8-10,24-26  simulator-robot --server sim.lan:7600 --lan --host away_a --output /data/players
taskset -c 11-15,27-31 simulator-robot --server sim.lan:7600 --lan --host away_b --output /data/players
```

Keep each CPU configuration in its own benchmark file. The ranking tool sees
the same host identities for all these runs. Alternate configurations and
compare only complete trials with the same inputs.

The existing [local and owned MCP workflows](../README.md) remain available.
Remote physical gamepads, adding new roster numbers during a distributed
match, remote MCP attachment, centralized recording download and automatic
placement are outside this release.
