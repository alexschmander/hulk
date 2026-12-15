# GameController integration

The driver runs the upstream `game_controller_runtime` with its real UDP
receivers and normal match actions. Use the same ONNX Runtime and MuJoCo setup
as the [simulator](../../README.md#verify). The tests need Linux, Python 3.11
or newer, Rust and libclang. The isolated runs also use `ip` and `unshare`.
The virtual Ethernet run uses `nsenter`, Linux bridges and veth pairs.
The upstream checkout used for development is GameController
`a6cc98bb9f7c0f03912134b333194af3fa880798`.

Run from the repository root. Set `GC` to a local checkout of the upstream
GameController. The driver build uses a temporary manifest and leaves that
checkout unchanged.

## Owned tests on one machine

The existing local regression starts ten in-process players and checks the
production message filters.

```sh
GC=/path/to/GameController
HSL_PLAYERS=5 SIMULATOR_TEST_ROBOTS=5 SIMULATOR_TEST_OPPONENTS=5 \
  SIMULATOR_TEST_MCAP_ENABLED=false HSL_TEST_FILTER=five_players_dynamic \
  tools/simulate/tests/hsl/roundtrip.sh "$GC"
```

Build the two standalone roles separately to check the dependency split.

```sh
cargo build --locked -p simulate --no-default-features \
  --features physics,distributed --bin simulator-server
cargo build --locked -p simulate --no-default-features \
  --features robot,distributed --bin simulator-robot
bin="${CARGO_TARGET_DIR:-target}/debug"

tools/simulate/tests/hsl/roundtrip.sh "$GC" --distributed \
  "$bin/simulator-server" "$bin/simulator-robot"
tools/simulate/tests/hsl/roundtrip.sh "$GC" --namespaces \
  "$bin/simulator-server" "$bin/simulator-robot"
```

Both modes create a private user and network namespace, an isolated
GameController interface and a fresh 5v5 match with a ball at midfield.
The driver starts after all players have joined. The fixture closes the
workers and server after testing. `--distributed` uses loopback for all workers.

`--namespaces` creates a bridge on the backend at `10.1.0.1` and four extra
network namespaces with distinct loopback devices. It starts H1, H2, H4
and H5 at `10.1.0.2`, five opponents at `10.1.0.3`, H3 at `10.1.0.4` and
the upstream controller at `10.1.0.5`.
In Ready it moves H3 to the first worker network and back with a fresh
process at each paused handover. It checks the kernel network namespace
of each new PID, the frozen tick and unchanged ball, peer instances and
poses. The new H3 must receive the current controller state before the
match resumes and send a fresh return afterwards. After
the upstream test it starts another 5v5 match on the same virtual hosts,
this time using the automatic referee. The second match checks penalties,
returns, peer routes, team budgets and pause. These are
**single-machine virtual Ethernet tests**. All processes still share the
machine's CPU, memory, filesystem and kernel. Use physical hosts to measure
LAN placement performance.

### Native Twix and a workspace player

The [developer test](../distributed/README.md) runs `virtual_matrix.py
--handover` with a reference build, a modified worker and an actual Twix
window. It needs no upstream controller. It uses the same isolated bridge
and starts 5v5 Localization with the automatic referee and recording on.
Twix and H3 both start in the developer namespace. At tick 50 the candidate
takes over H3 there. The test queries the ROS-Z graph for Twix's subscription
to the new diagnostic. At tick 150 the reference worker takes over H3 on
compute A. Twix must stay in the developer namespace, follow both changes
of instance and leave no candidate diagnostic on the reference.

The test checks the nine peers, ball and tick at each commit, closes Twix
and advances one more step. It then resumes playback and lets a new native
viewer take control. The fixture suspends that process for six seconds to
expire both the operator lease and the connection. The match must keep
running and the same viewer must regain control after resuming. After the
viewer exits, the fixture pauses and checks all 12 recording entries.
`handover.json` records the network identities, subscription, handovers,
reconnection ticks and recording locations. Use a fresh directory per run.

With `--rebuild-candidate release`, the fixture resumes after tick 50 and
compiles the edited node on the developer network with all ten original
workers running. It maintains the operator lease and pauses after a successful
build. The two handovers then occur at that pause and 100 ticks later.
The [timing procedure](../distributed/README.md#measurements) explains how
to compare compile time, paused replacement and time to live inspection.

## External match on a trusted LAN

Start a dedicated **paused** 5v5 match with the external referee. Use the
Motion & behavior profile for this fixture. Ensure no other controller is
active and no live robots share the test network. Run the driver on a host
whose selected IPv4 interface can broadcast to the backend and reach the
match control address. The command starts a real GameController on that
interface and actively controls the match.

```sh
tools/simulate/tests/hsl/roundtrip.sh "$GC" --attach sim.lan:7600 enp3s0
```

The test acquires the operator lease, runs the actions below and
leaves the attached match paused. It stops its own controller and detaches.
It never launches or stops remote workers. The controller sends state on
UDP 3838, receives player returns on 3939 and receives team-budget packets
on 10024 and 10005. Only the backend needs that controller connection.
Use `--lan` on the server to accept external broadcasts on UDP 3838, even
when its control socket binds loopback. Without `--lan` the distributed
controller socket listens on `127.0.0.1:3838` only. Automatic mode always
uses private loopback ports.

Every worker also needs a bidirectional path to the match's advertised UDP
relay. The worker's probe must succeed before starting the robot stack.

## Evidence

The distributed checks cover ten independent player returns, field sides,
kickoff ownership, pickup and release of player three on each team while
switching the requested speed from 1× to 0.5×, 2× and back to 1×, a
whistle in Set, walking on both sides, a paused simulation while the
controller clock runs, and return loss and recovery at the controller.

The test compares each sender's original broadcast count with the receiving
adapter counters on the four teammates and the decrement in the real
controller's message budget. A robot's own HSL socket already receives
its loopback broadcast, so the relay injects it only on peers. Repeated
identical messages count separately. A replay of the same relay sequence
counts once.

The script prints the run directory under
`${CARGO_TARGET_DIR:-target}/hsl-roundtrip`. The stage files contain player
status JSON. `last-snapshot.json` captures the final viewer state, including
the last known tick and per-worker UDP counters. Owned sessions also keep
server and worker logs under `match/`. The upstream controller records
its budgets in `paused_budgets.json` for direct comparison with all ten
robots. The namespace test records `virtual-lan.json`, `handover.json`
and `automatic.json`, with automatic match logs in `automatic/`.
These files stay on the test host.

Run the smaller in-process UDP fixtures without an upstream checkout.

```sh
cargo test --locked -p simulate --lib relay::
```

### Single-host validation on 2026-12-15

The local one-player and local 5v5 roundtrips passed. The distributed
fixtures below used the same worker executable for all slots, the
Motion & behavior profile and disabled MCAP. Counts refer to each
fixture's paused accounting checkpoint, before the final resume.

| Transport and referee | Original broadcasts | Peer deliveries | Final budgets from 12,000 per team |
|---|---:|---:|---|
| Loopback, upstream | 80 | 320 | 11,960 each |
| Virtual Ethernet, upstream | 80 | 320 | 11,960 each |
| Virtual Ethernet, automatic | 120 | 480 | 11,940 each |

In the virtual Ethernet run, H3 moved from the developer network to
compute A in 1.55 s at tick 34 and returned in 1.62 s at tick 68.
At both frozen ticks the new instance had received one state and sent
zero packets. All ten players exchanged messages after resume. These
are observations from one machine. Counts vary with play, system load
and packet timing. Physical LAN validation remains open.

The attached-session runner also passed from the controller namespace
using `--attach 10.1.0.1:7600 eth0`. After detach a new viewer acquired
the lease and found all ten original processes paused at tick 3,602.
An earlier attempt timed out during worker startup under concurrent
builds and high memory pressure. The retry used the same binaries and
timeouts once the load decreased.
