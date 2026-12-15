# Distributing one HULK match across machines

Design proposal for the Twix motion simulator at `4c24a6f1e`. All executable names, wire formats, budgets and milestones below are proposed. This document describes engineering work, with no change to the running simulator.

## Recommendation

Keep the entire field in **one authoritative MuJoCo world**. Give each robot an independently placeable process running the existing profile-selected robotics stack. Make Twix a client that renders locally from body transforms and submits commands. A match can then run with Twix closed, and a laptop can join a running match without loading the physics engine or robot models for inference.

**Prove one remote walking robot before committing to the full migration.** A lost display frame costs smoothness. A late motor command delays every player. The first experiment should measure both the time saved by moving robot computation and the time added by the slowest network exchange. Moving Twix off the simulation machine is independently useful even if the robot experiment misses its performance goal.

**Planning estimate** — 17–28 person-weeks for the trusted-LAN release, including a 1–2 person-week feasibility experiment and 3–5 person-weeks for replacing a paused player. Two experienced engineers could target roughly 11–18 calendar weeks. No distributed performance was measured for this proposal.

Jump to [the developer workflow](#first-boot-and-joining), [paused replacement](#replace-one-robot-while-paused), [timing](#feasibility-and-performance-budget), [milestones](#implementation-sequence-and-effort), [acceptance tests](#release-tests-and-optimization-decisions) or [cluster deployment](#cluster-preview).

### Workflows

| Workflow | Development laptop | Lab machines | Success criterion |
| --- | --- | --- | --- |
| Observe or tune | Twix only | One backend and all ten robot stacks, placed using the measured fastest configuration | Closing Twix leaves the match running. Reconnecting restores scene and inspection without changing match time |
| Change one robot | Twix plus a separately built worker for `/hulks/3` | Same backend and the nine reference players | Only H3 runs the developer's build. It can be inspected and controlled like any other player. Rebuilding H3 requires no lab binary rebuild |
| Run a speed experiment | Twix optional | Same scenario with all players co-located, then split between compute hosts | Report the fastest correct placement and the cost of placing H3 on the laptop |

Treat behavioral fidelity as a release gate. **Maximize validated simulation seconds per wall second for one match** within that constraint. Keep a second metric for developer iteration time from rebuilding one player to a ready match. Optimize those workflows separately. An actively compiling or suspended laptop can determine the speed of all ten players when it owns one of them.

### First release scope

- One Linux backend, one private Zenoh router per match, one to ten independently placed K1 robot workers across Linux hosts, and a remote Twix operator on a trusted wired LAN. Multiple robot processes can share one machine, including the physics machine.
- A fixed roster of one to five HULKs and zero to five opponents. Replace an existing player with a fresh stack while paused, including moving that slot between hosts. Keep the four presets and independent estimator flags, identical match profile across players, synthetic inputs, automatic referee and external GameController.
- The operator can attach, inspect either team, run, pause, advance, change speed, edit the scene, reset poses, use body buttons and whistle, manage the referee, and stop explicitly. Keep live logs, parameters, plots and optional per-robot MCAP. Keep the current speed selector and benchmark at the 16× ceiling. Show achieved speed and limiting player. Preserve the step and control contract at every speed.
- Keep existing local Twix and owned headless MCP workflows working throughout. Initially launch distributed roles manually from a manifest. Treat adding a new player number during a match, remote physical gamepad, remote MCP attachment, centralized retrieval of recordings and unattended scheduling as separately estimated extensions.
- Exclude camera image synthesis, microphones, arbitrary incompatible robot protocols, distributed contact solving, live migration, crash-transparent continuation, public network exposure and bit-for-bit replay. The full [hulk_ros_z executable](../../crates/hulk_ros_z/src/main.rs) starts extra hardware and perception producers. Running it unchanged would require a separate device simulation project.

## Deployment and ownership

```text
Operator laptop                     Simulation host
Twix + Bevy renderer  <-- scene ---  match service + MuJoCo + automatic referee
                      -- commands ->      |                |
Twix robot panels     <----------- private Zenoh router    | direct tick streams
                                           |               |
                                      +----+---------------+----+
                                      |                         |
                                 Robot host A              Robot host B
                                 /hulks/1, /hulks/2        /opponents/1, ...
                                 one process per player    one process per player

External GameController <--> backend UDP relay <--> robot-local UDP adapters
```

The developer can place any one of the robot processes on the operator laptop. It connects directly to the backend like every other worker. Twix never proxies that robot. All links may use loopback. Keep the local in-process fast path for regression comparison and performance. A combined server build can embed reference workers, with the same ONNX requirements as a robot host. A physics-only build must also work. Both local and remote deployments should use one implementation of the match rules, clock, command handling and robot lifecycle.

| Role | Owns | Needs on that host |
| --- | --- | --- |
| Match service | Scene membership and edits, model rebuilds, contacts, sensor sampling, geometric visibility, actuator application, match clock, referee, network relay and session manifest | MuJoCo, MJCF and collision assets, field and physics parameters. Minimal Bevy ECS is fine. EGL only for optional headless rendering |
| Robot process | One ROS-Z context and logical clock, selected production nodes, inference, simulated SDK traffic, sensor and reference publishers, noise and visual odometry state, input handlers, logs and recording | ONNX Runtime, networks, parameter layers and writable recording storage. No graphics device or MuJoCo after extraction |
| Twix | Visual assets, camera, picking, interpolation, editor gestures, robot selection, normal ROS-Z inspection panels and optional gamepad capture | Bevy renderer, meshes and textures, protocol and ROS-Z client. No simulator runtime, ONNX model files or MuJoCo installation required |
| Router | Match-scoped discovery, ROS-Z observability, SDK namespace isolation, simulator commands and scene stream | Explicit listener and advertised endpoint independent of Twix lifetime |

### What already exists and what must move

| Existing code | Reuse | Change |
| --- | --- | --- |
| [Simulator panel](../../tools/twix/src/panels/simulator.rs) and [Simulator](../../tools/simulate/src/lib.rs) | Setup, toolbar, widgets and viewport | Split the owner of the match from the owner of the window. Closing a remote panel detaches. Preserve stop-on-close for a locally owned match |
| [MCP worker](../../tools/simulate/src/mcp/worker.rs) | Minimal Bevy app, session startup, scene edits, stepping and status | Extract typed session operations shared with Twix. The current Unix socket, JSON dispatch, loopback router, memory-mapped clock and recording paths are local implementation details |
| [SharedPhysics](../../tools/simulate/src/shared_physics.rs) and [robot scene](../../tools/simulate/src/scene/robot.rs) | Cached nonblocking body poses and existing mesh-to-link mapping | Replace closure edits at the client boundary with typed requests. Split creation of visual entities from MJCF objects. The MCP scene read contains root poses only, insufficient for joint animation |
| [Team](../../tools/simulate/src/team.rs) and [Robotics](../../tools/simulate/src/robotics.rs) | Stable team/player identity, parallel initial startup, isolated runtimes and per-player clocks | Replace direct access to `Member.io` with a local or remote robot endpoint. Keep a backend roster mapping IDs to physics entities and last accepted robot state |
| [Physics worker](../../tools/simulate/src/simulation.rs) and [SDK substitute](../../tools/simulate/src/simulated_sdk.rs) | Existing sampled dynamics and fresh-command requirement | Split SDK message handling from MuJoCo actuation. Introduce a bounded, sequenced exchange for each robot |
| [Twix backend](../../tools/twix/src/backend.rs) and [namespace discovery](../../tools/twix/src/namespace_discovery.rs) | Router connection, scope switching and discovery | Obtain the router and root scope from the match. Keep the simulator client alive across player selection changes. Today `--router` alone cannot move physics or the panel |
| [UDP relay](../../tools/simulate/src/network.rs), [controller](../../tools/simulate/src/controller.rs) and [telemetry](../../tools/simulate/src/telemetry/mod.rs) | Production packet formats, input gating, per-robot recorder | Replace loopback-only delivery, separate the physical device from the team, and represent recording ownership explicitly |

## Interfaces and network traffic

Keep two domain interfaces. A **match client** opens a session, subscribes to snapshots, submits commands and observes completion. A **robot endpoint** prepares one player, joins it at a clock boundary, exchanges steps, handles asynchronous inputs and drains on stop. Local adapters call the existing implementations. Only the network adapters know about framing, reconnects and transport errors. Keep protocol data independent of Bevy, MuJoCo, Tokio handles and the full robotics dependency graph.

| Traffic | Proposed first implementation | Delivery policy |
| --- | --- | --- |
| Lifecycle, edits and inputs | Typed Zenoh queries and replies under a simulator control prefix, separate from ordinary ROS-Z topics | Session ID, operator lease, unique request ID, optional expected scene revision. Cache outcomes for retries. Report accepted, applied tick/revision or explicit failure |
| Scene and status | Zenoh publications plus a full snapshot query on attach | 30 updates per wall second initially, bounded latest-value buffer. Skip stale views. Publish changes while paused and refresh on reconnect |
| Physics and robotics | One persistent, direct, full-duplex TCP connection per robot, length-prefixed bounded binary messages, TCP_NODELAY, explicit protocol version | One outstanding step per robot. Fan out concurrently. Never drop, duplicate, or replay a step to catch up. Keep bulk reads and UI traffic off these sockets |
| Topic inspection, parameters, logs and services | Existing ROS-Z clients through the match router | Subscribe on demand. Keep ordinary node-to-node traffic and recording on the robot host where possible. Measure actual routed bytes with recording enabled |
| GameController and team packets | Backend UDP gateway and per-player local UDP adapters with addressed datagram forwarding | Preserve datagram boundaries, team isolation, packet translation, return routes and accounting. No dependence on LAN broadcast for teammate delivery |

Use a dedicated router per match. Legacy sessions retain `hulk_simulator/hulks/N`, `hulk_simulator/opponents/N` and the existing ROS names. Distributed sessions add a worker instance ID to the transport scope as described below, while retaining the same ROS names. Isolate the router from live robot discovery, disable implicit scouting and reject conflicting environment overrides. Advertise a reachable address explicitly. Sharing a router between matches would require a session component in all scopes, including discovery, MCP targets, raw Booster requests and replies. A session ID in a simulator message cannot isolate unmodified ROS-Z topics.

Bind to loopback by default. Require explicit LAN configuration, validate role, session, roster assignment, version, bounded payload sizes and finite values before accepting data. Keep the trusted network assumption visible. An operator lease arbitrates simulator commands only. Direct parameter and topic writes remain possible for ROS-Z clients on that router. Enforced read-only spectators or operation across trust boundaries require access control for **both** interfaces.

### The critical exchange

[Motion](../../crates/nodes/motion/src/lib.rs) ticks every 2 ms of logical time. [MuJoCo stepping](../../tools/simulate/src/bevy_mujoco.rs) evaluates sensors before integration. The current SDK checks for a new packet sequence in active Custom mode, including standing. It does not prove that inference consumed a specific observation. Retain that distinction in the wire protocol.

1. The backend starts paused with an initial control state from each robot's warm-up. For state at time `t`, it prepares dynamics, applies the accepted controls in stable robot order, runs the referee and captures contacts, observations and any due camera frame at `t`.
2. Compute the next physics state and issue one `Step` per player containing session, robot instance, step number, object epoch, capture time, next logical time, body sample, any due frame and ordered events. Only the backend advances the world. The robot must receive permission to reach `t + dt` before the backend waits for a command triggered by that clock tick.
3. The worker publishes the body references and paired [joint and low-state samples](../../tools/simulate/src/sensors.rs) with the capture timestamp. Deliver the matching frame after its body sample. Advance the local clock exactly once to the supplied next time. Keep ROS-Z callbacks asynchronous. Validate this ordering against the local path, which overlaps publication and integration. Avoid a second round trip for clock synchronization.
4. Return `StepResult` with the acknowledged step, robot clock, SDK mode and generation, command sequence and validated 22-joint command when applicable. Include the latest primary penalty state used by the [referee](../../tools/simulate/src/autoref/physics.rs), freshness metadata, and changes to detection demand. Send low-rate display fields and health separately.
5. The backend can overlap the next position and velocity calculations with the replies. Before applying the next controls, require all expected replies for the same session, instance and step. In active Custom mode require a fresh joint sequence. Damping, Prepare and the transition before the first Custom command retain their current local controller semantics. A mode change discards previous targets. LED updates never count as a motor packet.
6. On pause or the final requested step, drain pending publication and clock acknowledgements before reporting the reached time. Do not require another clock tick to acknowledge a pause. A paused edit may trigger a stationary sample at the same time. Give it an independent revision and never advance logical time for it.

The physics thread should wait on a bounded result set, with network reads and writes handled independently. Keep status, cancellation and stop responsive even if a peer stalls. Log a recovered step after 100 ms of wall time. Hold the original grant open for up to two seconds from dispatch, using one deadline across all robots. Preserve the inference deadline in simulation time and require fresh motors throughout the wait. This leaves **2 ms** as the entire throughput budget per step at 1×. A missing worker freezes further integration, identifies the player and last acknowledged tick, and marks the run failed if the peers disagree. Preserve the last complete snapshot and finalize reachable recordings. Restart with a new session after an unreconciled mid-step failure. A worker lost at a fully acknowledged pause may be replaced in place. A viewer disconnect releases held inputs and the operator lease without terminating the match.

### Sensor and SDK boundary

- Keep [RobotBinding](../../tools/simulate/src/robot_io.rs), contact queries, camera ray tests, joint limits and Prepare trajectory application next to MuJoCo. Send measured serial motor and IMU values, support, body transforms, camera geometry and the kinematic data required by [body references](../../tools/simulate/src/reference.rs). Omit internal indices such as the camera housing. Encode the joint order, units, quaternion convention and coordinate frames in versioned fixtures.
- Keep [profile ownership](../../tools/simulate/src/profiles.rs), raw Booster CDR publication and RPC responses, reference topic gating, noise seed, dropout and camera-motion history with the worker. Keep the production low-state bridge, motion, inference and hardware interface together. Reuse shared validation on both sides. Avoid a network hop per ROS-Z publication.
- At roughly 30 Hz of simulation time, attach [synthetic detections](../../tools/simulate/src/observations.rs), ball states, other robot positions, sequence and reset epoch to the matching sample. Reuse its body data. In the first prototype compute required geometry conservatively, then propagate subscriber demand including MCAP wildcard subscriptions. A pose reset must break visual odometry continuity. Measure camera-frame skips independently of dropped display frames.

## Startup, control and shutdown

### First boot and joining

Use a versioned match manifest containing the map of robot IDs to expected worker identities, location, ball, profile flags, referee and competition settings, recording policy and advertised endpoints. Each host maps asset IDs to local paths. Exchange build ID, protocol version, model and effective configuration digests. Check common field geometry and joint layout across all hosts, while allowing player number, host paths and private ports to differ. Replace compile-time source-tree paths with installable asset roots. Preserve the existing per-session writable parameter layer.

Example 5v5 manifest and commands for a developer working on H3. These names illustrate the proposed interface. The reference build is already installed on both lab hosts. The operator runs each command in its own terminal. A small host launcher starts one child per assigned player and forwards stop signals. Each child can also run directly under Cargo or a debugger.

```toml
[match]
location = "hsl_middle"
profile = "localization"
referee = "automatic"
speed = 16
record_mcap = true

[placement]
compute_a = ["hulks/1", "hulks/2", "hulks/4", "hulks/5"]
compute_b = ["opponents/1", "opponents/2", "opponents/3", "opponents/4", "opponents/5"]
developer = ["hulks/3"]

[build]
default = "reference"
"hulks/3" = "workspace"
```

```sh
# Simulation host
simulator-server --manifest match.toml --listen 192.168.10.10:7600 --advertise sim.lan:7600

# Compute hosts A and B respectively
simulator-robot --server sim.lan:7600 --host compute_a
simulator-robot --server sim.lan:7600 --host compute_b

# Development laptop, from the checkout being edited
cargo run -p simulator-robot -- --server sim.lan:7600 --robot /hulks/3
twix --connect-simulator sim.lan:7600 /hulks/3
```

In this example `sim.lan` resolves to `192.168.10.10`. For laptop-only visualization move H3 into the compute A list, remove the workspace override and omit the laptop worker. The simulation host may also be compute A. The backend advertises the match router, stream addresses and relay endpoints during registration. No source tree or network filesystem is shared.

**Allow compatible code differences.** Pin the reference executable and model digests for the nine normal workers. A workspace slot may differ in implementation, parameters, weights and revision. Record the commit, dirty flag, binary digest, model digests and effective parameter fingerprint per robot. Show the difference in Twix and persist it beside recordings. Require agreement on step schema, coordinates, units, joint order, physics timestep, shared field geometry, HSL wire format and mandatory match-facing messages. Inspect optional topics through the schema advertised by that player. Disable an incompatible typed panel with a clear error. A new debug topic or an altered behavior implementation must not block a join.

**Development loop.** Reserve H3 before launch so a reference worker never claims it. Build a candidate while the old process runs, pause at a completed tick, replace H3, inspect the new stack and explicitly resume. Pause before attaching a debugger that will suspend the worker. Keep the supervisor and pause controls outside the robot process. Unplanned loss during a running step follows the [step failure policy](#the-critical-exchange).

### Startup sequence

1. The backend reserves the roster, loads field and physics settings, starts the router and relay, and reports missing players. Prevent duplicate identity claims before creating any publishers. The backend owns shared ball physics and field configuration. Today the GUI takes parameters from the first robot. Replace that dependency with a single authoritative binding and a compatibility route for existing parameter edits.
2. Workers join outbound, prepare local UDP endpoints, writable recording directories and parameter layers, start recording before publishers, and launch the selected nodes. Report progress and reject incompatible configurations before running the match.
3. [Bootstrap](../../tools/simulate/src/simulation.rs) currently builds a separate temporary MuJoCo world per player. Generate the same held-pose observation on the backend, send it once per compatible configuration, and let workers replay it locally on private clocks starting 20 simulated seconds behind the target. Preserve real button transitions, safe-pose checks, inference initialization and fresh commands during catch-up. Do this concurrently. Avoid thousands of network exchanges during warm-up.
4. Join only at an agreed tick. Distinguish process connected, robot warmed up, world bound, profile ready and localization acquired. Start paused when all required players have joined. If startup fails, cancel pending work, close sockets and report partial recordings. The separate live-add extension needs a moving catch-up target, vacant spawn reservation and a join barrier.
5. On explicit stop, prevent new edits, cancel outstanding waits and inputs, stop physics, drain per-player recordings and collect final status before tearing down the router. Report missing acknowledgements and incomplete segments. Workers that lose the backend must stop advancing and finalize locally after a bounded grace period.

### Replace one robot while paused

**The roster slot survives. The execution instance changes.** H3 keeps the same name, player number, team, physical entity and referee identity. Its new process starts with fresh behavior, localization, filters, inference, SDK state, command counters and writable parameters. Preserve everyone else's running processes. Use a new instance ID for every attempt, including if the build is unchanged.

1. **Prepare.** In Twix select H3 and request replacement. Pause at a completed boundary, drain in-flight frames and controls, cancel held input, and reject concurrent resume, stepping, conflicting edits or a second replacement. Show the frozen tick and the current build. Issue a single-use replacement ID bound to this session, slot and current instance. The developer runs the worker command above with `--replace <replacement-id>` on the chosen host. This is the only allowed duplicate slot claim. Preflight binary compatibility, model files, parameters, disk and UDP ports before touching the old worker.
2. **Stage privately.** Start the candidate in its own unique, inactive instance scope with a private UDP adapter, recording directory and clock. Reuse normal held-pose bootstrap up to the frozen match time. Keep candidate returns, team broadcasts and commands out of the match. Keep the old and new publishers in distinct scopes. The old instance stays paused and recoverable until handover. If it has already exited at a clean pause, keep its slot vacant and block resume until a new instance is ready. On error or cancellation destroy staging resources and retain the old binding if available.
3. **Choose the handover pose.** Proposed default is to preserve field X/Y and heading, ground the robot upright in the validated start posture, zero its velocities and clear controller history for that body. Preserve legitimate penalty placement. Check for contact with another player or the ball before committing. If blocked, offer explicit repositioning to a vacant legal slot or cancel. Show the proposed change before applying it. A moving or fallen pose cannot be assumed compatible with a fresh standing controller.
4. **Commit at the same tick.** Switch the roster binding, authorized tick stream, relay routes and observation target to the new instance as one backend operation. Keep a distinct Zenoh scope for each instance from its first publication, e.g. `hulk_simulator/instances/<id>/hulks/3`, with stable ROS name `/hulks/3`. Resolve the active scope through the roster instead of constructing it from the player number. Staged instances must stay out of active discovery and inspection. Reject every message with the old instance ID. Do not let a delayed command or UDP return leak through.
5. **Resynchronize.** Reset only H3's mode controller, last command, camera epoch and referee motion history affected by placement. Retain the match score, half, timers, side, penalties, team budgets and ball. Deliver current GameController state, resample at frozen time, invalidate the old Twix topic caches, re-resolve schemas and reconnect panels even if the namespace string is unchanged. Verify Initial and a fresh standing command during staging, then show the actual state once current game packets arrive. Estimator acquisition may require resumed simulation. Never advance the other robots to warm H3.
6. **Finalize.** Mark the replacement in the session index with old and new instance IDs, digests, frozen tick and any pose change. Stop and finalize the old recording separately. Candidate warm-up may overlap earlier timestamps, so preserve segment identity and exclude pre-join samples from the normal match timeline. Report recorder failures independently. Require an explicit resume. Failure after commitment leaves the world paused for a fresh attempt, with no automatic rollback to an outdated controller.

An ordinary [Twix namespace switch](../../tools/twix/src/main.rs) compares scopes derived from the namespace. Key the distributed connection by session and instance as well, so switching H3 from one build to another works without changing selection. Keep the candidate's final unique scope throughout warm-up and activation. If an external GameController is running, its wall clock and incoming state continue through the pause. The frozen guarantees cover simulator-owned time and physics. Asynchronous events can still change robot state.

### Twix interaction

Build a client-only feature separate from the current [Twix simulator feature](../../tools/twix/Cargo.toml) and [MuJoCo linker setup](../../tools/twix/build.rs). Keep the existing local launcher. Define a scene description for field, goals, ball dimensions, visual asset versions, roster, stable object IDs and an ordered link table. Follow with complete pose snapshots keyed by scene revision, monotonically increasing snapshot sequence, sampled tick and simulation time. Label poses with the evaluated state's time, even if the match clock has already advanced.

Render the latest complete state without blocking the paint loop. Interpolate only between compatible samples. Snap to the authoritative pose after pause, reset, teleport, rebuild or a sequence discontinuity. Expose snapshot age, actual speed and stale worker status. Keep camera and selection local. Include jersey, LED, motion-vector inputs, score, penalties, referee decisions and recorder health. Refresh the scene description if a revision is missing. Never send Bevy entity bits as a client-visible identity.

Convert [viewport edits](../../tools/simulate/src/viewport.rs) to begin, update, commit and cancel operations. The backend captures prior run state and pauses at a boundary. Coalesce intermediate drag positions, confirm the final edit reliably, and restore the previous running state only after commit. On disconnect cancel the gesture, release buttons and leave the world paused if its placement is uncertain. Reject stale revisions and return current state. A retried add-ball or referee call must have exactly one effect within the session's retry window.

Preserve wall time for button holds, transport deadlines, controller freshness, LED blinking and the external GameController. Preserve simulation time for the 750 ms whistle, robot timers and automatic referee, including the existing wall heartbeat during pause. Maintain input handling while the tick stream is idle. For remote gamepad support keep physical capture on Twix, require a fresh Start press after switching targets, disconnect unselected players and test the existing 250 ms freshness behavior with wall-clock skew.

### Team communication and recordings

The production [HSL endpoint](../../crates/hsl_network/src/endpoint.rs) sends and receives teammate messages on the same UDP port. The current [robot override](../../tools/simulate/src/robotics.rs) broadcasts to `127.255.255.255`. Simply changing the router address would silently split teammates by host.

- Keep exactly one external GameController listener on the backend, with state on UDP 3838, returns to 3939 and team budgets on 10024 and 10005. Keep automatic mode's private endpoints. Apply opponent ID translation between team 24 and 5 once at the gateway.
- Give each worker a private local HSL channel. Capture broadcasts from the production socket, tag them with session, team, sender, instance and sequence, fan out to same-team peers and send one accounting copy. Inject incoming broadcasts from a distinct adapter source port and suppress recapture. Preserve the endpoint's existing self-delivery behavior. Test repeated identical payloads, co-located players, cross-host peers and opposite teams with the same player number.
- Deliver GameController state from a local adapter so production replies return to the correct local socket. Forward replies with their player identity. Keep referee contact judgments on the backend and use acknowledged player state for penalty decisions. Test state and return delivery during pauses and speed changes.
- Write MCAP, structured logs and parameter snapshots on the robot host. Maintain a backend index keyed by session, robot, instance and segment, with host, completeness, time range and drop counts. Retain source time, logical receipt time and local wall time separately. An unwritable destination fails startup. Later recording errors remain visible without silently stopping play.
- Preserve the existing [MCP design](simulator_mcp_design.md) and [contract](simulator_mcp_contract.schema.json) for owned local sessions. For remote support run the observer beside the backend or explicitly define its receipt clock. A periodically refreshed UI clock cannot replace the [shared atomic clock](../../tools/simulate/src/mcp/clock.rs). Fetch immutable checkpoint segments with checksums and bounded reads before archive queries. Distinguish an unavailable remote recording from an empty topic. Detaching an observer must never kill a separately owned match.

## Feasibility and performance budget

With the current 2 ms timestep there are 500 steps per simulated second. Ten active players produce 5,000 robot exchanges per simulated second. Each step waits for the slowest required player. Compute the wall budget as `2 ms / requested speed`. At 1× it is 2 ms, at 2× it is 1 ms, and at 4× it is 0.5 ms. Physics, encoding, scheduling, network transit, robot computation and the unhidden part of the wait must fit together. A 1 ms round trip alone consumes half of a 1× budget. Neither more CPU cores nor a higher bandwidth link removes that delay.

An illustrative break-even calculation makes the placement trade-off concrete. A lab machine running 3× takes about 667 µs per step. If offloading nine robots removes 250 µs of work from the critical path, the entire extra unhidden exchange with the slowest worker must cost less than 250 µs to beat that baseline. At a cost of 400 µs, the new total is about 817 µs and playback falls to 2.45×. These numbers illustrate the decision rule. Repeat it with measured end-to-end times on the target machines.

Use these sizing examples only to provision the experiment.

- If the encoded observation averages 2 KiB and the response 640 bytes, the 5v5 backend sends about 82 Mbit/s and receives about 26 Mbit/s at 1×, before framing, camera extras, ROS-Z observers and file transfers. Multiply by achieved playback speed. Measure the actual payload distribution for every profile.
- For a scene with 23 rigid links per robot, seven 32-bit floats per link, ten robots and 30 updates per wall second, transforms alone use about 1.55 Mbit/s per viewer. A full-pose stream is small enough to try before implementing delta coding.
- Measure end-to-end barrier duration directly on the backend using a monotonic clock. Include p50, p95, p99, p99.9, maximum, sustainable simulated seconds per wall second, slowest player per tick, missed pacing targets and watchdog failures. Record physics, camera, codec, socket, publication and SDK wait spans separately. Do not subtract unrelated host clocks.

The [historical performance report](../../tools/simulate/README.md#november-2026-hill-climb) explicitly withdraws the 6.616× standing result as a current baseline after the motor freshness fix. Rebaseline this revision. Do not infer a distributed speedup from earlier single-host numbers.

### First decision point

Use a disposable adapter around one complete simulated robot stack and the existing physics loop. Test a synthetic echo at ten concurrent peers as a lower bound, then one real standing and walking player over loopback and two physical machines. Capture command age, throughput and posture with and without recording. Repeat on the same hosts under CPU and observation load. Compare direct framed TCP with a dedicated Zenoh stream only if transport cost is material. Keep one production transport after the experiment.

- If one player fails correctness, fix clock and mode ordering before scaling. If the empty ten-peer exchange already consumes the target budget, change placement or network assumptions before implementing full distribution.
- If the split is correct but misses 1×, report the measured ceiling and retain a co-located backend and robots with remote Twix for faster runs. For many independent experiments, placing whole matches on different hosts avoids a network barrier on every step.
- If a single match requires guaranteed speed on higher-latency links, investigate keeping motion, inference and hardware emulation beside physics while moving lower-frequency estimators. That changes the requested execution boundary and requires separate sensor-age and behavioral validation. Never silently reuse an old motor command or enlarge the physics timestep to make a benchmark pass.

## Implementation sequence and effort

These estimates are person-weeks for engineers familiar with the Rust workspace, ROS-Z, Bevy and MuJoCo, including code review, integration fixtures and developer documentation. They assume access to two wired compute hosts and a laptop, compatible Linux toolchains, a single trusted environment and no production node rewrites. The uncertainty is greatest around fast feedback, coexistence of two builds of one player and extracting the renderer without breaking local tools.

| Phase | Deliverable and exit test | Complexity | Person-weeks |
| --- | --- | --- | ---: |
| 0. Measure feasibility | Instrument current step timing, replay representative payloads to ten peers, run one real robotics stack remotely, and demonstrate two isolated instances of one namespace. Record a placement decision | High uncertainty | 1–2 |
| 1. Extract match session | Shared typed lifecycle, roster, command completion, authoritative world settings, stable object identities, headless server and independent router. Local Twix and MCP tests still pass | High | 2–3 |
| 2. Remote scene | Client-only Twix build, scene description, full articulated poses, namespace selection and late join. Attach to a co-located lab match from a laptop with no MuJoCo or inference assets | Medium–high | 2–3 |
| 3. Interactive Twix | Toolbar, referee desk, input routing, scene edits, reconnect and lease handling. A lost client cannot strand a drag or stop the backend | High | 2–3 |
| 4. Robot execution | Worker executable, portable bootstrap, shared local and network step contract, SDK split, timing, all profile combinations, worker recording. Run standing and walking with both local and remote players | Very high | 3–5 |
| 5. Multi-host match | UDP adapters, both referee modes, mixed team placement, telemetry index, host launcher and asset checks. Demonstrate ten players with accurate teammate delivery and accounting | High | 2–3 |
| 6. Paused replacement | Candidate staging, compatible workspace builds, instance-scoped discovery, physical handover, failure recovery, recordings and UI. Replace H3 on another host without restarting its nine peers | Very high | 3–5 |
| 7. Tune and qualify | Placement benchmarks, dependency audits, sustained matches, error injection, packaging, operator guide and release criteria below | High | 2–4 |
| **First usable release** | **All requested LAN workflows, including paused replacement** | **Large** | **17–28** |

A useful early deliverable is interactive remote Twix with all computation on one lab host after phases 0–3, about **7–11 person-weeks**. Phase 4 can begin alongside phase 2 after phase 1 defines the interfaces. Build the first mixed-host demonstration before spending time on interface polish. Phase 6 depends on both functional paths. With two experienced engineers, budget roughly **11–18 calendar weeks** for the release, allowing for shared integration and validation. One engineer should plan for roughly **4–7 months**. Re-estimate after phase 0 and the first 5v5 run. A strict guaranteed speed on unspecified hardware cannot be priced from the repository alone.

### Packaging and migration

1. Extract a small simulator protocol library first. Own versioned messages, identities, units, compatibility fixtures and typed errors there. Start inside the existing workspace. Keep business logic out of serializers.
2. Extract a match library and backend binary from the existing team, physics, referee and headless worker. Keep the existing MCP executable as a local adapter. Split shared model geometry from renderer-only geometry in the ball, goal and field modules.
3. Build a robot runtime library and worker executable around the existing profile table and robot stack. Move pure sensor data and validation out of modules importing MuJoCo. Split egui button rendering from raw button events. Avoid requiring a Bevy renderer on worker hosts. Preserve a composite local feature that links the in-process adapter.
4. Extract the simulator view and client from the current all-in-one [simulate package](../../tools/simulate/Cargo.toml). Verify independent builds with Cargo dependency trees, dynamic library inspection and clean-machine launches. Keep the current launcher and saved layouts usable. Add a separate attach action, never auto-start a remote match on layout restore.
5. Ship distributed operation behind explicit launch options until parity tests pass. On regression, the existing local deployment remains available. Do not maintain two distinct physics loops or duplicate the production node list.

## Release tests and optimization decisions

| Test | Required outcome |
| --- | --- |
| Local regression | Run the [existing verification suite](../../tools/simulate/README.md#verify), [MCP smoke test](../../tools/simulate/tests/mcp_smoke.py), profile, dynamic team, automatic referee, telemetry and panel responsiveness tests. Retain the local launcher and recording replay |
| Protocol and step fixtures | Round-trip every command and sample type. Reject wrong identities, generations, invalid joint counts, nonfinite values, malformed frames, duplicate and out-of-order results. A single requested step advances every joined clock exactly once. No deadlock across initial Custom, Prepare, Damping, pause, edit and stop |
| Developer acceptance | Run 5v5 with H3 on the laptop, alter only H3's behavior and add a diagnostic topic. Rebuild, pause, replace and verify the build and new topic in Twix. Repeat by moving H3 back to a lab host. Confirm unchanged peer process IDs, unchanged world time, untouched peer poses and ball, isolated logs, recording boundaries and rejected stale packets |
| Failed replacement | Reject an incompatible schema, missing ONNX file, duplicate slot or blocked placement before commit. Cancel a warm-up. Verify the old player can resume. Fail the new process after commit and verify a controlled pause and retry |
| Motion and perception | Use every estimator combination. Compare stable standing, sustained walking, turning, falls, kick behavior, sensor counts, motor sequence age, frame epochs, ball tracking and localization with the local baseline. Retain existing walking fixture gates and localization age ≤250 ms, position error <15 cm and yaw error <0.1 rad. Sample throughout the run as well as at the end |
| Match traffic | Extend the [real GameController roundtrip](../../tools/simulate/tests/hsl/roundtrip.sh) across hosts. Verify ten returns, player-specific penalties and release, both sides, kickoff, same-team exchange, no opponent leakage and one budget charge per original message. Repeat with automatic referee and pause |
| Viewer and recording | Attach late, switch targets repeatedly, lose the viewer during drag, reconnect, change parameters and read logs. Verify live truth subscriptions, enabled and disabled MCAP, source and receipt times, zero unreported gaps and zero drops in clean acceptance runs. Verify explicit failure reporting with an exhausted recording disk |
| Faults and lifecycle | Exercise slow workers, injected jitter, disconnects, laptop suspend, stale client retries, router loss, stop while blocked and immediate restart. Never continue with a stale Custom command. The UI must identify the blocking player and last completed tick |

### Benchmark matrix

Extend the methodology of [performance.py](../../tools/simulate/tests/performance.py) with a runner that can launch or attach to a distributed session and collect counters on **all** hosts. The current benchmark assumes an owned local worker. Keep source revision, profile, initial state, duration, seed, recording policy and software builds fixed across a comparison. Report conflicts, failed trials and drops.

1. Establish controls on the fastest lab host with local in-process execution, then isolated loopback processes. This separates process overhead from LAN overhead. Add remote Twix with no panels subscribed, then typical panels and a high-volume inspection session.
2. Test the same total robot count with one remote player, all ten on another host, 5+5, a mixed team split, and 4+5+1 including H3 on the laptop. For mixed builds first run the reference binary in the laptop slot, then the candidate. Isolate revision effects from placement.
3. Screen 1v1, 3v3 and 5v5 across all four presets. For the finalists run at least three alternating fresh repeats of 5v5 Localization with 5 simulated seconds of warm-up and 30 uninterrupted simulated seconds at a requested 16×, standing and walking, recording on and off. Add a sustained automatic-referee match with real activity and live edits. Run an external-controller compatibility case at 1×.
4. Report achievable speed for each layout, CPU occupancy per host, memory, network traffic, barrier wait per robot, command age, recording drops, startup and paused replacement latency. Include the distribution across trials. Use the existing local accuracy gates and reject runs with stale control or instability before ranking speed.
5. Proposed engineering targets are less than 5% median regression on the local path and less than 5% median overhead for attaching an ordinary viewer. Prefer a split for speed only when it beats the best valid co-located run consistently beyond trial noise. Report whether 1×, 2× and 4× are sustainable. Keep the laptop placement selectable for development even if it costs throughput.

Tune the measured bottleneck. If network overhead dominates, reuse buffers, reduce repeated static fields and test direct streams or host-local aggregation without batching across simulated ticks. If robot execution dominates, rebalance by observed per-player cost, adjust worker and inference thread counts, and avoid reserving a physics core on robot-only hosts as the [current affinity code](../../tools/simulate/src/cpu_affinity.rs) assumes. If the backend dominates, profile contact solving, detection work and recording interference before adding machines.

## Cluster preview

Keep the same three runtime roles. Add a coordinator and one small launcher per managed host, outside the 500 Hz loop. A coordinator outage should leave an established match able to run. The backend remains authoritative for membership and replacement.

```text
Developer submits match manifest + optional externally owned H3 slot
                            |
                       Coordinator  ------ build and asset registry
                       /    |    \
              lab host A  lab host B  lab host C
              backend     4 workers   5 workers
                 |_________________________|_____ H3 on developer laptop
                    direct runtime traffic
                             |
                   session and artifact index
```

- **Scheduling.** Hosts advertise CPU topology, available memory, disk, cached builds and measured latency to candidate physics hosts. Reserve capacity for physics, select a low-latency group for one match, and place expensive players using observed step times. Keep developer-owned slots outside automatic relocation. Prefer whole-match placement for batches when it improves aggregate throughput.
- **Launch.** Resolve immutable binaries, models, parameter bundles and visual assets by digest. Start one backend and router, launch reserved workers, then return an attach address. Support simultaneous sessions with separate endpoints, identities, storage and quotas. Reserve exclusive external GameController ports per host or use isolated network namespaces.
- **Operation.** Collect health, placement, speed and per-player lag outside the tick loop. Stage a replacement through the same pause protocol. Restart failed sessions from a known manifest. Upload finalized recording segments asynchronously and expose a session index. Defer distributed state checkpointing until there is a specific recovery requirement.
- **Incremental effort beyond the LAN release.** Allow roughly 4–7 person-weeks for host launchers, inventory, scheduling and teardown on a fixed lab fleet, plus 2–4 for shared artifact collection, retention and access controls. Remote MCP attachment and archive integration add roughly 2–4, live new-player additions 1–2 and remote gamepad support 1–2. These are independent planning allowances. Multi-tenant operation, WAN timing and seamless recovery would need separate designs.

## Decision after the first experiment

Ship remote Twix regardless of whether spreading robots improves peak speed. Keep full-stack placement available for the laptop workflow. Choose the fastest validated lab placement from the benchmark matrix and publish the result with hardware, builds and recording settings. The benefit of the split is that users can choose where a specific robot runs without changing physics or rebuilding every other player.
