# Operating a remote match in Twix

Use a trusted wired LAN. The match service and the advertised Zenoh router must both be reachable from the laptop. The operator lease covers simulator commands. Other clients on this router can still publish ROS-Z messages and change parameters.

## Start or restart a match

From a checkout, run `./twix --manage-simulator` or choose **Settings → Manage simulator…**
in remote-enabled Twix. Configure a [dedicated remote workspace](../simulate/distributed/README.md#manage-a-match-from-a-checkout)
first. Deployment mirrors your checkout and deletes remote-only source files.
Twix calls the [Rust manager](../simulator/src/lib.rs) directly, sharing
the scenario and deployment code with `./simulator`. Builds and process
launches on remote hosts use `scripts/remote_workspace`. A standalone
viewer can still attach without having a checkout or SSH access.

1. Choose a scenario under **Presets**, or enter a local TOML path and click **Load**.
   In **Match**, select player numbers, a common profile, field, referee and
   speed limit. Turn on MCAP to record on each worker.
2. Drag player markers or the ball on the starting field. **Positions** lets
   you enter exact coordinates and heading or restore default starts. With an
   external referee, enable **Ball position** to add the initial ball.
3. Use **Compute hosts** to group players by name. Give each extra group a
   dedicated workspace under **Server workspace**. **Allow workspace build**
   permits one player to use a different build in the manual **Replace…**
   workflow. **Deploy robot code…** works without this setting.
4. Choose **Save as…** to create a reusable scenario. **Start and attach**
   deploys and opens the paused match. **Launch options** allows a different
   address, port, thread count or an existing package on the server.
5. To return to a deployed match, use **Check status** and **Attach**.
   **Load settings** copies its original starting configuration into the editor.
   **Restart…** replaces the checked session after confirmation. The new match
   starts at tick zero. **Back to workspace** leaves the match running.

The setup screen occupies the workspace. Workers and replacement controls
dock beside the scene on wide panes and below it on narrow panes. Switch
between **Workers** and **Referee desk** to keep the field visible. **Workers**
has separate **Players**, **Timing** and **Match** views. Use Escape to dismiss
the Stop confirmation.

## Attach from a laptop

From the repository root, use the match service address supplied by the backend operator. The final namespace is optional.

```sh
./twix --connect-simulator sim.lan:7600 /hulks/3
```

This launcher builds only the viewer. The equivalent standalone build embeds the K1 meshes and football textures and needs a WGPU graphics adapter. It requires no MuJoCo libraries, motion models or ONNX Runtime.

```sh
cargo build --locked -p twix --features remote-simulator
target/debug/twix --connect-simulator sim.lan:7600 /opponents/2
```

A viewer may join during startup or after play begins. Leave `ROS_Z_NAMESPACE`, `ROS_Z_ROUTER`, `ZENOH_CONFIG`, `ZENOH_CONFIG_OVERRIDE`, `ZENOH_ROUTER` and `ZENOH_LISTEN` unset. Do not combine this option with `--simulator`, `--config`, `--router`, `--connect` or `--zenoh-namespace`. Twix uses the advertised router and the active instance assigned to the selected player. Live-robot scouting is disabled for these connections.

In a running Twix built with `remote-simulator`, use **Settings → Simulator → Attach to match** from a normal unscoped session. The repository launcher still supports `./twix --simulator` for local physics. An existing simulator tab opens in place. Otherwise Twix adds the Simulator preset as another workspace. Use **Settings → Switch match** to change the address. Restoring a saved layout alone never joins or launches a match.

## Operate and inspect

- Use **Run** or **Pause** to control the shared match. Space toggles playback in the simulator pane. **Step** advances one 2 ms physics tick. **Advance** runs an exact number of ticks. Hover over the elapsed clock for the snapshot age, actual speed, limiting player, match tick, pose sample tick, scene revision and last command acknowledgement. These details are also in **Workers**.
- For a match with the built-in referee, click **Referee desk** beside the scoreboard or press **R** with the pointer over the simulator. The desk docks to the right of the field, or below it in a narrow pane. Drag the divider to resize it. Click a player number to inspect that robot, use the gavel to apply a penalty, or open **Award** for a team restart. The decision log stays in the desk. Press **R** again to close it.
- **N** issues the next referee call shown on the scoreboard. **Shift+Space** stops or resumes play while simulation time continues. An external GameController owns its clock and calls, so those matches have no built-in referee desk.
- Select a robot by clicking its mesh or badge, choosing a player in the toolbar or editing the namespace. Badges stay above each head, even when they overlap. A click selects the top badge. To reach one underneath, use the player selector or the desk. The ROS-Z panels follow that selection. Use **Parameter**, **Logs**, **Behavior Tree**, **Text**, **Plot** or **Map** as in a local session. Text discovers optional topic schemas from the active worker. If a compiled panel cannot decode a changed schema it reports the affected topic.
- Use the scroll wheel over the field to zoom. **Fly camera** or M captures the mouse. Move with WASD, descend or rise with Q/E, hold Shift for more speed and press Escape to release. The **Fit field** icon beside **Fly camera** restores automatic framing when the pane or desk changes size. A manually positioned camera stays where you put it. Camera motion stays on the laptop.
- Drag a ball along the ground plane. Click a robot's body to show its handles, then drag an axis arrow or rotation ring. Release to place the object or press Escape to cancel. A drag pauses the backend at a tick boundary. **Reset pose** returns the selected player to its slot. Outside automatic refereeing, **Add ball** and Delete on a selected ball edit the ball list.
- **F1**, **Stand** and **Walk** send button edges to the selected worker. Hold timing uses wall time. The standalone **Whistle** lasts 750 ms of simulation time.
- **Workers** shows individual states, placement, timing, command freshness, builds and recorder health. Expand **Worker details** for model hashes, the worker-local recording directory, drop counts, localization and UDP statistics. A recording path belongs to the displayed host. Recording starts and ends on the workers independently of Twix.
- **Workers → Release control** makes the simulator available to another operator. **Take control** requests the lease. Spectators can still select players and read the desk. Closing the last simulator pane releases control and leaves the match running. Reopen it with **Settings → Show simulator**. **Stop match…** asks for confirmation before ending the match and finalizing recordings.

On connection loss the viewer retries automatically. A stale snapshot disables controls. An operator reconnecting to the same match waits for the previous connection's lease to expire, then requests a new one. The controls stay disabled until the server confirms the new lease. If the server restarted or another viewer took control, use **Take control** when available. Check the current pose and run state before resuming.

## Deploy robot code

Open **Settings → Deploy robot code…** or **Workers → Deploy robot code…**
while you control a match. The deployment editor opens in the workspace.

1. Leave **All unpinned** selected to update the whole roster, or choose
   **HULKs**, **Opponents** or **Selected**. Selecting individual rows also
   switches to **Selected**. **Pin current build** keeps a whole team on its
   current binary and models for this match.
2. Leave **Current hosts** selected to retain placement. **This laptop**
   builds and runs the selected stacks from your checkout. **Compute group**
   moves them to a named group. Check the destination beside each robot.
3. Check **Server workspace** and any extra **Compute workspaces**. Sync
   deletes remote-only source files, so use dedicated directories. Expand
   **Use an existing robot package** to use an earlier build.
4. Choose **Deploy**. Playback can continue during the build. Twix shows how
   many candidates have started in `Initial` at the paused tick. The server
   switches them together, then restores playback. A fresh robot can already
   show the live referee state when you next inspect it.

Use **Cancel deployment** before the switch to retain the old players. An
ongoing build may finish. **Back to workspace** lets you watch the match
while the job continues. A successful switch clears stale inspection data
for the selected players. See the [CLI guide](../simulate/distributed/README.md#deploy-code-to-a-live-match)
for placement, startup and recovery details.

## Replace one player

1. Reserve the player's workspace slot in the match manifest if your build differs from the reference. Build the new worker in the desired checkout before pausing. The worker needs the configured parameter and model files and ONNX Runtime as described in the [simulator guide](../simulate/README.md).
2. In Twix select that player and choose **Replace…**. Check the frozen tick and the proposed upright pose. If it is obstructed, choose **Move to a vacant slot** and review the new position.
3. Run the command from **Copy command** on the host that should run the new stack. Use the freshly built executable. The replacement ID is single use. Add `--host NAME` to change the placement label. The copied command includes `--lan` for a non-loopback server.

```sh
cargo build --locked -p simulate --no-default-features --features robot,distributed --bin simulator-robot
# Use the actual address, player and ID supplied by Twix.
target/debug/simulator-robot --server sim.lan:7600 --robot /hulks/3 --replace "$REPLACEMENT_ID" --lan
```

4. Review the current and candidate fingerprints. **Commit replacement** is available after the worker is ready and the placement is clear. **Cancel replacement** retains the old assignment. After commit the new stack starts fresh and the match remains paused. Twix clears old panel data and discovers the new scope even though the namespace is unchanged.
5. Check the worker status, recordings and any new diagnostic topics. Resume explicitly. Localization may require resumed simulation.

## Verify the viewer

The remote tests include a local preset round trip through the Rust manager
in a directory without a CLI executable.

```sh
cargo test --locked -p simulator-ui
cargo test --locked -p simulator-manager -p simulator-protocol
cargo test --locked -p twix --features remote-simulator --bin twix
cargo test --locked -p egui_bevy --lib
# On a machine with a WGPU adapter, including a software Vulkan adapter
cargo test --locked -p twix --features remote-simulator --bin twix gpu_remote_match -- --ignored --nocapture
```

The layout tests open and close the docked referee desk and check that changing telemetry leaves the controls in place. The GPU test renders the remote scene, selects overlapping badges, drags objects, commits or cancels an edit and verifies camera framing after resizing. The loopback replacement test uses a viewer protocol fixture and two real ROS-Z worker contexts with the same namespace. Multi-host throughput requires a separate LAN trial.

## Repeat the desktop acceptance test

This exercise uses real workers and the [candidate fixture](../simulate/tests/distributed/build_candidate.py). It changes the behavior node's walking speed and publishes an extra motion command. Start in the repository root with the [simulator build dependencies](../simulate/README.md) available. Use a fresh output directory and an unused loopback port.

```bash
cargo build --locked -p simulate --no-default-features --features physics,distributed --bin simulator-server
cargo build --locked -p simulate --no-default-features --features robot,distributed --bin simulator-robot
cargo build --locked -p twix --features remote-simulator
python3 tools/simulate/tests/distributed/build_candidate.py

BIN="${CARGO_TARGET_DIR:-target}/debug"
RUN="$(mktemp -d)"
cat > "$RUN/match.toml" <<'TOML'
version = 1

[match]
location = "hsl_middle"
profile = "motion_behavior"
referee = "automatic"
ball = "location"
competition = "middle"
speed = 1.0
record_mcap = true

[placement]
local = ["hulks/1", "hulks/3"]

[build]
default = "reference"
"hulks/3" = "workspace"
TOML

"$BIN/simulator-server" --manifest "$RUN/match.toml" --listen 127.0.0.1:7600 --output "$RUN/sessions" &
```

Wait for the server to print its address. In the same shell, launch the two workers independently and open Twix.

```bash
for player in /hulks/1 /hulks/3; do
    "$BIN/simulator-robot" --server 127.0.0.1:7600 --robot "$player" --output "$RUN/workers" &
done
"$BIN/twix" --connect-simulator 127.0.0.1:7600 /hulks/3 &
```

1. **Advance** to tick 50. Inspect the worker process IDs and the ball position. Open a **Text** panel beside the scene and enter `behavior/workspace_command`. The reference worker has no such topic.
2. Select **Replace…** and **Copy command**. Run the copied command with the candidate executable in place of `simulator-robot`. Use the replacement ID supplied by Twix in the following command.

```bash
"$BIN/candidate-robot" --server 127.0.0.1:7600 --robot /hulks/3 --replace "$REPLACEMENT_ID" --host workspace --output "$RUN/workers" &
```

3. Confirm the candidate binary differs. The diagnostic remains absent from the active player's panel during staging. **Commit replacement**. At the same tick, verify that the panel shows a motion command without reselecting H3. Check that only H3's process ID changed.
4. Drag the ball, issue **Set** from the referee desk, **Step**, then run and pause. Select H1 and check that the diagnostic disappears, then select H3 and check that it returns. Use **Whistle**, resume and check that the referee enters Playing.
5. Close the viewer, reopen it with the same command and confirm the match can still advance. Use **Stop match…**. Inspect `$RUN/sessions/*/index.json` and the recordings under `$RUN/workers`. The two H3 recording ranges should meet at tick 50. See the [distributed test guide](../simulate/tests/distributed/README.md) for recording audits and multi-host qualification.

The Linux loopback run used a native Twix window under Xvfb with Mesa's software Vulkan adapter. The staged viewer ran without simulator data roots, motion models, MuJoCo or ONNX Runtime. H1's process, all its link poses and every ball field stayed unchanged through commit. The H3 panel displayed the new command at tick 50. The match reached Playing, then another client acquired control after the viewer closed and advanced to tick 1395. All three worker instances finalized recordings with zero sample or log drops. This run covers desktop behavior on one host. Physical GPU performance and wired multi-host timing need separate measurements.

### Check isolation, replacement and drag recovery

In a fresh session with the same manifest, advance to tick 50. Open **Logs** for H3 and confirm messages are available. In **Parameter** select `behavior_node` and refresh, then select `ball.interception.minimum_ball_velocity_towards_own_half`. Set the value to `0.68` on the worker's temporary live layer. Click H1's badge, refresh, then return to H3 and refresh. Replace H3 as above and refresh once more without changing selection. Keep the mouse down while dragging the ball and terminate the viewer. Reopen Twix and check that the ball returned to its original position, the lease is available and the match can step.

The loopback check showed H3 at 0.68 and revision 1, H1 at 0.7 and revision 0, then H3 back at 0.68 and revision 1. After replacement, H3 used a fresh worker layer at 0.7 and revision 0. Terminating Twix during a drag rolled the ball back from (2.69, 2.68) m to midfield. The surviving client acquired control and advanced to tick 60. One earlier startup attempt under concurrent release builds hit the 100 ms shared deadline at tick 42 and failed explicitly. The successful run used the same deadline.
