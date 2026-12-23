# Local K1 simulator

Run HULK motion and behavior against MuJoCo, inspect each robot in Twix and play
matches with the HSL GameController. All players run on this computer.

## Run

Fetch the Git LFS assets, including the K1 meshes and the ONNX models under
`etc/neural_networks`. From the repository root, run

```sh
./twix --simulator
```

1. Open the **Simulator** preset if you have a saved workspace.
2. Click a slot on the pitch to field the players up to that number, one to five
   HULKs and up to five opponents. The bar below sets the referee, field, ball,
   [profile](PROFILES.md) and recording. Select **Automatic referee** under
   **Referee** for a self-contained match.
3. Press **Start match**. Players warm up on the sidelines through Damping,
   Prepare and Initial. The automatic referee sends Ready while the match clock
   is paused. With an external GameController, players wait for its packets.
   Press the round **Run** button to advance the match.
4. Click a player in the scene or in the line-ups at the sides, or select its
   namespace, such as `/hulks/1` or `/opponents/2`. The body controls, gamepad
   and other Twix panels follow the selection. **+** below a line-up starts
   another player without resetting the match.

The launcher enables the optional Cargo feature and starts Twix with a private
loopback router. Each player has its own ROS-Z context and Zenoh scope, including
the Booster SDK topics. Ordinary `./twix` uses its usual robot connections and
builds without MuJoCo. Simulator mode ignores the live Zenoh configuration and
rejects `--connect`. Loading a layout alone does not start any players.

The first build needs network access to fetch dependencies. On supported hosts,
`mujoco-rs` downloads MuJoCo 3.9.0 if it cannot find an installation. The launcher
uses the user cache and direct Cargo builds default to `target/mujoco`. Set
`MUJOCO_DOWNLOAD_DIR` to an absolute directory to share the cache. Use the
development shell's ONNX Runtime or let the build download one. Override robot
parameters and model paths under **Recording** on the setup screen.

For Gaussian captures of the lab, Leipzig and Italian Open, enable
[Captured surroundings](ENVIRONMENTS.md) in **Field**. With wgpu selected,
**View** switches between the stadium, the original capture and the
simulated pitch inside the captured venue.

## Controls

| Control | Effect |
| --- | --- |
| Space | Pause or resume physics, robots and the automatic match clock while the simulator panel has focus or the pointer is over it |
| Shift+Space | Stop or resume play while physics continues |
| R / N | Toggle the referee sheet / request the next match step |
| F1 | Enter Damping |
| Stand | Tap for Prepare or hold for one second and release for Initial |
| Walk | Hold for one second and release to enter Playing from Initial |
| 1 / 2 / 3 / 4 | View from the stands, from above, from behind the selected player's goal, or following the selected player |
| Drag, Shift+drag, scroll | Orbit, move and zoom the camera |
| M / Esc | Capture or release the fly camera |
| W/A/S/D, Q/E, Shift | Fly, descend or ascend, and move faster |
| Reset | Return the selected player to its spawn slot and restart it through Damping, Prepare and Initial. It rejoins the current match state. If paused, press **Run** to finish the restart. |

Use shortcuts over the scene with the camera released. Drag a ball or use the
selected robot's translation and rotation handles. Dragging pauses the
simulation and restores the previous mode on release. Delete removes a selected
ball. Stop and restart the simulator to clear a latched emergency stop.

## Automatic referee

The upstream [GameController](https://github.com/RoboCup-HumanoidSoccerLeague/GameController)
owns rule decisions, timers, scores and game packets. The simulator feeds it
poses and ball contacts, applies placements and whistles, and waits for robots
to acknowledge penalties before moving them. Automatic matches use private UDP
ports. Team 24 plays team 5. HULKs initially defend negative x and the teams
switch ends at halftime. Each robot restarts through Damping, Prepare and
Initial to reset localization. If you skip halftime while paused, press **Run**
to finish the resets before the second kickoff.

The referee judges the first ball in the scene. Moving it manually starts a new
scenario and clears the preceding restart and touch history. A restart waits
for physical placement. Defenders get time to retreat from free kicks. A valid
kick that clearly moves the ball releases positioning restrictions. The sheet
can override calls or disable automatic judgments. The true match state and the
delayed packets seen by the robots can differ.

**External GameController** listens for HSL packets on UDP 3838 and sends
returns to port 3939. Use **Add ball** and **Whistle** to manage the scene.
An external controller keeps its own clock during a pause or speed change.

## Scene

The ranks, grass and cloth of the nets only affect the picture. The ranks fit
around every field size. Their roof disappears where it is seen from outside. In
physics, soft panels behind the goal line catch the ball, so shots stay in the goal.
Robots and camera rays pass through these panels. The wall with the signs stops
balls and robots. Both also work in headless runs. A ball that flies over the
wall is not stopped by the ranks.

**Reduced graphics** in the **View** menu helps weak graphics cards. It renders at a
lower resolution with half the crowd, flat grass and simpler shadows. It applies
right away, also during a match, and Twix remembers it. It starts switched on
unless the computer has a dedicated graphics card. The robots themselves need the
processor, so with a slow one, field fewer players.

The robots are light copies of the K1 in [tools/models](../models/README.md#simulator-model)
([BSD 3-Clause](../models/licenses/booster.txt)). Collisions still use the
manufacturer's meshes in `tools/machine-learning/konerl`.
The [crowd](../models/README.md#stadium-crowd) comes from the same tools and
celebrates its team's goals.
The ball is an unchanged copy of the
[FIFA TRIONDA Ball World Cup 2026](https://sketchfab.com/3d-models/fifa-trionda-ball-world-cup-2026-4c577717c59f44a882c48c5d8b5e41f8)
by About PES ([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)).

The interface has its own look in [theme.rs](src/theme.rs), independent of Twix.
It uses the fonts Barlow and Barlow Condensed under the
[SIL Open Font License](assets/fonts/OFL.txt).

## Headless runs

Run a fixed duration with the same physics worker, automatic referee and robot
nodes, without opening a window or connecting a gamepad.

```sh
cargo run --locked -p simulator -- --seconds 60 --robots 2 --opponents 2 --profile localization --record
```

The other preset names are `motion_behavior` (default), `filtering` and
`body_state_odometry`. Use `--location` to select a field. The command prints
the session directory after finalizing recordings.

## Parameters and recording

Layers load in order from the base parameters, [simulator defaults](parameters),
the selected location and temporary per-player overrides. Physics and all robots
share the field dimensions. Restart to change the field or profile. Inspect
`ground_truth/` topics alongside the production outputs described in
[Profiles](PROFILES.md). Camera detections are synthetic.

Sessions go to `logs/simulator/` or `SIMULATOR_RECORDING_ROOT`. Each player has
a parameter snapshot, identity and `finished.json` with errors and drop counts.
**Record MCAP** writes a single `recording.mcap` per player. Switch it off
to reduce CPU and disk use. The CLI records only with `--record`.

[Recording parameters](parameters/simulator_recording.json5) control topic filters
and queue capacity. A full queue drops samples without blocking the robot.
The recorder retains the local schema registries while draining queued samples.
External publishers must remain reachable for initial schema discovery. MCAP
log time follows the simulation clock and publish time preserves the source
timestamp. Topic replay does not restore the physics world.

## Verify

```sh
cargo test --locked -p simulator --lib
cargo test --locked -p twix --bin twix
cargo test --locked -p twix --features simulator --bin twix
```

With the motion models available and the GameController ports free, run the
following tests individually. They exercise all eight estimator combinations,
3D localization, physical penalty handling, halftime and dynamic team additions.

```sh
cargo test --locked -p simulator --lib startup_pause_resume -- --ignored
cargo test --locked -p simulator --lib localization_acquisition -- --ignored
cargo test --locked -p simulator --lib automatic_referee_robot -- --ignored
cargo test --locked -p simulator --lib five_players_dynamic -- --ignored
```

For the external controller round trip on Linux, run
`tools/simulator/tests/hsl/roundtrip.sh /path/to/GameController` with a checkout
of the revision pinned in [Cargo.toml](Cargo.toml). The test uses a private
network namespace and requires user namespaces, iproute2, Python 3 and the
controller's build dependencies.
