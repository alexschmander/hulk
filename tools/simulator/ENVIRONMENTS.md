# Captured surroundings

Twix can use the calibrated PLY files from the synthetic-data pipeline for
the pitch, goals and surroundings. Bevy still draws the robots, ball, labels
and interactive controls. The capture affects only the spectator viewport.
MuJoCo collisions, robot observations, camera topics and headless simulation
are unchanged.

## Try it

1. Place a venue manifest named `<location>.json` in `target/environments` at
   the repository root, or set **Recording → Environment directory** on the
   setup screen.
2. Run `./twix --simulator`, choose the matching location in **Field**, then
   open **Field** again and enable **Captured surroundings**. Leave **wgpu**
   selected for `wgpu-3dgs-viewer`. Start the match.
3. In **View**, choose the stadium, the capture with its original pitch, or
   the capture with the simulated pitch. Switching preserves match state.
   The standard stadium remains the default when captures are disabled.
4. Use **1–4** for camera presets or **M** to fly. **Reduced graphics** also
   lowers the resolution of the captured surroundings.

The simulated pitch option uses the new grass, markings, goals, moving nets
and shadows inside the capture. The turf ends at the field's border strip.
A calibrated mask hides the scanned goals while the simulated ones are
visible. This is an approximation. Gaps near the posts or at the edge of
the turf can remain where the scan lacks background detail. The wgpu
viewer supports this option. The other renderers use the original pitch.

The manifests, PLY files and calibrations are local assets. A synth venue
`manifest.json` with absolute paths can be copied directly. Relative paths
are resolved from the simulator manifest's directory. The loader checks the
calibration's SHA-256 against the PLY and allows less than 20 cm difference
in the field length and width. A venue can supply a second capture for the
negative side of a plane in field coordinates. The lab uses the inside
capture through y = −2.985 m and switches to the outer capture below that.

For the measured setup, set `VENUES` to the R4 run's
`combined/raw/544x448/venues` directory and `SYNTH` to the synthetic-data
checkout's `tools/machine-learning/synthetic-data` directory. From the
repository root, these commands create the three local manifests on Jarvis.

```sh
mkdir -p target/environments
jq '{config: (.config | {splat_path, splat_calibration, splat_exterior, lighting, overhead_height, overhead_flux} + {splat_meter_gain: 1.86})}' \
  "$VENUES/lab/manifest.json" > target/environments/default_location.json
jq '{config: (.config | {splat_path, splat_calibration} + {splat_meter_gain: 1.05})}' \
  "$VENUES/italian-open/manifest.json" > target/environments/italian_open.json
jq -n --arg ply "$HOME/gaussian/leipzig/release/Leipzig.ply" \
  --arg calibration "$SYNTH/configs/calibrations/leipzig.json" \
  '{config: {splat_path: $ply, splat_calibration: $calibration}}' \
  > target/environments/leipzig.json
```

The optional `config.splat_meter_gain` defaults to 1. The values above come
from `splat_shadows.camera_response.meter_gain` in R4 frame metadata. The Rust
renderers scale the color coefficients at load time. Nyx applies the gain
to rendered pixels. Using an unmodified R4 manifest gives a darker lab.

## Match robot lighting to the capture

Run the following offline step after preparing the manifests. Use the R4
synthetic-data Python environment. It imports the actual turf metering,
diffuse lighting and reflection functions from that checkout.

```sh
PYTHONPATH="$SYNTH" "$SYNTH/.venv/bin/python" tools/simulator/bake_lighting.py \
  target/environments/{default_location,italian_open,leipzig}.json
```

Each optional `.irradiance` file is stored next to its manifest. Twix checks
it against the primary PLY digest. Rebuild it after changing the capture,
calibration or light settings. Without it, the standard Bevy lighting remains
available. Only the Nyx backend needs Python during play.

The bake samples R4's diffuse response along six directions on a 48 × 8 × 36
grid covering the pitch and sidelines. It includes the lab's window fill,
height-dependent turf bounce and local changes in brightness. A shared
64-pixel cubemap samples the room and ceiling-strip reflections from the
centre of the pitch at 0.8 m. Bevy samples the volume as the robot moves
and applies the cubemap using the material and viewing angle. The light
intensities are tuned for Bevy's exposure. The capture mode preserves the
sRGB render target values when egui composites the robot over the venue.

On the original captured pitch the feet and ball have soft contact shadows
using the synth pipeline's 8 cm clearance falloff. They use projected
ellipses and the K1 sole dimensions. On the simulated pitch, Bevy casts
shadows from the robots, ball and goals using an overhead light.
R4 additionally uses mesh silhouettes, spatially varying reflections,
material-specific corrections and sensor processing.

## Choosing a renderer

The **Field** menu saves the renderer with the rest of the simulator
settings. All three options use the same source PLY, calibration, exterior
plane, cutaway thresholds and baked robot lighting. None requires a custom
splat shader in the simulator.

* **wgpu-3dgs-viewer** is the default. It shares the Twix GPU and caches
  the last venue texture. The robot and ball can move at the normal panel
  rate while the camera remains still.
* **bevy_gaussian_splatting** 9.0.1 adds a third-party plugin to Bevy 0.20.
  It draws in the transparent 3D pass with the simulator's camera and depth
  buffer. It can cover opaque actors with nearer splats. The plugin
  rasterizes the cloud each frame, including at a fixed pose. Its GPU radix
  sort needs 1024 invocations per workgroup. The adapter's storage limit
  determines the size of each cloud. Leipzig and the Italian Open each use
  two spatial partitions on the test GPU. They sort independently, which
  can introduce blending artifacts at the boundary. Contact shadows are
  drawn over this combined pass and can darken the feet.
* **Nyx** uses the R4 checkout's native Gaussian light field and direct
  renderer. One Python process per capture keeps the SDK alive. The bridge
  reads RGB back to the CPU, applies the exposure gain, sends RGBA through
  a pipe and uploads it to the same cached egui texture used by the viewer.
  It uses one sample per pixel without denoising. The simulator still
  draws the actors in Bevy. This omits the rest of R4's image processing.

For Nyx, set these variables in the shell that launches Twix. Use a synth
checkout with the R4 dependencies and the native Nyx SDK installed. On
Jarvis this example selects physical GPU 2 for both graphics and CUDA.

```sh
export PYTHONPATH="$SYNTH" SIMULATOR_NYX_PYTHON="$SYNTH/.venv/bin/python"
export CUDA_VISIBLE_DEVICES=GPU-f5e3f05e-3ac0-2eaa-d2a3-41fabef4e63c
export DRI_PRIME='pci-0000_81_00_0!' MESA_VK_DEVICE_SELECT_FORCE_DEFAULT_DEVICE=1
export WGPU_BACKEND=vulkan
```

Nyx loads a scene when first needed, when changing between overhead and
normal views, or when the lens or render width changes. This can take
seconds. Twix shows a loading message and requests the latest pose once
the scene is ready. The overhead copy uses temporary disk space up to the
size of the original PLY. Native resolution is 1280 × 720 for 16:9. The
worker crops and scales a 720-pixel-high render to fit other panel sizes,
increasing render width up to 2560 pixels for wide views. A failed frame
switches back to the standard pitch and shows the error.

## Viewer details and limits

[wgpu-3dgs-viewer](https://docs.rs/wgpu-3dgs-viewer/0.8.0/wgpu_3dgs_viewer/struct.Viewer.html)
loads the full cloud and handles GPU visibility, radix sorting, projection
and rasterization. It shares Twix's wgpu device. The simulator maps the
Bevy camera to the viewer and composites its texture behind the transparent
Bevy widget. A fixed camera reuses the last texture even as robots move.
The background is capped at the display resolution. Bevy can still
supersample the actors and simulated pitch on a discrete GPU.
Above 2.5 m, the viewer's selection mask hides splats above 2.3 m and raised
geometry at the near touchline.

| Location | Capture | Gaussians | Color coefficients on the test GPU |
| --- | --- | ---: | --- |
| `default_location` | Lab 3.2 inside / outer | 4,037,219 / 4,269,539 | FP16 |
| `italian_open` | Italian Open daylight | 16,231,560 | Normalized 8-bit |
| `leipzig` | Leipzig release | 13,886,884 | FP16 |

Both formats retain degree-three spherical harmonics and full-precision
covariance. The viewer switches to the compact format when the larger
buffer would exceed the adapter's storage binding limit. Startup reads
and verifies multi-GB files and allocates GPU buffers for the whole venue,
including both lab captures. Allow several GB of free RAM and VRAM.

The wgpu viewer and Nyx have separate depth buffers from the actors.
A captured post or wall cannot occlude a simulated player. Simulated
goals share the actors' depth buffer and can occlude them.
Captured lines and goals can differ slightly from the collision model.
The lab looks best near field level. High and wide
views can show blur, missing surfaces and stray splats. R4 uses Nyx with
supersampling and reconstructed turf. The live view differs in contrast,
fine detail and the appearance of actors.

## Reproduce the benchmark

Use the same GPU for each pair. The example selects Jarvis physical GPU 2
by PCI address. Adjust the selector for other machines.

```sh
# Also set the Nyx environment variables above.
export WGPU_BACKEND=vulkan SIMULATOR_GPU_PCI=0000:81:00.0
export SIMULATOR_PANEL_ONLY=1
unset SIMULATOR_REFERENCE_FRAME SIMULATOR_TURF
for location in default_location leipzig italian_open; do
    export SIMULATOR_LOCATION="$location"
    for backend in pitch wgpu bevy nyx; do
        export SIMULATOR_SCREENSHOTS="$PWD/target/comparison/$location-$backend"
        mkdir -p "$SIMULATOR_SCREENSHOTS"
        if [ "$backend" = pitch ]; then
            unset SIMULATOR_SPLAT SIMULATOR_SPLAT_RENDERER
        else
            export SIMULATOR_SPLAT="$PWD/target/environments/$location.json"
            export SIMULATOR_SPLAT_RENDERER="$backend"
        fi
        cargo test --locked -p simulator --lib benchmark_viewport -- --ignored --nocapture \
            > "$SIMULATOR_SCREENSHOTS/log" 2>&1 || exit 1
        grep ' mean ' "$SIMULATOR_SCREENSHOTS/log"
    done
done
```

Set `SIMULATOR_TURF=1` for a wgpu capture with the simulated pitch. Leave
it unset for the standard stadium or original capture. The wgpu panel test
also cycles all three venues at a fixed camera pose before the robot view.
The switch frames are excluded from the timings.

Set `SIMULATOR_SCREENSHOTS` to an existing absolute directory to save each
final frame. For a wgpu-only R4 view, also set `SIMULATOR_REFERENCE_FRAME`
to a frame JSON such as `$VENUES/lab/frames/small_000000.json` for the
captured run. Compare `reference.png` with the corresponding R4 RGB image.
The reference uses the frame's rectified camera matrix, intrinsics and output
size. It renders just the venue before the timed sections.

The test renders the simulator panel and egui offscreen at 1280 × 720 with
one K1, automatic referee, the default profile and MCAP disabled. It waits
for GPU completion each frame. Each scenario warms up for 40 frames and
measures 240. Overview, fixed pitch view and moving camera use a paused
simulation. Live repeats the moving path with physics running and checks
that simulation time advances. Timings exclude loading, PNG readback,
presentation, frame pacing and the rest of the Twix window.

The `robot` view looks at the K1 on the starting sideline. Unset
`SIMULATOR_PANEL_ONLY` for the wgpu-only `capture` case. It renders
only the background with the moving camera. It waits for the
GPU and leaves the texture on the GPU. Compare that case with the direct
Nyx probe below using the same Lab 3.2 inside PLY. For unadjusted colors,
set `SIMULATOR_SPLAT="$VENUES/lab/manifest.json"` in the Rust test.

```sh
export CUDA_VISIBLE_DEVICES=GPU-f5e3f05e-3ac0-2eaa-d2a3-41fabef4e63c
PYTHONPATH="$SYNTH" "$SYNTH/.venv/bin/python" tools/simulator/benchmark_nyx.py \
  "$VENUES/lab/manifest.json" "$PWD/target/nyx-compare"
```

The Nyx probe uses the synthetic-data checkout's direct renderer, one
sample per pixel and no denoising. It includes CPU readback. Both probes
use the same 45-degree vertical field of view, resolution, camera poses
and warmup. They exclude UI, robots, physics and startup. The Nyx numbers
exclude any cost to upload or share the result with Twix.

## Simulated pitch on the rebased simulator

Measured on top of `feat/local-slop-sim` at `e7d4f440d`, with the new
stadium, broadcast HUD and full graphics. Each row is one offscreen run
on physical GPU 2 on Jarvis (RTX 3090, Vulkan). The first three runs use
`default_location` for the same field dimensions. All captures use
`wgpu-3dgs-viewer` and baked lighting. Live flight includes a running K1
simulation and a moving camera. Frame times are in milliseconds. Startup
and display refresh limits are excluded.

| Surroundings | Pitch | Fixed camera p50 | Live flight p50 | Live flight p95 | Live FPS |
| --- | --- | ---: | ---: | ---: | ---: |
| Stadium | Simulated | 2.83 | 2.96 | 3.23 | 334.3 |
| Lab 3.2 | Captured | 1.97 | 11.02 | 12.81 | 89.1 |
| Lab 3.2 | Simulated | 2.87 | 11.17 | 11.61 | 92.8 |
| Leipzig | Simulated | 2.77 | 23.49 | 24.24 | 44.0 |
| Italian Open | Simulated | 3.76 | 35.52 | 38.26 | 29.4 |

The viewer reuses a cached background at a fixed camera pose. Moving the
camera requires rendering the splats again. The overhead view can reveal
missing scan coverage, especially beyond the Italian Open fences.

## Previous renderer comparison on Jarvis

These results predate the stadium, new turf, supersampling and broadcast
HUD. They describe the earlier viewport and are retained for comparison.

One sequential run per venue and backend on a single RTX 3090, physical
GPU 2, Vulkan, optimized workspace test profile. The pitch baseline used
the previous simulator with captures disabled. Every captured run uses its baked
lighting. The table shows milliseconds per frame, except for FPS, which
is the reciprocal of mean frame time. Host load varied between runs.
Small differences in cached views are within that variation.

| Venue | Renderer | Fixed p50 | Paused flight p50 | Live flight p50 | Live flight p95 | Live FPS |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Lab 3.2 | Pitch | 1.75 | 1.83 | 2.15 | 2.80 | 449.1 |
| Lab 3.2 | wgpu viewer | 1.44 | 10.25 | 10.46 | 11.01 | 98.3 |
| Lab 3.2 | Nyx | 1.90 | 18.66 | 19.02 | 20.21 | 53.1 |
| Lab 3.2 | Bevy plugin | 29.51 | 28.24 | 28.22 | 29.48 | 35.4 |
| Leipzig | Pitch | 1.35 | 1.37 | 1.90 | 2.15 | 530.7 |
| Leipzig | wgpu viewer | 1.45 | 23.58 | 22.27 | 26.08 | 44.6 |
| Leipzig | Nyx | 1.53 | 27.61 | 26.85 | 29.02 | 37.8 |
| Leipzig | Bevy plugin | 46.79 | 46.22 | 46.63 | 47.38 | 21.5 |
| Italian Open | Pitch | 1.58 | 1.69 | 1.89 | 2.13 | 525.3 |
| Italian Open | wgpu viewer | 1.33 | 33.46 | 32.78 | 36.54 | 31.4 |
| Italian Open | Nyx | 1.75 | 34.24 | 33.70 | 36.31 | 30.1 |
| Italian Open | Bevy plugin | 53.42 | 53.37 | 52.97 | 54.39 | 18.9 |

For live flight, only the wgpu viewer in Lab 3.2 met the 16.7 ms p95
budget for 60 FPS among the captured runs. Both the viewer and Nyx
reuse the background while the camera is fixed. The Bevy plugin trades
that reuse for depth testing against actors.

Nyx took 22.4, 43.9 and 55.1 seconds to reach the first overhead frame in
Lab 3.2, Leipzig and the Italian Open respectively, measured from simulator
preparation after wgpu device creation. Switching to pitch level can
require another scene load. The benchmark excludes these loading frames
and checks that no scene reload occurs during a timed camera path.

The matched background-only Lab 3.2 probes with unadjusted colors measured
8.13 ms p50 and 8.71 ms p95 with wgpu-3dgs-viewer, and 8.05 ms p50 and
8.93 ms p95 with Nyx. Those figures alone miss the cost of the Twix
integration. They also exclude Bevy actors and physics.

In the overhead lab view, Nyx retained dark goal netting more clearly.
The Bevy plugin showed more grain on the turf. The same K1 model and
lighting are used with all three captures. The screenshots are useful
for comparing renderers but do not establish equivalence to the processed
R4 images.
