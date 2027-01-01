# Building RoboCup masters

Run these commands from `synthetic-data` after the [CPU setup](SETUP.md).
The [manifest](../assets/manifest.tsv) gives the path, credit, checksum and
measurements for each model in `tools/models/robocup`. Rebuild into a separate
directory so the checked-in model stays available for comparison.

## Build one or all

Use a manifest ID. Each model gets its own Blender process, with no display
or GPU required. These examples write a prop and a football.

```sh
.venv/bin/python -m robocup_synth.blender board_0
.venv/bin/python -m robocup_synth.blender classic
```

For people, fetch the [MakeHuman inputs](../CREDITS.md#people) once. Run the
last command to rebuild all 162 models and the matching landmarks. It includes
the cloth simulations and can take hours.

```sh
.venv/bin/python -m robocup_synth.blender.people_sources build/body
export MAKEHUMAN_DATA="$PWD/build/body"
.venv/bin/python -m robocup_synth.blender all
```

The default review directory is `build/assets`. Use `--output DIR` to change it.
Each kind has its own folder. Each compressed `.blend` has a sibling JSON file
with measurements. People also have pose records. Run the `landmarks` target
after updating the full set of people in the same directory.

- Scenes use metres and Z up. Balls have radius one for scaling at placement.
  Bibs use the robot trunk's local frame. The two imported footballs use
  the packed masters by default. To repeat normalization, pass `--source`
  with the original dLeom ZIP or the Poly Haven 2K `football.gltf` with its
  dependencies beside it. See [credits](../CREDITS.md#footballs-and-environments).
- Select a collection for a pose and detail level, shoe detail or goal drape.
  Keep `pose.detail.part` object names and both levels of each fitted pose.
  Shipped people, drapes and bibs retain the fitted meshes. Fresh simulations
  can change folds, triangulation, limb clearance and support points.
- The converter bakes procedural inputs onto the first UV layer at
  `bake_size`. Keep the artwork UV layer for printed surfaces. Keep lighting
  and ambient occlusion out of base colour. Preserve `export_name` where set.
- The four turf targets produce texture archives individually. HDR panoramas
  and numerical tables remain separate assets.

## Check the builders

With the MakeHuman inputs above, run the Blender tests alongside the
[CPU checks](SETUP.md#cpu-checks).

```sh
../../models/.venv/bin/python -m pytest tests/test_blender*.py
```

## Publish a reviewed change

1. Inspect the packed file and compare its converted mesh, materials, UVs,
   bounds and triangle count with the current model. Check cloth clearance,
   poses and landmarks together. Use the [shared converter](../../../models/README.md#robocup-models)
   on the new file before replacing the original.
2. Copy the approved file to the same kind and ID under the repository's
   `tools/models/robocup`. For example, copy `build/assets/props/board_0.blend`
   to `tools/models/robocup/props/board_0.blend`. Track it with Git LFS.
3. Run `sha256sum build/assets/props/board_0.blend`. Update the
   `assets/manifest.tsv` row with the relative file path, SHA-256, credit key
   and measurements from the sibling JSON, keeping the ID and kind. Include
   the corresponding [credits](../CREDITS.md) and any changed landmarks and
   their checksum. Keep review outputs out of Git.
