# RoboCup inspector

From `tools/machine-learning/synthetic-data` with uv and Node 22.12+
(tested with Node 22.23 and npm 10), build once and open a run or release.

```sh
(cd inspector/web && npm ci && npm run build)
uv run --script inspector/serve.py generated/paired
```

Open <http://127.0.0.1:8765>. Use `--port` to change the port. Pass the
parent of `frames/` for a run or the parent of both size directories for a
schema-2 release. Reload to pick up newly published pairs. The counter shows
an ellipsis while more pairs are being indexed. Thumbnails are prepared in
memory meanwhile, about 14 KB per pair. No files are written to the dataset. Run views derive training targets in memory with the generator.

- Filter by split, venue, field size, paint, light severity, play or a
  positive class in either view. Click a thumbnail or use Left, Right,
  Home and End. The grid button opens all thumbnails.
- Drag the divider beside the timeline to resize it, up to half the window.
  Double-click it to reset. The browser remembers the width. Drag the rail
  next to it to skim the dataset. The blue tick marks the open pair.
  Thumbnails show the positive boxes of the small view and follow **H**,
  the Boxes layer and the class switches.
- **R** switches resolution or the active view in a pair. **P** toggles the
  side-by-side comparison. The small view opens by default. Click a view to
  inspect its objects and record. Scroll to zoom, drag to pan, double-click
  or press **F** to fit. Zoom and pan follow the same camera ray across
  crops. **H** hides or restores overlays.
- The full screen button leaves only the images and the top bar, whose
  buttons bring back the thumbnails or the inspector. **Esc** leaves it.
- **Layers** draws detection boxes, poses, field lines and landmark anchors.
  Foot arrows point from heel to toe on 18-point robots. Older 14-point
  poses end at the ankles. Select a Goal or enable Names to number its
  corners in pitch order (left base, left top, right top, right base).
  GoalPost is a separate class. Filled joints and corners are visible (2),
  hollow ones hidden or uncertain (1) and masked points (0) are omitted.
  Solid crosses mark the recorded robot ground points and ball centres
  without an occlusion test.
- Dashed, hatched boxes show each view’s ignores. Hover, select or enable
  Names for reasons. The viewer reads the decisions behind the YOLO rows
  from the object targets and manifest, including goal pose ignores.
  The class filter matches positives only.
- Class groups pixels by category, Instance by owner and Part by raw
  segment ID. Hover for IDs and links. Depth shows optical Z in metres,
  with zero treated as no surface. The colour scale spans 0.25 to 40 m.
- Click a box or open **Objects** to inspect owners, visibility, pose IDs
  and decisions. **Scene** shows the selected record or manifest row.

Run `uv run --locked --with msgspec pytest inspector` for the HTTP tests.
In `inspector/web` run `npm run lint && npm run check && npm test`.

The timeline, palette, typography and pose marks adapt
[HULKs/Labello](https://github.com/HULKs/labello/tree/ee53d5ddfc1aea865893df1285a43fc48bb806b1/apps/labello-web)
under [GPLv3](../../../../COPYING). The bundled Atkinson Hyperlegible
Next and Mono fonts by the Atkinson Hyperlegible project authors come from
[Fontsource](https://fontsource.org/) under the SIL Open Font License 1.1.
[Lucide](https://lucide.dev/license) supplies the icons under the ISC
and MIT licences.
