import test from 'node:test';
import assert from 'node:assert/strict';
import {
	actorPoint,
	footArrow,
	toRect,
	pick,
	toEdges,
	skeleton,
	viewport
} from './src/geometry.ts';
import { readout, paint, classTable, legend } from './src/raster.ts';

test('exclusive boxes and nested selection', () => {
	const player = { bbox: [4, 8, 27, 42] };
	const ball = { bbox: [4, 8, 6, 10] };
	assert.deepEqual(toRect(player.bbox), { x: 4, y: 8, width: 23, height: 34 });
	assert.equal(pick([player, ball], [4, 8]), ball);
	assert.equal(pick([player, ball], [6, 9]), player);
	assert.equal(pick([player], [27, 10]), undefined);
});
test('OpenCV line centres become image edges', () => {
	assert.deepEqual(
		toEdges([
			[0, 0],
			[543, 447]
		]),
		[
			[0.5, 0.5],
			[543.5, 447.5]
		]
	);
});
test('actor points use the recorded optical position and per-view calibration', () => {
	const camera = {
		width: 200,
		height: 100,
		near: 0.1,
		K: [
			[80, 0, 89.5],
			[0, 60, 44.5],
			[0, 0, 1]
		]
	};
	const obj = { anchor: 'robot_ground', supervision: 'positive', camera_xyz_m: [1, -1, 2] };
	assert.deepEqual(actorPoint(camera, obj), [130, 15]);
	assert.deepEqual(actorPoint(camera, { ...obj, anchor: 'ball_center' }), [130, 15]);
	assert.deepEqual(actorPoint(camera, { ...obj, camera_xyz_m: [-9, 5, 8] }), [0, 82.5]);
	for (const xyz of [
		[0, 0, 0.1],
		[0, 0, -1],
		[3, 0, 2],
		[0, -2, 2]
	]) {
		assert.equal(actorPoint(camera, { ...obj, camera_xyz_m: xyz }), undefined);
	}
	assert.equal(actorPoint(camera, { ...obj, supervision: 'ignore' }), undefined);
	assert.equal(actorPoint(camera, { ...obj, anchor: 'post_base' }), undefined);
});
test('bones join hidden and visible joints but skip masked slots', () => {
	const points = Array.from({ length: 14 }, () => [1, 2, 2]);
	points[8][2] = 1;
	points[9][2] = 0;
	const edges = skeleton(points);
	assert.equal(edges.length, 12);
	assert.deepEqual(
		edges.filter((e) => e.includes(8)),
		[
			[2, 8],
			[8, 11]
		]
	);
	assert.ok(!edges.some((e) => e.includes(9)));
});
test('extended poses connect each ankle to its heel and toe', () => {
	const points = Array.from({ length: 18 }, () => [1, 2, 2]);
	assert.deepEqual(skeleton(points).slice(14), [
		[10, 14],
		[14, 15],
		[13, 16],
		[16, 17]
	]);
});
test('foot arrows follow the heel-to-toe direction and require both points', () => {
	const points = Array.from({ length: 18 }, () => [0, 0, 0]);
	points[14] = [25, 30, 1];
	points[15] = [5, 30, 2];
	points[17] = [20, 50, 2];
	assert.deepEqual(skeleton(points), [[14, 15]]);
	assert.deepEqual(footArrow(points[14], points[15], 1), [
		[19, 26],
		[11, 30],
		[19, 34]
	]);
	assert.equal(footArrow(points[14], points[14], 1), undefined);
});
test('cursor zoom, panning and different principal points keep the same ray', () => {
	const camera = {
		raw_from_camera: [
			[1, 0, 0],
			[0, 1, 0],
			[0, 0, 1]
		],
		width: 544,
		height: 448,
		K: [
			[200, 0, 250],
			[0, 200, 230],
			[0, 0, 1]
		]
	};
	const high = {
		raw_from_camera: [
			[1, 0, 0],
			[0, 1, 0],
			[0, 0, 1]
		],
		width: 1280,
		height: 1088,
		K: [
			[520, 0, 594],
			[0, 520, 560],
			[0, 0, 1]
		]
	};
	const fit = viewport(camera, 1088, 896, { zoom: 1 });
	const zoom = viewport(camera, 1088, 896, fit.zoom(744, 248, 2));
	assert.deepEqual(zoom.point(744, 248), fit.point(744, 248));
	const focus = zoom.pan(80, -40);
	assert.deepEqual(viewport(camera, 1088, 896, focus).point(544, 448), [302, 184]);
	const [x, y] = viewport(high, 660, 700, focus).point(330, 350);
	assert.ok(Math.abs(x - (594.5 + (302 - 250.5) * 2.6)) < 1e-8);
	assert.ok(Math.abs(y - (560.5 + (184 - 230.5) * 2.6)) < 1e-8);
});
test('different rectification rotations preserve the raw optical direction', () => {
	const low = {
		width: 100,
		height: 100,
		K: [
			[50, 0, 49.5],
			[0, 50, 49.5],
			[0, 0, 1]
		],
		raw_from_camera: [
			[0.8, 0, -0.6],
			[0, 1, 0],
			[0.6, 0, 0.8]
		]
	};
	const high = {
		...low,
		raw_from_camera: [
			[1, 0, 0],
			[0, 1, 0],
			[0, 0, 1]
		]
	};
	const focus = viewport(low, 100, 100, { zoom: 1 }).zoom(50, 50, 2);
	const large = viewport(high, 100, 100, focus);
	assert.deepEqual(large.point(50, 50), [12.5, 50]);
	const reverse = viewport(low, 100, 100, large.pan(0, 0));
	for (const value of reverse.point(50, 50)) assert.ok(Math.abs(value - 50) < 1e-8);
});
test('16-bit depth and owner links survive colouring', () => {
	const data = { segments: { 513: ['robot', 'keeper', 'jersey'], 2: ['robot', 'keeper', 'head'] } };
	const counts = new Uint32Array(65536);
	counts[513] = 2;
	counts[2] = 1;
	const raster = { map: 'segments', pixels: new Uint16Array([2, 513, 513]), counts };
	const table = classTable('segments', [], data);
	assert.deepEqual(legend(raster, table), [['robot', 3]]);
	const bytes = paint(raster, table, () => '', new Set());
	assert.notDeepEqual(bytes.slice(0, 4), bytes.slice(4, 8));
	assert.deepEqual(bytes.slice(4, 8), bytes.slice(8));
	assert.ok(paint(raster, table, () => '', new Set(['robot'])).every((x) => x === 0));
	assert.equal(readout('segments', 513, [], data), '#513 · robot · keeper · jersey');
	assert.equal(readout('depth', 12345, []), '12.345 m');
	assert.equal(readout('depth', 0, []), 'No surface');
});

test('goal outline skips the ground and cropped corners', () => {
	const points = [
		[1, 1, 2],
		[1, 0, 1],
		[2, 0, 2],
		[2, 1, 2]
	];
	assert.deepEqual(skeleton(points, true), [
		[0, 1],
		[1, 2],
		[2, 3]
	]);
	points[2] = [0, 0, 0];
	assert.deepEqual(skeleton(points, true), [[0, 1]]);
});
