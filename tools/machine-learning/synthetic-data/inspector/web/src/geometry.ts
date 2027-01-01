import type { Box, Camera, Direction, Joint, Pixel, Target } from './model.ts';

export const bones: [number, number][] = [
	[0, 1],
	[1, 2],
	[2, 3],
	[3, 4],
	[1, 5],
	[5, 6],
	[6, 7],
	[2, 8],
	[5, 11],
	[8, 11],
	[8, 9],
	[9, 10],
	[11, 12],
	[12, 13],
	[10, 14],
	[14, 15],
	[13, 16],
	[16, 17]
];

const frame: [number, number][] = [
	[0, 1],
	[1, 2],
	[2, 3]
];

export function skeleton(points: Joint[], goal = false) {
	return (goal ? frame : bones).filter(([a, b]) => points[a]?.[2] && points[b]?.[2]);
}

// A screen-sized chevron between the heel and toe, pointing towards the toe.
export function footArrow([x, y]: Joint, [u, v]: Joint, unit: number) {
	const length = Math.hypot(u - x, v - y);
	if (!length) return;
	const size = Math.min(4 * unit, length / 4) / length;
	const dx = (u - x) * size,
		dy = (v - y) * size;
	const midX = (x + u) / 2,
		midY = (y + v) / 2;
	return [
		[midX - dx - dy, midY - dy + dx],
		[midX + dx, midY + dy],
		[midX - dx + dy, midY - dy - dx]
	];
}

export function toRect([x, y, x1, y1]: Box) {
	return { x, y, width: x1 - x, height: y1 - y };
}

// Only polylines and K use OpenCV pixel centres. Boxes, joints and polygons
// already use edge coordinates.
export function toEdges(points: Pixel[]): Pixel[] {
	return points.map(([x, y]) => [x + 0.5, y + 0.5]);
}

// Use the recorded optical position, even for releases with older ground labels.
export function actorPoint(camera: Camera, obj: Target): Pixel | undefined {
	if (obj.supervision !== 'positive' || !obj.camera_xyz_m) return;
	if (obj.anchor !== 'robot_ground' && obj.anchor !== 'ball_center') return;
	const [x, y, z] = obj.camera_xyz_m;
	if (z <= camera.near) return;
	const [[fx, , cx], [, fy, cy]] = camera.K;
	const u = (fx * x) / z + cx + 0.5,
		v = (fy * y) / z + cy + 0.5;
	if (u >= 0 && u <= camera.width && v >= 0 && v <= camera.height) return [u, v];
}

export function pick(objects: Target[], [x, y]: Pixel) {
	let smallest = Infinity;
	let hit: Target | undefined;
	for (const object of objects) {
		if (!object.bbox) continue;
		const [l, t, r, b] = object.bbox;
		if (x >= l && x < r && y >= t && y < b && (r - l) * (b - t) < smallest) {
			hit = object;
			smallest = (r - l) * (b - t);
		}
	}
	return hit;
}

// The crops can have different rectification rotations. Keep the viewport
// centre as a direction in the common raw camera, independent of the scene.
export interface Focus {
	ray?: Direction;
	zoom: number;
}
export function viewport(camera: Camera, width: number, height: number, focus: Focus) {
	const [[fx, , cx], [, fy, cy]] = camera.K;
	const scale = Math.min(width / camera.width, height / camera.height) * focus.zoom;
	const [a, b, c] = camera.raw_from_camera;
	// The inverse of a rotation is its transpose.
	function project([u, v, w]: Direction): Pixel {
		const z = a[2] * u + b[2] * v + c[2] * w;
		return [
			cx + 0.5 + (fx * (a[0] * u + b[0] * v + c[0] * w)) / z,
			cy + 0.5 + (fy * (a[1] * u + b[1] * v + c[1] * w)) / z
		];
	}
	const [centerX, centerY] = focus.ray ? project(focus.ray) : [camera.width / 2, camera.height / 2];
	const x = width / 2 - centerX * scale;
	const y = height / 2 - centerY * scale;
	function point(u: number, v: number): Pixel {
		return [(u - x) / scale, (v - y) / scale];
	}
	function ray(u: number, v: number): Direction {
		const dx = (u - cx - 0.5) / fx,
			dy = (v - cy - 0.5) / fy;
		const dot = ([r, s, t]: Direction) => r * dx + s * dy + t;
		return [dot(a), dot(b), dot(c)];
	}
	function pan(dx: number, dy: number): Focus {
		return { ray: ray(centerX - dx / scale, centerY - dy / scale), zoom: focus.zoom };
	}
	function zoom(u: number, v: number, factor: number): Focus {
		const next = Math.min(32, Math.max(1, focus.zoom * factor));
		if (next === 1) return { zoom: 1 };
		const move = (1 - focus.zoom / next) / scale;
		return {
			zoom: next,
			ray: ray(centerX + (u - width / 2) * move, centerY + (v - height / 2) * move)
		};
	}
	return { scale, x, y, point, pan, zoom };
}
