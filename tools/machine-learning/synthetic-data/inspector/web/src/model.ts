export const filters = ['split', 'venue', 'field', 'paint', 'light', 'play'] as const;
export type Filter = (typeof filters)[number];
export type Entry = Record<Filter, string> & {
	name: string;
	classes: string[][];
	marks: [string, ...Box][];
	index: number;
};
export interface Catalog {
	name: string;
	run: boolean;
	classes: string[];
	semantic: string[];
	entries: Entry[];
	sizes: string[];
	more: boolean;
	error: string;
}
export type Direction = [number, number, number];
export interface Camera {
	raw_from_camera: [Direction, Direction, Direction];
	width: number;
	height: number;
	near: number;
	K: [[number, number, number], [number, number, number], [number, number, number]];
}
export type Pixel = [number, number];
export type Joint = [number, number, number];
export type Box = [number, number, number, number];
export interface Target {
	id: string;
	class: string;
	class_id: number;
	instance_id?: number;
	pose?: string | null;
	bbox?: Box;
	anchor?: string;
	camera_xyz_m?: Direction;
	field_xyz_m?: Direction;
	range_m?: number;
	ground_range_m?: number;
	visibility?: string;
	reason?: string;
	supervision: 'positive' | 'ignore' | 'none';
}
interface Mark {
	id: string;
	class_name: string;
	supervision?: Target['supervision'];
	keypoints?: Joint[];
}
export interface Annotations {
	camera: Camera;
	objects: Target[];
	boxes: Mark[];
	landmarks: Mark[];
	instances: { instance_id: number; class: string; id: string; pixels: number }[];
	segments: Record<number, [string, string | null, string | null]>;
}
export interface Lines {
	lines: { id: string; points: Pixel[] }[];
	regions: { reason: string; polygon: Pixel[] }[];
}
export const maps = {
	image: 'RGB',
	semantic: 'Class',
	instance: 'Instance',
	segments: 'Part',
	depth: 'Depth'
};
export type MapId = keyof typeof maps;
export const overlays = {
	boxes: 'Boxes',
	ignore: 'Ignores',
	joints: 'Robot joints',
	anchors: 'Robot ground & ball centre',
	goals: 'Goal corners',
	lines: 'Field lines',
	landmarks: 'Landmarks',
	names: 'Names'
};
export type Layers = Record<keyof typeof overlays, boolean>;
export const colors = [
	'#ff9a2e',
	'#ff5fd2',
	'#ffe45c',
	'#7ccbff',
	'#ff7a6b',
	'#b49cff',
	'#4fe3e0',
	'#f7a8ff',
	'#8bff6b'
];
export const paintColor = '#78f6a4';
export function segmentColor(name: string) {
	const palette: Record<string, string> = {
		background: '#5a5468',
		invalid_lens: '#201a28',
		turf: '#2f7d4f',
		floor: '#9a7b5a',
		goal_net: '#b49cff',
		person: '#4f8ff7',
		border_object: '#9fb7c4',
		own_body: '#ffe45c',
		ball: colors[0]!,
		goal_post: colors[1]!,
		robot: colors[4]!,
		line_paint: paintColor
	};
	return palette[name] ?? '#ffffff';
}
export async function get<T>(url: string, signal: AbortSignal): Promise<T> {
	const response = await fetch(url, { signal });
	if (!response.ok) throw Error(await response.text());
	return response.json();
}
