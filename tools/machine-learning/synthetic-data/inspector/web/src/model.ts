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
