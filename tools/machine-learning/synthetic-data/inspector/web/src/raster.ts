/** Decode and colour the dense label maps. Pixels keep their exported value. */
import type { Annotations, MapId } from './model.ts';

type Rgb = [number, number, number];
export interface Raster {
	map: MapId;
	pixels: Uint16Array;
	/** Pixel count of every value, for the legend. */
	counts: Uint32Array;
}

export async function loadRaster(
	map: MapId,
	url: string,
	size: number,
	signal: AbortSignal
): Promise<Raster> {
	const response = await fetch(url, { signal });
	if (!response.ok) throw Error(await response.text());
	const pixels = new Uint16Array(await response.arrayBuffer());
	if (pixels.length !== size) throw Error('Wrong raster size');
	const counts = new Uint32Array(1 << 16);
	for (const value of pixels) counts[value]!++;
	return { map, pixels, counts };
}

/** The segment class behind each value. Instance zero covers all surfaces
 * and background, which have no class of their own in that map. */
export function classTable(map: MapId, semantic: string[], data?: Annotations): string[] {
	const table: string[] = [];
	if (map === 'semantic') return semantic;
	if (map === 'instance')
		for (const { instance_id, class: name } of data?.instances ?? []) table[instance_id] = name;
	if (map === 'segments')
		for (const [value, [name]] of Object.entries(data?.segments ?? {}))
			table[Number(value)] = name ?? 'background';
	return table;
}

export function legend({ counts }: Raster, classes: string[]) {
	const totals = new Map<string, number>();
	classes.forEach((name, value) => {
		if (counts[value]) totals.set(name, (totals.get(name) ?? 0) + counts[value]!);
	});
	return [...totals].sort((a, b) => b[1] - a[1]);
}

// Viridis, near is bright. A fixed logarithmic scale keeps frames comparable.
const viridis = [
	'#fde725',
	'#b5de2b',
	'#6ece58',
	'#35b779',
	'#1f9e89',
	'#26828e',
	'#31688e'
].concat(['#3e4989', '#482878', '#440154']);
export const depthRange = [250, 40_000] as const;
export const depthGradient = `linear-gradient(to right, ${viridis.join(', ')})`;
/** Position of a depth on the colour scale, from 0 to 1. */
export function depthPosition(millimetres: number) {
	const t = Math.log(millimetres / depthRange[0]) / Math.log(depthRange[1] / depthRange[0]);
	return Math.max(0, Math.min(1, t));
}

function parse(hex: string): Rgb {
	const value = parseInt(hex.slice(1), 16);
	return [value >> 16, (value >> 8) & 255, value & 255];
}
/** Neighbouring IDs land far apart on the hue circle. */
function distinct(id: number): Rgb {
	const hue = (id * 137.508) % 360;
	const light = [0.55, 0.7, 0.42][id % 3]!;
	const chroma = 0.75 * Math.min(light, 1 - light);
	return [0, 8, 4].map((n) => {
		const k = (n + hue / 30) % 12;
		return Math.round(255 * (light - chroma * Math.max(-1, Math.min(k - 3, 9 - k, 1))));
	}) as Rgb;
}
const stops = viridis.map(parse);
function depthColor(value: number): Rgb {
	const at = depthPosition(value) * (stops.length - 1);
	const i = Math.min(stops.length - 2, Math.floor(at));
	return stops[i]!.map((c, k) => Math.round(c + (stops[i + 1]![k]! - c) * (at - i))) as Rgb;
}

/** RGBA pixels. Hidden classes and values without a class stay transparent. */
export function paint(
	{ map, pixels, counts }: Raster,
	classes: string[],
	colorOf: (name: string) => string,
	hidden: ReadonlySet<string>
): Uint8ClampedArray<ArrayBuffer> {
	const bytes = new Uint8ClampedArray(pixels.length * 4);
	const words = new Uint32Array(bytes.buffer);
	const lut = new Uint32Array(1 << 16);
	const entry = new Uint8ClampedArray(lut.buffer);
	counts.forEach((count, value) => {
		if (!count) return;
		let color: Rgb;
		if (map === 'depth') color = value ? depthColor(value) : [0, 0, 0];
		else {
			const name = classes[value];
			if (name === undefined || hidden.has(name)) return;
			color = map === 'semantic' ? parse(colorOf(name)) : distinct(value);
		}
		entry.set([...color, 255], value * 4);
	});
	for (let i = 0; i < pixels.length; i++) words[i] = lut[pixels[i]!]!;
	return bytes;
}

/** What the pixel under the pointer says. */
export function readout(map: MapId, value: number, semantic: string[], data?: Annotations): string {
	if (map === 'depth') return value ? (value / 1000).toFixed(3) + ' m' : 'No surface';
	const parts =
		map === 'semantic'
			? [semantic[value]]
			: map === 'segments'
				? (data?.segments[value] ?? [])
				: value
					? (data?.instances ?? [])
							.filter((i) => i.instance_id === value)
							.flatMap((i) => [i.class, i.id, i.pixels + ' px'])
					: ['no instance'];
	return ['#' + value, ...parts.filter(Boolean)].join(' · ');
}
