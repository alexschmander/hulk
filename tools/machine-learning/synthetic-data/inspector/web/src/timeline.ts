// The list keeps its share of the window, so a chosen width survives a resize.
export const minimum = 140;
const gap = 5;

export function limits(space: number) {
	return { min: minimum, max: Math.max(minimum, Math.floor(space / 2)) };
}

export function listWidth(space: number, share?: number) {
	const { min, max } = limits(space);
	const width = share ? share * space : Math.min(416, Math.max(280, space * 0.24));
	return Math.round(Math.min(max, Math.max(min, width)));
}

/** Equal tiles in rows, addressed by index or by scroll position. */
export function layout(total: number, width: number, aspect: number) {
	const columns = Math.max(1, Math.floor((width + gap) / (width < 560 ? 104 : 192)));
	const tile = Math.max(1, (width + gap) / columns - gap);
	const row = tile / aspect + gap;
	return {
		tile,
		row,
		height: Math.ceil(total / columns) * row,
		top: (index: number) => Math.floor(index / columns) * row,
		left: (index: number) => (index % columns) * (tile + gap),
		/** The first tile of the row at a height, or its last one. */
		at(y: number, last = false) {
			const start = Math.max(0, Math.floor(y / row)) * columns;
			return Math.max(0, Math.min(total - 1, last ? start + columns - 1 : start));
		}
	};
}
