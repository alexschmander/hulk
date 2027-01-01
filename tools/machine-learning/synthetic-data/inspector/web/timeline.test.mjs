import test from 'node:test';
import assert from 'node:assert/strict';
import { layout, listWidth } from './src/timeline.ts';

test('the list keeps its share within the window', () => {
	assert.equal(listWidth(1500), 360);
	assert.equal(listWidth(1500, 0.4), 600);
	assert.equal(listWidth(1000, 0.4), 400);
	assert.equal(listWidth(1500, 0.9), 750);
	assert.equal(listWidth(1500, 0.01), 140);
	assert.equal(listWidth(200, 0.5), 140);
});
test('every tile is found at its own position for any width', () => {
	for (const width of [1, 124, 264, 555, 560, 1800]) {
		const tiles = layout(1001, width, 544 / 448);
		for (const index of [0, 1, 17, 500, 1000]) {
			const y = tiles.top(index) + tiles.row / 2;
			assert.ok(tiles.at(y) <= index && index <= tiles.at(y, true));
			assert.ok(tiles.left(index) + tiles.tile <= Math.max(1, width) + 1e-6);
		}
		assert.equal(tiles.at(-50), 0);
		assert.equal(tiles.at(tiles.height * 2, true), 1000);
	}
});
