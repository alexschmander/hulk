import test from 'node:test';
import assert from 'node:assert/strict';
import { Thumbnails } from './src/thumbnails.ts';

const ids = (from, to) => Array.from({ length: to - from }, (_, i) => from + i);

test('visible thumbnails load first, together and only once', async (t) => {
	const requests = [];
	t.mock.method(globalThis, 'fetch', async (url, { signal }) => {
		const request = { ids: url.split('/').pop().split(',').map(Number), signal };
		requests.push(request);
		await new Promise((resolve, reject) => {
			request.answer = resolve;
			signal.addEventListener('abort', () => reject(signal.reason));
		});
		return { ok: true, json: async () => request.ids.map((id) => (id === 3 ? null : 'url' + id)) };
	});
	const settle = () => new Promise((resolve) => setTimeout(resolve));
	const thumbnails = new Thumbnails();
	thumbnails.want(ids(0, 14), ids(0, 21));
	assert.deepEqual(requests[0].ids, ids(0, 12));
	assert.deepEqual(requests[1].ids, [12, 13]);
	thumbnails.want(ids(0, 14), ids(0, 21));
	assert.equal(requests.length, 2);
	for (const request of requests) request.answer();
	await settle();
	assert.equal(thumbnails.images.get(2), 'url2');
	assert.equal(thumbnails.images.get(3), null);
	thumbnails.want(ids(0, 14), ids(0, 21));
	assert.deepEqual(requests[2].ids, ids(14, 21));

	// A shared pair keeps the last request, a jump elsewhere cancels it.
	thumbnails.want([13, 20]);
	assert.equal(requests.length, 3);
	assert.ok(!requests[2].signal.aborted);
	thumbnails.want([500]);
	assert.ok(requests[2].signal.aborted);
	await settle();
	thumbnails.want([20]);
	assert.deepEqual(requests.at(-1).ids, [20]);
	requests.at(-1).answer();
	await settle();

	// The oldest images make room, except for those on screen.
	for (let i = 0; i < 700; i++) thumbnails.images.set(1000 + i, 'url');
	thumbnails.want([20, 1699]);
	assert.equal(thumbnails.images.size, 600);
	assert.ok(thumbnails.images.has(20) && thumbnails.images.has(1699));
	assert.ok(!thumbnails.images.has(1000));
});
