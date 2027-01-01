import { SvelteMap } from 'svelte/reactivity';
import { get } from './model.ts';

const batch = 12;
const limit = 600;

/** Several thumbnails share a request, which matters on a slow connection. */
export class Thumbnails {
	/** A data URL for each pair, or null if its image is unreadable. */
	readonly images = new SvelteMap<number, string | null>();
	#active = new Map<AbortController, number[]>();

	/** Load the visible pairs, then their neighbours. Drop obsolete requests. */
	want(visible: number[], nearby: number[] = []) {
		const wanted = new Set([...visible, ...nearby]);
		for (const [controller, ids] of this.#active) {
			if (ids.some((id) => wanted.has(id))) continue;
			controller.abort();
			this.#active.delete(controller);
		}
		const pending = new Set([...this.#active.values()].flat());
		const ready = visible.every((id) => this.images.has(id));
		const missing = (ready ? nearby : visible).filter(
			(id) => !this.images.has(id) && !pending.has(id)
		);
		for (let i = 0; i < missing.length; i += batch) this.#load(missing.slice(i, i + batch));
		for (const id of this.images.keys()) {
			if (this.images.size <= limit) break;
			if (!wanted.has(id)) this.images.delete(id);
		}
	}

	async #load(ids: number[]) {
		const controller = new AbortController();
		this.#active.set(controller, ids);
		try {
			const images = await get<(string | null)[]>('/api/thumbs/' + ids, controller.signal);
			ids.forEach((id, i) => this.images.set(id, images[i] ?? null));
		} catch {
			// Cancelled, or the server is gone. The next scroll asks again.
		} finally {
			this.#active.delete(controller);
		}
	}

	stop() {
		this.want([]);
	}
}
