<script lang="ts">
	import { onDestroy, untrack } from 'svelte';
	import { colors, type Catalog, type Entry } from './model.ts';
	import { Thumbnails } from './thumbnails.ts';
	import { layout, limits, listWidth } from './timeline.ts';
	let {
		catalog,
		frames,
		position,
		open,
		grid,
		boxes,
		hidden
	}: {
		catalog: Catalog;
		frames: Entry[];
		position: number;
		open: (i: number) => void;
		grid: boolean;
		boxes: boolean;
		hidden: Set<string>;
	} = $props();
	const key = 'robocup-inspector.timeline';
	const id = $props.id();
	const pad = 8;
	let space = $state(window.innerWidth);
	let share = $state(Number(localStorage.getItem(key)) || undefined);
	let rail: HTMLDivElement;
	let width = $state(0),
		height = $state(0),
		scroll = $state(0);
	const ready = $derived(height > 0);
	const list = $derived(listWidth(space, share));
	const [w = 1, h = 1] = $derived(catalog.sizes[0]!.split('x').map(Number));
	const tiles = $derived(layout(frames.length, width - 2 * pad, w / h));
	const reach = $derived(Math.max(1, tiles.height + 2 * pad - height));
	const start = $derived(tiles.at(scroll - height));
	const end = $derived(tiles.at(scroll + 2 * height, true) + 1);
	const first = $derived(tiles.at(scroll - pad + tiles.row / 2));
	const last = $derived(tiles.at(scroll + height - pad - tiles.row / 2, true));
	const range = $derived(`${first + 1}–${last + 1} / ${frames.length}`);

	const thumbnails = new Thumbnails();
	// Load the first jump at once. During a long drag, wait for the pointer to
	// rest instead of loading every image on the way.
	let settling = $state(false);
	let timer: ReturnType<typeof setTimeout> | undefined;
	onDestroy(() => {
		clearTimeout(timer);
		thumbnails.stop();
	});
	$effect(() => {
		if (!ready || settling) return;
		const from = tiles.at(scroll - pad);
		const to = tiles.at(scroll + height - pad, true) + 1;
		const visible = frames.slice(from, to).map((f) => f.index);
		const nearby = frames.slice(start, end).map((f) => f.index);
		// Runs again as visible images arrive, to go on with the others.
		visible.every((id) => thumbnails.images.has(id));
		untrack(() => thumbnails.want(visible, nearby));
	});
	// A new width reflows the rows. Hold the selected tile where it is, or the
	// first visible one while browsing elsewhere.
	let held = { index: 0, y: 0 };
	function onscroll() {
		if (timer || Math.abs(rail.scrollTop - scroll) > height) {
			settling = timer !== undefined;
			clearTimeout(timer);
			timer = setTimeout(() => {
				timer = undefined;
				settling = false;
			}, 40);
		}
		scroll = rail.scrollTop;
		const index = position >= first && position <= last ? position : first;
		held = { index, y: tiles.top(index) - scroll };
	}
	const tile = $derived(tiles.tile);
	$effect(() => {
		if (tile) untrack(() => (rail.scrollTop = tiles.top(held.index) - held.y));
	});
	// Reveal a new selection, but stay put while more pairs are being indexed.
	const selected = $derived(frames[position]?.index);
	$effect(() => {
		const index = position;
		if (!ready || selected === undefined) return;
		untrack(() => {
			const top = tiles.top(index) + pad;
			if (top < rail.scrollTop || top + tiles.row > rail.scrollTop + height)
				rail.scrollTop = top - (height - tiles.row) / 2;
			held = { index, y: tiles.top(index) - rail.scrollTop };
		});
	});

	function resize(next?: number) {
		share = next && listWidth(space, next / space) / space;
		if (share) localStorage.setItem(key, share.toFixed(4));
		else localStorage.removeItem(key);
	}
	function seek(e: PointerEvent & { currentTarget: HTMLElement }) {
		const box = e.currentTarget.getBoundingClientRect();
		const part = (e.clientY - box.top - 20) / (box.height - 40);
		rail.scrollTop = Math.min(1, Math.max(0, part)) * reach;
	}
	// Dragging follows the pointer outside the handle, and leaves the keyboard
	// focus alone so that the arrow keys still step through the images.
	function drag(move: (e: PointerEvent & { currentTarget: HTMLElement }) => void, now = false) {
		return {
			onmousedown: (e: MouseEvent) => e.preventDefault(),
			onpointerdown: (e: PointerEvent & { currentTarget: HTMLElement }) => {
				if (e.button) return;
				e.currentTarget.setPointerCapture(e.pointerId);
				if (now) move(e);
			},
			onpointermove: (e: PointerEvent & { currentTarget: HTMLElement }) => {
				if (e.currentTarget.hasPointerCapture(e.pointerId)) move(e);
			}
		};
	}
	function press(e: KeyboardEvent, commands: Record<string, () => void>) {
		const command = commands[e.key];
		if (!command) return;
		e.preventDefault();
		command();
	}
	const outline = ([, x, y, x1, y1]: Entry['marks'][number]) => `M${x} ${y}H${x1}V${y1}H${x}Z`;
	const by = (step: number) => () => (rail.scrollTop += step);
</script>

<svelte:window bind:innerWidth={space} />
<div class="timeline" class:grid {id} style:width={grid ? undefined : list + 'px'}>
	<div class="rail" bind:this={rail} bind:clientWidth={width} bind:clientHeight={height} {onscroll}>
		<div style:height={tiles.height + 'px'} style:margin={pad + 'px'}>
			{#each frames.slice(start, end) as frame, i (frame.index)}
				{@const index = start + i}
				{@const src = thumbnails.images.get(frame.index)}
				<button
					style:width={tiles.tile + 'px'}
					style:height={(tiles.tile * h) / w + 'px'}
					style:top={tiles.top(index) + 'px'}
					style:left={tiles.left(index) + 'px'}
					title="{index + 1}. {frame.name}"
					aria-label={frame.name}
					aria-current={position === index}
					onclick={() => open(index)}
				>
					{#if src}<img alt="" {src} draggable="false" />{/if}
					{#if src === null}Unreadable{/if}
					{#if boxes}
						{@const marks = frame.marks.filter(([name]) => !hidden.has(name))}
						<svg viewBox="0 0 {w} {h}" aria-hidden="true">
							<path class="halo" d={marks.map(outline).join('')} />
							{#each marks as mark}
								<path d={outline(mark)} stroke={colors[catalog.classes.indexOf(mark[0])]} />
							{/each}
						</svg>
					{/if}
				</button>
			{/each}
		</div>
	</div>
	<div
		class="scrubber"
		role="slider"
		tabindex="0"
		aria-label="Timeline position"
		aria-orientation="vertical"
		aria-controls={id}
		aria-valuemin={1}
		aria-valuemax={frames.length}
		aria-valuenow={first + 1}
		aria-valuetext={range}
		{...drag(seek, true)}
		onkeydown={(e) =>
			press(e, {
				ArrowUp: by(-tiles.row),
				ArrowDown: by(tiles.row),
				PageUp: by(-height),
				PageDown: by(height),
				Home: by(-reach),
				End: by(reach)
			})}
	>
		<div>
			<i style:top={(tiles.top(position) / Math.max(1, tiles.height)) * 100 + '%'}></i>
			<b style:top={Math.min(1, scroll / reach) * 100 + '%'}><span>{range}</span></b>
		</div>
	</div>
	{#if !grid}
		<!-- A focusable separator is the ARIA pattern for a splitter. -->
		<!-- svelte-ignore a11y_no_noninteractive_tabindex, a11y_no_noninteractive_element_interactions -->
		<div
			class="splitter"
			role="separator"
			tabindex="0"
			title="Drag to resize, double-click to reset"
			aria-label="Timeline width"
			aria-orientation="vertical"
			aria-controls={id}
			aria-valuemin={limits(space).min}
			aria-valuemax={limits(space).max}
			aria-valuenow={list}
			{...drag((e) => resize(e.clientX + 4 - rail.getBoundingClientRect().left))}
			ondblclick={() => resize()}
			onkeydown={(e) =>
				press(e, {
					ArrowLeft: () => resize(list - 16),
					ArrowRight: () => resize(list + 16),
					Home: () => resize(1),
					End: () => resize(space),
					Enter: () => resize()
				})}
		></div>
	{/if}
</div>

<style>
	.timeline {
		position: relative;
		display: flex;
		flex-shrink: 0;
		background: var(--ground);
	}
	.grid {
		flex: 1;
	}
	.rail {
		flex: 1;
		min-width: 0;
		overflow: hidden auto;
		scrollbar-width: none;
		overflow-anchor: none;
		overscroll-behavior: contain;
	}
	.rail > div {
		position: relative;
	}
	button {
		position: absolute;
		display: block;
		padding: 0;
		background: var(--raised);
		border-radius: 3px;
	}
	button:hover {
		outline: 2px solid var(--muted);
	}
	button[aria-current='true'] {
		outline: 2px solid var(--signal);
	}
	button:focus-visible {
		outline: 2px dashed var(--ink);
	}
	img,
	svg {
		position: absolute;
		inset: 0;
		width: 100%;
		height: 100%;
		border-radius: inherit;
	}
	path {
		fill: none;
		stroke-width: 1.5px;
		vector-effect: non-scaling-stroke;
	}
	.halo {
		stroke: #000a;
		stroke-width: 3.5px;
	}
	.scrubber,
	.splitter {
		flex-shrink: 0;
		touch-action: none;
		user-select: none;
	}
	.scrubber {
		width: 18px;
		padding: 20px 0;
		cursor: ns-resize;
	}
	.scrubber > div {
		position: relative;
		height: 100%;
		width: 1px;
		margin: auto;
		background: var(--rule);
	}
	.scrubber i,
	.scrubber b {
		position: absolute;
		transform: translate(-50%, -50%);
		border-radius: 2px;
	}
	.scrubber i {
		width: 11px;
		height: 2px;
		background: var(--signal);
	}
	.scrubber b {
		width: 5px;
		height: 32px;
		background: var(--muted);
	}
	.scrubber:hover b,
	.scrubber:active b {
		background: var(--signal);
	}
	.scrubber span {
		display: none;
		position: absolute;
		z-index: 2;
		right: 16px;
		top: 4px;
		padding: 3px 9px;
		font: 13px var(--mono);
		white-space: nowrap;
		border: 1px solid var(--rule);
		border-radius: 6px;
		background: var(--surface);
	}
	.scrubber:hover span,
	.scrubber:active span,
	.scrubber:focus-visible span {
		display: block;
	}
	.splitter {
		width: 9px;
		cursor: col-resize;
		border: solid var(--rule);
		border-width: 0 1px;
		background:
			linear-gradient(var(--muted) 0 0) center / 3px 32px no-repeat,
			var(--surface);
	}
	.splitter:hover,
	.splitter:active {
		background:
			linear-gradient(var(--signal) 0 0) center / 3px 100% no-repeat,
			var(--surface);
	}
	.scrubber:focus-visible,
	.splitter:focus-visible {
		outline: 2px solid var(--signal);
		outline-offset: -2px;
	}
</style>
