<script lang="ts">
	import { onMount } from 'svelte';
	import {
		PanelLeft,
		PanelRight,
		ChevronLeft,
		ChevronRight,
		Grid2X2,
		Maximize,
		Minimize,
		Columns2,
		Eye,
		EyeOff,
		X
	} from '@lucide/svelte';
	import {
		filters,
		get,
		type Catalog,
		type Entry,
		type Filter,
		type MapId,
		type Layers,
		type Annotations
	} from './model.ts';
	import type { Focus } from './geometry.ts';
	import type { Raster } from './raster.ts';
	import Timeline from './Timeline.svelte';
	import View from './View.svelte';
	import Panel from './Panel.svelte';

	let catalog = $state.raw<Catalog>();
	let error = $state('');
	let choices = $state<Partial<Record<Filter, string>>>({});
	let className = $state('');
	let position = $state(0);
	let size = $state(0);
	let pair = $state(false);
	let grid = $state(false);
	let browse = $state(window.innerWidth >= 850);
	let panel = $state(window.innerWidth >= 850);
	let full = $state(false);
	let before = { browse: true, panel: true };
	let tab = $state('Layers');
	let selected = $state('');
	let visible = $state(true);
	let focus = $state<Focus>({ zoom: 1 });
	let map = $state<MapId>('image');
	let opacity = $state(0.9);
	let hidden = $state.raw(new Set<string>());
	const off: Layers = {
		boxes: false,
		ignore: false,
		joints: false,
		anchors: false,
		goals: false,
		landmarks: false,
		lines: false,
		names: false
	};
	let layers = $state<Layers>({
		...off,
		boxes: true,
		ignore: true,
		joints: true,
		anchors: true,
		goals: true
	});
	let raster = $state.raw<Raster>();
	let labels = $state.raw<Record<number, Annotations>>({});
	let errors = $state.raw<Record<number, string>>({});
	const all = $derived(catalog?.entries ?? []);
	const options = $derived(filters.map((key) => [...new Set(all.map((f) => f[key]))].sort()));
	const frames = $derived(
		all.filter(
			(f) =>
				filters.every((key) => !choices[key] || f[key] === choices[key]) &&
				(!className || f.classes.some((names) => names.includes(className)))
		)
	);
	const frame = $derived(frames[position]);
	const base = $derived('/api/' + frame?.index + '/');
	const sizes = $derived(pair ? [0, 1] : [size]);
	const fitted = $derived(focus.zoom === 1 && !focus.ray);

	onMount(() => {
		const controller = new AbortController();
		async function load() {
			let entries: Entry[] = [];
			do {
				const page = await get<Catalog>('/api/catalog/' + entries.length, controller.signal);
				entries = entries.concat(page.entries.map((e, i) => ({ ...e, index: i + entries.length })));
				catalog = { ...page, entries };
				if (!page.more || page.error) break;
			} while (!controller.signal.aborted);
		}
		load().catch((e) => (error = e.message));
		return () => controller.abort();
	});

	$effect(() => {
		if (!frame || grid) return;
		const controller = new AbortController();
		const { signal } = controller;
		labels = {};
		errors = {};
		raster = undefined;
		for (const mode of sizes) {
			get<Annotations>(base + mode + '/labels', signal)
				.then((data) => {
					if (!signal.aborted) labels = { ...labels, [mode]: data };
				})
				.catch((err) => {
					if (!signal.aborted) errors = { ...errors, [mode]: err.message };
				});
		}
		return () => controller.abort();
	});

	function open(i: number) {
		position = Math.max(0, Math.min(frames.length - 1, i));
		grid = false;
		selected = '';
	}
	// Clearing the space around the images helps even where the browser cannot
	// leave its window, such as in an embedded tab.
	function setFull(on: boolean) {
		if (on === full) return;
		full = on;
		if (on) {
			before = { browse, panel };
			browse = panel = false;
			document.documentElement.requestFullscreen?.().catch(() => {});
		} else {
			({ browse, panel } = before);
			if (document.fullscreenElement) document.exitFullscreen();
		}
	}
	function select(id: string) {
		selected = id;
		if (id) {
			panel = true;
			tab = 'Objects';
		}
	}
	function keys(e: KeyboardEvent) {
		if (e.ctrlKey || e.altKey || e.metaKey || e.defaultPrevented) return;
		if (e.key === 'Escape') {
			if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
			if (full) setFull(false);
			else if (grid) grid = false;
			else if (panel) panel = false;
			else grid = true;
			return;
		}
		if (
			e.target instanceof Element &&
			e.target.closest('input:not([type=checkbox]),textarea,select')
		)
			return;
		if (e.key === 'ArrowLeft') open(position - 1);
		else if (e.key === 'ArrowRight') open(position + 1);
		else if (e.key === 'Home') open(0);
		else if (e.key === 'End') open(frames.length - 1);
		else if (!e.repeat && e.key === 'r') size = 1 - size;
		else if (!e.repeat && e.key === 'p') pair = !pair;
		else if (!e.repeat && e.key === 'h') visible = !visible;
		else if (!e.repeat && e.key === 'f') focus = { zoom: 1 };
		else return;
		e.preventDefault();
	}
</script>

<svelte:window onkeydown={keys} />
<svelte:document onfullscreenchange={() => setFull(!!document.fullscreenElement)} />
<main>
	{#if catalog}
		<header>
			<button
				title="Toggle thumbnails"
				aria-label="Toggle thumbnails"
				onclick={() => (browse = !browse)}
			>
				<PanelLeft />
			</button>
			<div class="title">
				<small>{catalog.name} · {catalog.run ? 'Run' : 'Release'}</small>
				<h1>{frame?.name ?? 'No selection'}</h1>
			</div>
			<div class="group">
				{#each catalog.sizes as name, i}
					<button
						aria-pressed={size === i && !pair}
						title="Switch resolution (R)"
						onclick={() => {
							size = i;
							pair = false;
						}}
					>
						{name.replace('x', '×')}
					</button>
				{/each}
				<button
					aria-pressed={pair}
					title="Compare pair (P)"
					aria-label="Compare pair"
					onclick={() => (pair = !pair)}
				>
					<Columns2 /> Pair
				</button>
			</div>
			<button aria-label="Previous image" disabled={!position} onclick={() => open(position - 1)}>
				<ChevronLeft />
			</button>
			<span class="counter">
				{frame ? position + 1 : 0} / {frames.length}{catalog.more ? '…' : ''}
			</span>
			<button
				aria-label="Next image"
				disabled={position + 1 >= frames.length}
				onclick={() => open(position + 1)}
			>
				<ChevronRight />
			</button>
			<button title="Reset zoom (F)" disabled={fitted} onclick={() => (focus = { zoom: 1 })}>
				Fit
			</button>
			<button
				title="Toggle overlays (H)"
				aria-label="Toggle overlays"
				onclick={() => (visible = !visible)}
			>
				{#if visible}<Eye />{:else}<EyeOff />{/if}
			</button>
			<button
				title="Toggle inspector"
				aria-label="Toggle inspector"
				onclick={() => (panel = !panel)}
			>
				<PanelRight />
			</button>
			<button title="Browse grid (Esc)" aria-label="Browse grid" onclick={() => (grid = !grid)}>
				{#if grid}<X />{:else}<Grid2X2 />{/if}
			</button>
			<button
				title={full ? 'Leave full screen (Esc)' : 'Full screen'}
				aria-label="Full screen"
				aria-pressed={full}
				onclick={() => setFull(!full)}
			>
				{#if full}<Minimize />{:else}<Maximize />{/if}
			</button>
		</header>
		<div class="filters" hidden={full}>
			{#each filters as key, i}
				<label>
					{key}<select
						aria-label={key}
						value={choices[key] ?? ''}
						onchange={(e) => {
							choices[key] = e.currentTarget.value;
							open(0);
						}}
					>
						<option value="">All</option>
						{#each options[i] ?? [] as option}<option>{option}</option>{/each}
					</select>
				</label>
			{/each}
			<label>
				Class<select aria-label="class" bind:value={className} onchange={() => open(0)}>
					<option value="">All</option>
					{#each catalog.classes as option}<option>{option}</option>{/each}
				</select>
			</label>
			<button
				onclick={() => {
					choices = {};
					className = '';
					open(0);
				}}
			>
				Reset
			</button>
		</div>
		{#if catalog.error}<p role="alert">{catalog.error}</p>{/if}
		<div class="workspace">
			{#if frame}
				{#if grid || browse}
					<Timeline
						{catalog}
						{frames}
						{position}
						{open}
						{grid}
						boxes={visible && layers.boxes}
						{hidden}
					/>
				{/if}
				{#if !grid}
					<div class="views">
						{#each sizes as mode (mode)}
							{@const data = labels[mode]}
							{#if data}
								{#key base}
									<View
										base={base + mode + '/'}
										caption={catalog.sizes[mode]!.replace('x', '×')}
										{data}
										active={size === mode}
										activate={() => (size = mode)}
										layers={visible ? layers : off}
										map={visible ? map : 'image'}
										semantic={catalog.semantic}
										{hidden}
										{opacity}
										bind:focus
										{selected}
										onselect={select}
										onraster={(value) => (raster = value)}
									/>
								{/key}
							{:else}
								<div class="status">{errors[mode] ?? 'Loading…'}</div>
							{/if}
						{/each}
					</div>
					{#if panel}
						<Panel
							{catalog}
							data={labels[size]}
							{raster}
							base={base + size + '/'}
							bind:tab
							bind:map
							bind:layers
							bind:hidden
							bind:opacity
							bind:selected
						/>
					{/if}
				{/if}
			{:else}
				<div class="status">
					{all.length
						? 'No pairs match these filters.'
						: 'No published frames. Reload to check again.'}
				</div>
			{/if}
		</div>
	{:else if !error}
		<div class="status">Opening dataset…</div>
	{/if}
	{#if error}<p role="alert">{error}</p>{/if}
</main>
