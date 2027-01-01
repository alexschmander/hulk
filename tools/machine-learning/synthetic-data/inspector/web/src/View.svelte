<script lang="ts">
	import { onMount } from 'svelte';
	import { pick, viewport, type Focus } from './geometry.ts';
	import {
		get,
		segmentColor,
		type Annotations,
		type Layers,
		type Lines,
		type MapId,
		type Pixel
	} from './model.ts';
	import { loadRaster, classTable, readout, paint, type Raster } from './raster.ts';
	import Marks from './Marks.svelte';

	let {
		base,
		caption,
		data,
		active,
		activate,
		layers,
		map,
		semantic,
		hidden,
		opacity,
		focus = $bindable(),
		selected,
		onselect,
		onraster
	}: {
		base: string;
		caption: string;
		data: Annotations;
		active: boolean;
		activate: () => void;
		layers: Layers;
		map: MapId;
		semantic: string[];
		hidden: Set<string>;
		opacity: number;
		focus: Focus;
		selected: string;
		onselect: (id: string) => void;
		onraster: (r?: Raster) => void;
	} = $props();
	let width = $state(1),
		height = $state(1);
	let stage: HTMLDivElement;
	let canvas = $state<HTMLCanvasElement>();
	let pointerPosition = $state<Pixel>();
	let drag: Pixel | undefined;
	let moved = false;
	let raster = $state.raw<Raster>();
	let strokes = $state.raw<Lines>();
	let mapError = $state(''),
		lineError = $state(''),
		imageError = $state('');
	const view = $derived(viewport(data.camera, width, height, focus));
	const objects = $derived(
		data.objects.filter(
			(o) =>
				!hidden.has(o.class) &&
				(o.supervision === 'positive' ? layers.boxes : o.supervision === 'ignore' && layers.ignore)
		)
	);
	const cursor = $derived.by(() => {
		if (!pointerPosition) return;
		const [x, y] = view.point(...pointerPosition);
		if (x >= 0 && y >= 0 && x < data.camera.width && y < data.camera.height) return [x, y] as Pixel;
	});
	const hovered = $derived(cursor && pick(objects, cursor));
	const pixel = $derived.by(() => {
		if (!cursor || !raster) return '';
		const [x, y] = cursor;
		const value = raster.pixels[Math.floor(y) * data.camera.width + Math.floor(x)]!;
		return readout(raster.map, value, semantic, data);
	});

	$effect(() => {
		const controller = new AbortController();
		const { signal } = controller;
		mapError = '';
		raster = undefined;
		if (map !== 'image') {
			loadRaster(map, base + map, data.camera.width * data.camera.height, signal)
				.then((value) => {
					if (!signal.aborted) raster = value;
				})
				.catch((err) => {
					if (!signal.aborted) mapError = err.message;
				});
		}
		return () => controller.abort();
	});
	$effect(() => {
		if (active) onraster(raster);
	});
	$effect(() => {
		if (!canvas || !raster) return;
		const table = classTable(map, semantic, data);
		const bytes = paint(raster, table, segmentColor, hidden);
		canvas.getContext('2d')!.putImageData(new ImageData(bytes, data.camera.width), 0, 0);
	});
	$effect(() => {
		lineError = '';
		if (!layers.lines || strokes) return;
		const controller = new AbortController();
		const { signal } = controller;
		get<Lines>(base + 'lines', signal)
			.then((value) => {
				if (!signal.aborted) strokes = value;
			})
			.catch((err) => {
				if (!signal.aborted) lineError = err.message;
			});
		return () => controller.abort();
	});

	function local(e: MouseEvent): Pixel {
		const box = stage.getBoundingClientRect();
		return [e.clientX - box.left, e.clientY - box.top];
	}
	function pointer(e: PointerEvent) {
		const [u, v] = local(e);
		if (drag) {
			const dx = u - drag[0],
				dy = v - drag[1];
			if (moved || Math.hypot(dx, dy) > 3) {
				moved = true;
				focus = view.pan(dx, dy);
				drag = [u, v];
			}
		}
		pointerPosition = [u, v];
	}
	function down(e: PointerEvent) {
		if (e.button !== 0) return;
		stage.setPointerCapture(e.pointerId);
		activate();
		moved = false;
		drag = local(e);
		pointer(e);
	}
	function up() {
		if (drag && !moved) onselect(hovered?.id ?? '');
		drag = undefined;
	}
	onMount(() => {
		function wheel(e: WheelEvent) {
			e.preventDefault();
			const [u, v] = local(e);
			focus = view.zoom(u, v, Math.exp(-e.deltaY * 0.002));
		}
		stage.addEventListener('wheel', wheel, { passive: false });
		return () => stage.removeEventListener('wheel', wheel);
	});
</script>

<section>
	<div
		class="stage"
		role="application"
		aria-label="{caption} viewport"
		bind:this={stage}
		bind:clientWidth={width}
		bind:clientHeight={height}
		onpointerdown={down}
		onpointerup={up}
		onpointercancel={() => (drag = undefined)}
		onpointermove={pointer}
		onpointerleave={() => (pointerPosition = undefined)}
		ondblclick={() => {
			focus = { zoom: 1 };
		}}
	>
		<div
			class="photo"
			style:left={view.x + 'px'}
			style:top={view.y + 'px'}
			style:width={data.camera.width * view.scale + 'px'}
			style:height={data.camera.height * view.scale + 'px'}
		>
			<img
				alt={caption}
				src={base + 'image'}
				draggable="false"
				onerror={() => (imageError = 'Missing or damaged RGB image')}
			/>
			{#if raster}
				<canvas
					bind:this={canvas}
					width={data.camera.width}
					height={data.camera.height}
					style:opacity
				></canvas>
			{/if}
			<Marks {hidden} {data} {layers} {objects} {selected} scale={view.scale} lines={strokes} />
		</div>
		{#if imageError || mapError || lineError}
			<p role="alert">{imageError || mapError || lineError}</p>
		{/if}
	</div>
	<footer>
		<button aria-pressed={active} onclick={activate}>{caption}</button>
		<span>{cursor ? cursor.map(Math.floor).join(', ') : ''}</span>
		<strong>
			{hovered?.supervision === 'ignore'
				? [hovered.class, 'ignore', hovered.reason, pixel].filter(Boolean).join(' · ')
				: pixel || hovered?.id || ''}
		</strong>
		{#if map !== 'image' && !raster && !mapError}Loading…{/if}
	</footer>
</section>

<style>
	section {
		min-width: 0;
		min-height: 0;
		flex: 1;
		display: flex;
		flex-direction: column;
	}
	:global(section) + section {
		border-left: 1px solid var(--rule);
	}
	.stage {
		flex: 1;
		min-height: 0;
		position: relative;
		overflow: hidden;
		background: var(--ground);
		cursor: crosshair;
		touch-action: none;
		user-select: none;
	}
	.stage:active {
		cursor: grabbing;
	}
	.photo,
	img,
	canvas {
		position: absolute;
		pointer-events: none;
	}
	img,
	canvas {
		inset: 0;
		width: 100%;
		height: 100%;
	}
	canvas {
		image-rendering: pixelated;
	}
	footer {
		display: flex;
		align-items: center;
		gap: 12px;
		padding: 5px 8px;
		font: 12px var(--mono);
		border-top: 1px solid var(--rule);
		color: var(--muted);
	}
	footer button {
		font: inherit;
		padding: 3px 6px;
	}
	strong {
		color: var(--ink);
		white-space: nowrap;
		overflow: hidden;
		text-overflow: ellipsis;
	}
	p {
		position: absolute;
		inset: auto 10px 0;
		background: var(--ground);
	}
</style>
