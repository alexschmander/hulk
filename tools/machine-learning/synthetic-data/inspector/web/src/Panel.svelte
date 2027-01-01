<script lang="ts">
	import {
		get,
		colors,
		maps,
		overlays,
		segmentColor,
		type Annotations,
		type Catalog,
		type Layers,
		type MapId
	} from './model.ts';
	import { legend, classTable, depthGradient, type Raster } from './raster.ts';
	let {
		catalog,
		data,
		raster,
		base,
		tab = $bindable(),
		map = $bindable(),
		layers = $bindable(),
		selected = $bindable(),
		hidden = $bindable(),
		opacity = $bindable()
	}: {
		catalog: Catalog;
		data?: Annotations;
		raster?: Raster;
		base: string;
		tab: string;
		map: MapId;
		layers: Layers;
		selected: string;
		hidden: Set<string>;
		opacity: number;
	} = $props();
	const tabs = ['Layers', 'Objects', 'Scene'];
	const entries = $derived(
		raster && data && raster.map === map
			? legend(raster, classTable(map, catalog.semantic, data))
			: []
	);
	const objects = $derived(data?.objects ?? []);
	const counts = $derived(
		catalog.classes.map(
			(name) => objects.filter((o) => o.class === name && o.supervision === 'positive').length
		)
	);
	const instances = $derived(new Map(data?.instances.map((i) => [i.id, i])));
	const other = $derived(data?.instances.filter((i) => !objects.some((o) => o.id === i.id)) ?? []);
	let query = $state('');
	let text = $state('');
	let list = $state<HTMLDivElement>();
	$effect(() => {
		if (tab !== 'Scene') return;
		const controller = new AbortController();
		const { signal } = controller;
		text = 'Loading…';
		get(base + 'record', signal)
			.then((record) => {
				if (!signal.aborted) text = JSON.stringify(record, null, 2);
			})
			.catch((error) => {
				if (!signal.aborted) text = error.message;
			});
		return () => controller.abort();
	});
	$effect(() => {
		if (tab === 'Objects' && selected) {
			query = '';
			list?.querySelector('[aria-expanded=true]')?.scrollIntoView({ block: 'start' });
		}
	});
	function toggleClass(name: string) {
		const next = new Set(hidden);
		if (!next.delete(name)) next.add(name);
		hidden = next;
	}
</script>

<aside>
	<nav>
		{#each tabs as name}
			<button aria-pressed={tab === name} onclick={() => (tab = name)}>{name}</button>
		{/each}
	</nav>
	{#if tab === 'Layers'}
		<div class="scroll">
			<h3>Image</h3>
			<div class="maps">
				{#each Object.entries(maps) as [key, name]}
					<button aria-pressed={map === key} onclick={() => (map = key as MapId)}>{name}</button>
				{/each}
			</div>
			{#if map !== 'image'}
				<label>
					Opacity <input type="range" min="0" max="1" step="0.05" bind:value={opacity} />
				</label>
				{#if map === 'depth'}
					<div style:background={depthGradient} style:height="9px"></div>
					<div class="ticks"><span>0.25 m</span><span>3 m</span><span>40 m</span></div>
					<p>Optical Z · Black means no surface.</p>
				{:else if raster}
					{#each entries as [name, count]}
						<label>
							<input
								type="checkbox"
								checked={!hidden.has(name)}
								onchange={() => toggleClass(name)}
							/>
							{#if map === 'semantic'}<i style:background={segmentColor(name)}></i>{/if}
							{name}<small>{((100 * count) / raster.pixels.length).toFixed(1)}%</small>
						</label>
					{/each}
				{/if}
			{/if}
			<h3>Overlays</h3>
			{#each Object.entries(overlays) as [key, name]}
				{#if key !== 'goals' || catalog.classes.includes('Goal')}
					<label>
						<input type="checkbox" bind:checked={layers[key as keyof Layers]} />
						{name}
						{#if key === 'boxes' || key === 'ignore'}
							<small>
								{objects.filter((o) => o.supervision === (key === 'boxes' ? 'positive' : 'ignore'))
									.length}
							</small>
						{/if}
					</label>
				{/if}
			{/each}
			<h3>Box classes</h3>
			{#each catalog.classes as name, i}
				<label>
					<input type="checkbox" checked={!hidden.has(name)} onchange={() => toggleClass(name)} /><i
						style:background={colors[i]}
					></i>{name}<small>{counts[i]}</small>
				</label>
			{/each}
			<p>Dashed boxes are ignored. Hover for the reason or select a box for details.</p>
			<p>Hollow joints are hidden or uncertain. Foot arrows run from heel to toe.</p>
		</div>
	{:else if tab === 'Objects'}
		<div class="scroll" bind:this={list}>
			<input
				type="search"
				aria-label="Find object"
				placeholder="Owner, class, pose or reason"
				bind:value={query}
			/>
			{#each objects as obj}
				{@const instance = instances.get(obj.id)}
				{#if [obj.class, obj.id, obj.pose, obj.supervision, obj.reason]
					.join(' ')
					.toLowerCase()
					.includes(query.toLowerCase())}
					<button
						class="object"
						aria-expanded={obj.id === selected}
						onclick={() => (selected = obj.id === selected ? '' : obj.id)}
					>
						<strong style:color={colors[obj.class_id]}>{obj.class}</strong> · {obj.id}
						<span>
							{obj.supervision} · {obj.visibility ??
								(obj.class === 'Goal' ? 'goal_pose' : instance ? 'visible' : 'no pixels')}
						</span>
						{#if obj.pose}<span>Pose {obj.pose}</span>{/if}
						{#if obj.reason}<span>{obj.reason}</span>{/if}
					</button>
					{#if selected === obj.id}
						{#if (obj.anchor === 'robot_ground' || obj.anchor === 'ball_center') && obj.field_xyz_m}
							<h3>{obj.anchor === 'robot_ground' ? 'Robot ground point' : 'Ball centre'}</h3>
							<div>Field XYZ · {obj.field_xyz_m.map((x) => x.toFixed(3)).join(', ')} m</div>
							<div>Camera distance · {obj.range_m?.toFixed(3)} m</div>
							<div>Ground distance · {obj.ground_range_m?.toFixed(3)} m</div>
						{/if}
						<pre>{JSON.stringify(
								{ ...obj, instance, annotation: data?.boxes.find((b) => b.id === obj.id) },
								null,
								2
							)}</pre>
					{/if}
				{/if}
			{/each}
			<h3>Other visible instances</h3>
			{#each other as obj}
				{#if [obj.class, obj.id].join(' ').toLowerCase().includes(query.toLowerCase())}
					<div class="object">
						{obj.class} · {obj.id}<span>#{obj.instance_id} · {obj.pixels} px</span>
					</div>
				{/if}
			{/each}
		</div>
	{:else}
		<textarea readonly aria-label="Scene record" value={text} spellcheck="false"></textarea>
	{/if}
</aside>

<style>
	aside {
		display: flex;
		flex-direction: column;
		border-left: 1px solid var(--rule);
		width: 296px;
		flex-shrink: 0;
		background: var(--surface);
	}
	nav,
	.maps,
	.ticks {
		display: flex;
		justify-content: space-between;
		gap: 3px;
	}
	nav {
		padding: 8px 12px;
		border-bottom: 1px solid var(--rule);
	}
	nav button,
	.maps button {
		flex: 1;
	}
	.maps button {
		font-size: 13px;
		padding: 5px;
	}
	.scroll {
		overflow: auto;
		padding: 0 14px 14px;
	}
	h3 {
		margin: 18px 0 7px;
		font-size: 14px;
	}
	label {
		display: flex;
		align-items: center;
		gap: 9px;
		padding: 4px 0;
	}
	label {
		cursor: pointer;
	}
	input[type='range'] {
		flex: 1;
	}
	input[type='search'] {
		width: 100%;
		margin: 12px 0 4px;
	}
	small {
		margin-left: auto;
		font: 12px var(--mono);
		color: var(--muted);
	}
	i {
		width: 10px;
		height: 10px;
		border-radius: 3px;
	}
	p,
	.ticks,
	.object span {
		display: block;
		color: var(--muted);
		font-size: 13px;
	}
	.ticks {
		display: flex;
	}
	.object {
		display: block;
		width: 100%;
		text-align: left;
		padding: 9px 5px;
		border-bottom: 1px solid var(--rule);
		overflow-wrap: anywhere;
		line-height: 1.45;
	}
	.object[aria-expanded='true'] {
		background: var(--raised);
	}
	textarea,
	pre {
		font: 12px/1.5 var(--mono);
		background: var(--ground);
		color: var(--ink);
		padding: 10px;
		overflow: auto;
		tab-size: 2;
	}
	textarea {
		flex: 1;
		resize: none;
		border: 0;
	}
	@media (max-width: 850px) {
		aside {
			position: absolute;
			inset: 0 0 0 auto;
			z-index: 2;
			max-width: 80vw;
		}
	}
</style>
