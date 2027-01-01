<script lang="ts">
	import {
		colors,
		paintColor,
		type Annotations,
		type Layers,
		type Lines,
		type Target
	} from './model.ts';
	import { actorPoint, footArrow, skeleton, toEdges, toRect } from './geometry.ts';
	let {
		data,
		hidden,
		layers,
		scale,
		lines,
		objects,
		selected
	}: {
		data: Annotations;
		hidden: Set<string>;
		layers: Layers;
		scale: number;
		lines?: Lines;
		objects: Target[];
		selected: string;
	} = $props();
	const unit = $derived(1 / scale);
	const feet = ['R heel', 'R toe', 'L heel', 'L toe'];
	const pattern = $props.id();
</script>

<svg
	viewBox="0 0 {data.camera.width} {data.camera.height}"
	aria-hidden="true"
	fill="none"
	stroke-width={2 * unit}
>
	<defs>
		<pattern id={pattern} patternUnits="userSpaceOnUse" width={8 * unit} height={8 * unit}>
			<path d="M0 {8 * unit} L{8 * unit} 0" stroke="white" opacity="0.45" stroke-width={unit} />
		</pattern>
	</defs>
	{#if lines && layers.lines}
		{#each lines.lines as line}
			<polyline
				data-line={line.id}
				points={toEdges(line.points).join(' ')}
				stroke={paintColor}
				stroke-linecap="round"
				stroke-linejoin="round"
			/>
			{#if line.points.length === 1}
				<circle
					cx={line.points[0]![0] + 0.5}
					cy={line.points[0]![1] + 0.5}
					r={unit}
					fill={paintColor}
				/>
			{/if}
		{/each}
		{#if layers.ignore}
			{#each lines.regions as region}
				<polygon
					points={region.polygon.join(' ')}
					stroke={paintColor}
					stroke-dasharray="{6 * unit} {4 * unit}"
				/>
			{/each}
		{/if}
	{/if}
	{#each objects as obj}
		{#if obj.bbox}
			{@const rect = toRect(obj.bbox)}
			{@const color = colors[obj.class_id]}
			{@const ignore = obj.supervision === 'ignore'}
			<rect
				data-box={obj.id}
				{...rect}
				stroke={color}
				fill={ignore ? `url(#${pattern})` : color}
				fill-opacity={ignore ? 1 : selected === obj.id ? 0.35 : 0.065}
				stroke-width={(selected === obj.id ? 3 : 1.75) * unit}
				stroke-dasharray={ignore ? `${6 * unit} ${4 * unit}` : undefined}
			/>
			{#if layers.names || selected === obj.id}
				<text
					text-anchor={rect.x > data.camera.width / 2 ? 'end' : 'start'}
					x={rect.x > data.camera.width / 2
						? Math.min(rect.x + rect.width, data.camera.width - 3 * unit)
						: rect.x}
					y={rect.y < 15 * unit ? rect.y + 14 * unit : rect.y - 4 * unit}
					fill={color}
					stroke="black"
					stroke-width={3 * unit}
					font-size={12 * unit}
					font-weight="650"
					paint-order="stroke"
				>
					{obj.class}{ignore ? ' · ignore · ' + obj.reason : ''}
				</text>
			{/if}
		{/if}
	{/each}
	{#each data.boxes as box}
		{@const goal = box.class_name === 'Goal'}
		{@const draw = goal ? layers.goals : box.class_name === 'Robot' && layers.joints}
		{#if draw && !hidden.has(box.class_name) && box.keypoints}
			{@const color = colors[data.objects.find((o) => o.id === box.id)?.class_id ?? 0]}
			{@const joints = box.keypoints}
			<g data-pose={box.id} stroke={color}>
				{#each skeleton(joints, goal) as [a, b]}
					{@const start = joints[a]!}
					{@const end = joints[b]!}
					<line x1={start[0]} y1={start[1]} x2={end[0]} y2={end[1]} />
					{#if a === 14 || a === 16}
						{@const arrow = footArrow(start, end, unit)}
						{#if arrow}
							<polyline
								data-foot={a === 14 ? 'right' : 'left'}
								points={arrow.join(' ')}
								stroke="white"
								stroke-linecap="round"
								stroke-linejoin="round"
							/>
						{/if}
					{/if}
				{/each}
				{#each joints as [x, y, v], i}
					{#if v === 2}
						<circle
							data-joint={i}
							cx={x}
							cy={y}
							r={3.5 * unit}
							fill={color}
							stroke="black"
							stroke-width={unit}
						/>
					{:else if v === 1}
						<rect
							data-joint={i}
							x={x - 3 * unit}
							y={y - 3 * unit}
							width={6 * unit}
							height={6 * unit}
							transform="rotate(45 {x} {y})"
						/>
					{/if}
					{#if v && (goal || i >= 14) && (selected === box.id || (goal && layers.names))}
						{@const left = goal ? i < 2 : x < joints[i ^ 1]![0]}
						<text
							text-anchor={left ? 'end' : 'start'}
							x={x + (left ? -7 : 7) * unit}
							y={y + 4 * unit}
							fill={color}
							stroke="black"
							font-size={12 * unit}
							font-weight="650"
							paint-order="stroke"
						>
							{goal ? i + 1 : feet[i - 14]}
						</text>
					{/if}
				{/each}
			</g>
		{/if}
	{/each}
	{#if layers.landmarks}
		{#each data.landmarks as mark}
			{#if !hidden.has(mark.class_name) && (mark.supervision !== 'ignore' || layers.ignore)}
				{@const color = colors[data.objects.find((o) => o.id === mark.id)?.class_id ?? 0]}
				{#each mark.keypoints ?? [] as [x, y, v]}
					{#if v}
						<circle
							data-mark={mark.id}
							cx={x}
							cy={y}
							r={4 * unit}
							stroke={color}
							fill={v === 2 ? color : 'none'}
						/>
					{/if}
				{/each}
			{/if}
		{/each}
	{/if}
	{#if layers.anchors}
		{#each data.objects as obj}
			{@const point = actorPoint(data.camera, obj)}
			{#if point && !hidden.has(obj.class)}
				<path
					data-anchor={obj.id}
					transform="translate({point[0]} {point[1]}) scale({unit})"
					d="M-2 -8H2V-2H8V2H2V8H-2V2H-8V-2H-2Z"
					fill={colors[obj.class_id]}
					stroke="black"
					stroke-width="1.25"
					stroke-linejoin="round"
				/>
			{/if}
		{/each}
	{/if}
</svg>

<style>
	svg {
		position: absolute;
		inset: 0;
		width: 100%;
		height: 100%;
		filter: drop-shadow(0 1px 1px #000b);
		pointer-events: none;
	}
</style>
