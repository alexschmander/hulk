#!/usr/bin/env bash
# Check the normal graph separately for each Cargo invocation. Running
# --workspace or --all-features would unify the very features under test.
set -euo pipefail
cd "$(dirname "$0")/../../../.."
check_graph() {
    local name=$1 required=$2 forbidden=$3 graph dependency
    shift 3
    graph=$(cargo tree --locked -e normal --prefix none "$@" | awk '{print $1}' | sort -u)
    for dependency in $required; do
        if ! grep -Fxq "$dependency" <<<"$graph"; then
            echo "$name is missing $dependency" >&2
            return 1
        fi
    done
    for dependency in $forbidden; do
        if grep -Fxq "$dependency" <<<"$graph"; then
            echo "$name unexpectedly includes $dependency" >&2
            return 1
        fi
    done
    echo "$name passed ($(wc -l <<<"$graph") packages)"
}
graphics='bevy_render bevy_winit wgpu eframe egui simulator-ui'
inference='ort ort-sys motion_inference'
check_graph protocol 'serde' "$graphics $inference tokio bevy mujoco-rs ros-z" \
    -p simulator-protocol
check_graph server 'simulator-protocol mujoco-rs' "$graphics $inference" \
    -p simulate --no-default-features --features physics,distributed
check_graph robot 'simulator-protocol motion_inference ort' "$graphics bevy mujoco-rs" \
    -p simulate --no-default-features --features robot,distributed
check_graph twix 'eframe' "$inference simulate mujoco-rs simulator-protocol simulator-ui bevy_render" \
    -p twix
check_graph viewer 'simulator-protocol simulator-ui bevy_render' "$inference simulate mujoco-rs" \
    -p twix --features remote-simulator
