#!/usr/bin/env bash
# Run upstream GameController against the local stack or a distributed match.
# All modes except explicit --attach run in a private Linux network namespace.
set -euo pipefail
root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
export HSL_CHECKOUT
HSL_CHECKOUT=$(realpath "${1:?Usage: roundtrip.sh CHECKOUT [--distributed SERVER_BIN ROBOT_BIN | --namespaces SERVER_BIN ROBOT_BIN | --attach HOST:PORT INTERFACE]}")
mode=${2:-local}
case "$mode" in
    local) [[ $# == 1 ]] || exit 2 ;;
    --distributed|--namespaces|--attach)
        if [[ $# != 4 || -z "$3" || -z "$4" ]]; then
            echo "Expected two mode arguments (SERVER_BIN ROBOT_BIN or HOST:PORT INTERFACE)" >&2
            exit 2
        fi
        ;;
    *) echo "Unknown roundtrip mode: $mode" >&2; exit 2 ;;
esac
export HSL_EXCHANGE
target=$(realpath -m "${CARGO_TARGET_DIR:-$root/target}")
mkdir -p "$target/hsl-roundtrip"
HSL_EXCHANGE=$(mktemp -d "$target/hsl-roundtrip/run-XXXXXXXX")
if [[ "$mode" == local ]]; then
    trap 'cp -r "$HSL_EXCHANGE/logs" "$target/hsl-roundtrip/last-logs" 2>/dev/null || true; rm -rf "$HSL_EXCHANGE"' EXIT
else
    echo "Distributed roundtrip artifacts in $HSL_EXCHANGE"
fi
export MUJOCO_DOWNLOAD_DIR="${MUJOCO_DOWNLOAD_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/mujoco-rs}"
export LD_LIBRARY_PATH="$MUJOCO_DOWNLOAD_DIR/mujoco-3.17.0/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
python3 - "$root" <<'PY'
import json, os, pathlib, sys
root = pathlib.Path(sys.argv[1])
tmp = pathlib.Path(os.environ['HSL_EXCHANGE'])
gc = pathlib.Path(os.environ['HSL_CHECKOUT'])
(tmp / 'Cargo.toml').write_text('''[workspace]
[package]
name = "hsl-roundtrip"
version = "0.0.0"
edition = "2021"
[[bin]]
name = "hsl-roundtrip"
path = ''' + json.dumps(str(root / 'tools/simulate/tests/hsl/driver.rs')) + '''
[dependencies]
anyhow = "1"
clap = { version = "4", features = ["derive"] }
serde_json = "1"
tokio = { version = "1", features = ["full"] }
''' + '\n'.join(f'{name} = {{path = {json.dumps(str(gc / name))}}}' for name in ['game_controller_core', 'game_controller_runtime']))
PY
# Seed only this disposable driver's lockfile. Reuse cached dependency versions
# even when a crate in this checkout has since been yanked from the registry.
cp "$root/Cargo.lock" "$HSL_EXCHANGE/Cargo.lock"
cargo metadata --manifest-path "$HSL_EXCHANGE/Cargo.toml" --format-version 1 \
    --filter-platform "$(rustc -vV | sed -n 's/^host: //p')" >/dev/null
cargo build --manifest-path "$HSL_EXCHANGE/Cargo.toml" --locked --target-dir "$target"
driver="$target/debug/hsl-roundtrip"
runner="$root/tools/simulate/tests/hsl/distributed.py"
if [[ "$mode" == --attach ]]; then
    # The caller explicitly chooses the trusted LAN and external match.
    exec python3 "$runner" "$driver" --attach "$3" "$4"
fi
if [[ "$mode" != local ]]; then
    args=("$runner" "$(realpath "$3")" "$(realpath "$4")")
else
    cargo test --manifest-path "$root/Cargo.toml" --locked -p simulate --lib --no-run --message-format=json-render-diagnostics > "$HSL_EXCHANGE/build.json"
    robot=$(python3 - "$HSL_EXCHANGE/build.json" <<'PY'
import json, sys
for line in open(sys.argv[1]):
    item=json.loads(line)
    if item.get('reason') == 'compiler-artifact' and item.get('executable') and item['target']['name'] == 'simulate':
        print(item['executable'])
PY
)
    args=("$robot")
fi
# All ip commands execute inside a new user + network namespace, never on the host.
export HSL_PARENT_NETWORK
HSL_PARENT_NETWORK=$(readlink /proc/self/ns/net)
unshare --user --map-root-user --net bash -s -- "$mode" "$driver" "${args[@]}" <<'NS'
set -euo pipefail
ip link set lo up
if [[ "$1" != local ]]; then
    exec python3 "$3" "$2" "$1" "$4" "$5"
fi
ip link add gc type dummy
ip addr add 10.0.0.2/16 brd + dev gc
ip link set gc up
export HSL_INTERFACE=gc
trap 'kill ${gc_pid:-} 2>/dev/null || true' EXIT
"$2" &
gc_pid=$!
"$3" "${HSL_TEST_FILTER:-upstream_hsl_game_controller_roundtrip}" --ignored --nocapture
wait "$gc_pid"
NS
