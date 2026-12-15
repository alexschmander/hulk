#!/usr/bin/env bash
# Launch the installed viewer with only its own package and Linux graphics
# libraries visible. The server and ONNX workers run outside this mount namespace.
set -euo pipefail

if [[ ${1:-} == --connect-simulator ]]; then
    # Called by twix_observer, with a private Xvfb display and saved layout.
    icds=(/usr/share/vulkan/icd.d/lvp_icd.*.json)
    test -f "${icds[0]}" || { echo "Install Mesa lavapipe" >&2; exit 1; }
    keyboard=()
    if [[ -n ${XKB_LIBRARY_DIR:-} ]]; then
        keyboard=(--ro-bind "$XKB_LIBRARY_DIR" /opt/xkb --setenv LD_LIBRARY_PATH /opt/xkb)
    fi
    exec bwrap --die-with-parent --unshare-pid --clearenv \
        --ro-bind /usr /usr --symlink usr/bin /bin --symlink usr/lib /lib \
        --symlink usr/lib64 /lib64 --proc /proc --dev /dev --tmpfs /tmp \
        --ro-bind "$VIEWER_PACKAGE" /opt/viewer --ro-bind /etc/fonts /etc/fonts \
        --ro-bind /tmp/.X11-unix /tmp/.X11-unix --ro-bind "$XAUTHORITY" /tmp/xauth \
        --setenv DISPLAY "$DISPLAY" --setenv XAUTHORITY /tmp/xauth \
        --setenv HOME /tmp --setenv PATH /usr/bin --setenv LANG C.UTF-8 \
        --bind "$XDG_DATA_HOME" /tmp/data --setenv XDG_DATA_HOME /tmp/data \
        --setenv XDG_RUNTIME_DIR /tmp/runtime --setenv RUST_LOG "$RUST_LOG" \
        --setenv VK_DRIVER_FILES "${icds[0]}" --setenv WGPU_BACKEND vulkan \
        --setenv LP_NUM_THREADS 3 --setenv XKB_CONFIG_ROOT /usr/share/X11/xkb \
        "${keyboard[@]}" --chdir /tmp /bin/bash -ec '
            mkdir -m 700 /tmp/runtime
            exec /opt/viewer/bin/twix "$@"
        ' twix "$@"
fi

roles=$(realpath "${1:?pass the directory produced by distributed/package.py}")
here=$(dirname "$(realpath "$0")")
export VIEWER_PACKAGE="$roles/viewer"
(cd "$VIEWER_PACKAGE" && sha256sum --quiet --check SHA256SUMS)
export PYTHONPATH="$here"
unshare --user --map-root-user --net bash -ec '
    ip link set lo up
    exec xvfb-run -a -s "-screen 0 1450x940x24" python3 -B - "$@"
' test "$roles" "$here" <<'PY'
from pathlib import Path
import sys
import tempfile
from match_client import LocalMatch, check
from viewer import twix_observer

roles, here = map(Path, sys.argv[1:])
with tempfile.TemporaryDirectory() as working:
    output = Path(working)
    with LocalMatch(output, roles / "server/bin/simulator-server",
                    roles / "robot/bin/simulator-robot", hulks=1, opponents=1,
                    grouped=True, referee="automatic") as match:
        match.client.advance(50)
        try:
            with twix_observer(match.client, here / "packaged_viewer.sh",
                               "panels", output, {}):
                match.client.advance(500)
        except Exception:
            print((output / "twix.log").read_text(errors="replace")[-4000:], file=sys.stderr)
            raise
        check(match.client.advance(1)["tick"] == 551, "Lost match after viewer exit")
        match.stop()
        print("Isolated viewer joined at tick 50, inspected H1 and left the match running")
PY
