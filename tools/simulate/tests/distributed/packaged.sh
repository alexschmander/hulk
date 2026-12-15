#!/usr/bin/env bash
# Verify all three installed roles with no checkout or development runtimes.
set -euo pipefail

roles=$(realpath "${1:?pass the directory produced by distributed/package.py}")
here=$(dirname "$(realpath "$0")")
for role in server robot viewer; do
    (cd "$roles/$role" && sha256sum --quiet --check SHA256SUMS)
done
# This test uses the host's Linux userland and kernel. The package is the
# only project input. Binaries and data are read-only, output is temporary.
bwrap --unshare-pid --unshare-net --die-with-parent --clearenv \
    --ro-bind /usr /usr --symlink usr/bin /bin --symlink usr/lib /lib \
    --symlink usr/lib64 /lib64 --proc /proc --dev /dev --tmpfs /tmp \
    --setenv HOME /tmp --setenv PATH /usr/bin:/usr/sbin --setenv LANG C.UTF-8 \
    --ro-bind "$roles" /opt/roles --ro-bind "$here/match_client.py" /tmp/match_client.py \
    --chdir /tmp /bin/bash -eu -c '
    /opt/roles/viewer/bin/twix --help | grep -q -- --connect-simulator
    python3 -B -' <<'PY'
from pathlib import Path
import subprocess
import tomllib
from match_client import LocalMatch, check

root = Path("/opt/roles")
worker = root / "robot/bin/simulator-robot"
reference = tomllib.loads(subprocess.check_output(
    [worker, "--fingerprint", root / "server/match.toml"], text=True
))["reference"]
with LocalMatch(Path("test"), root / "server/bin/simulator-server",
                worker, hulks=1, opponents=1, reference=reference,
                grouped=True, referee="automatic", record=True) as test:
    frame = test.client.advance(500)
    check(frame["tick"] == 500, "Missed steps")
    for player in frame["players"]:
        check(all(player["build"][k] == v for k, v in reference.items()), "Wrong pins")
        check(player["status"]["recording"]["mcap_enabled"], "No MCAP")
    test.stop()
    print("Both pinned installed players advanced 500 ticks with MCAP, then stopped")
PY
