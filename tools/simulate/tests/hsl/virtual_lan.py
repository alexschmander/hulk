"""One Linux host, separate controller and worker networks, a backend bridge."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from contextlib import ExitStack, contextmanager
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from collections.abc import Iterator
    from pathlib import Path

SERVER = "10.1.0.1:7600"
PLACEMENT = {
    "compute_a": ["hulks/1", "hulks/2", "hulks/4", "hulks/5"],
    "compute_b": [f"opponents/{i}" for i in range(1, 6)],
    "developer": ["hulks/3"],
}


def _ip(*args: str, prefix: tuple[str, ...] = ()) -> None:
    subprocess.run([*prefix, "ip", *args], check=True)  # noqa: S603


def _shape_link(
    interface: str, prefix: tuple[str, ...], delay_us: int, rate_mbit: int
) -> None:
    # Only shape the two ends of the veth we just created. Local traffic
    # to another player in this namespace stays on loopback.
    emulation = []
    if delay_us:
        emulation.extend(("delay", f"{delay_us}us"))
    if rate_mbit:
        emulation.extend(("rate", f"{rate_mbit}mbit"))
    if not emulation:
        return
    for ns, device in (((), interface), (prefix, "eth0")):
        command = [*ns, "tc", "qdisc", "add", "dev", device, "root", "netem"]
        subprocess.run([*command, *emulation], check=True)  # noqa: S603


@contextmanager
def hosts(
    exchange: Path, *, delay_us: int = 0, rate_mbit: int = 0
) -> Iterator[tuple[dict[str, list[str]], list[str]]]:
    """Build the virtual LAN only inside roundtrip.sh's private network."""
    parent = os.getenv("HSL_PARENT_NETWORK")
    if not parent or os.readlink("/proc/self/ns/net") == parent:
        msg = "Use roundtrip.sh --namespaces in a private network namespace"
        raise RuntimeError(msg)
    _ip("link", "set", "lo", "up")
    _ip("link", "add", "lan", "type", "bridge")
    _ip("address", "add", "10.1.0.1/24", "dev", "lan")
    _ip("link", "set", "lan", "up")
    unshare = shutil.which("unshare")
    if not unshare:
        msg = "Missing util-linux unshare"
        raise RuntimeError(msg)
    prefixes = {}
    addresses = {}
    with ExitStack() as stack:
        interfaces = {**PLACEMENT, "controller": []}
        for index, (host, players) in enumerate(interfaces.items(), 2):
            # Each worker group shares a private loopback. Holding stdin open
            # keeps the namespace alive until all the match children exit.
            child = stack.enter_context(
                subprocess.Popen(  # noqa: S603
                    [
                        unshare,
                        "--net",
                        sys.executable,
                        "-c",
                        "import sys\nprint('ready', flush=True)\n"
                        "sys.stdin.read()",
                    ],
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    text=True,
                )
            )
            if child.stdout.readline().strip() != "ready":
                msg = f"Unable to create the network namespace for {host}"
                raise RuntimeError(msg)
            prefix = (
                "nsenter",
                "--no-fork",
                f"--net=/proc/{child.pid}/ns/net",
                "--",
            )
            interface = f"host{index}"
            address = f"10.1.0.{index}"
            _ip(
                "link",
                "add",
                interface,
                "type",
                "veth",
                "peer",
                "name",
                "eth0",
                "netns",
                str(child.pid),
            )
            _ip("link", "set", interface, "master", "lan")
            _ip("link", "set", interface, "up")
            _ip("link", "set", "lo", "up", prefix=prefix)
            _ip(
                "address",
                "add",
                f"{address}/24",
                "brd",
                "+",
                "dev",
                "eth0",
                prefix=prefix,
            )
            _ip("link", "set", "eth0", "up", prefix=prefix)
            _shape_link(interface, prefix, delay_us, rate_mbit)
            addresses[host] = address
            if host == "controller":
                controller = list(prefix)
            for player in players:
                prefixes[player] = list(prefix)
        details = {
            "network": "single-host Linux network namespaces",
            "link_delay_us": delay_us,
            "link_rate_mbit": rate_mbit,
            "backend": SERVER,
            "addresses": addresses,
            "placement": PLACEMENT,
        }
        print(json.dumps(details), flush=True)
        (exchange / "virtual-lan.json").write_text(
            json.dumps(details, indent=2)
        )
        yield prefixes, controller
