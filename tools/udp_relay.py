"""Native UDP relay for the micro-ROS agent on Docker Desktop (Windows).

Why: Docker Desktop forwards UDP that arrives on the PC's LAN address through
a user-space proxy. Measured with a UDP echo container (2,000 probes, 250 ms
budget): median 2-15 ms with spikes to 97-231 ms, against 0.2 ms for a native
Windows socket. Its localhost path is far steadier. Kernel UDP forwarding is a
Mac-only Docker Desktop setting, so on Windows this relay takes the LAN hop:
the robot talks to this process, and this process talks to the agent over
localhost.

    robot --Wi-Fi--> PC:8888 (this relay) --localhost--> agent container:8889

Each robot address (IP:port, one per micro-ROS session) gets its own upstream
socket, so the agent's replies go back to the right sender. Idle mappings are
dropped after IDLE_S seconds.

Usage: python tools/udp_relay.py [--listen 0.0.0.0:8888] [--agent 127.0.0.1:8889]
"""
from __future__ import annotations

import argparse
import selectors
import socket
import time

IDLE_S = 120.0


def addr(text: str) -> tuple[str, int]:
    host, port = text.rsplit(":", 1)
    return host, int(port)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--listen", type=addr, default=("0.0.0.0", 8888))
    ap.add_argument("--agent", type=addr, default=("127.0.0.1", 8889))
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    sel = selectors.DefaultSelector()
    front = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    front.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
    front.bind(args.listen)
    front.setblocking(False)
    sel.register(front, selectors.EVENT_READ, None)

    upstream: dict[tuple[str, int], socket.socket] = {}  # robot address -> socket to agent
    last_seen: dict[tuple[str, int], float] = {}
    log = (lambda *_: None) if args.quiet else (lambda *a: print(time.strftime("%H:%M:%S"), *a, flush=True))
    log(f"relay {args.listen[0]}:{args.listen[1]} -> agent {args.agent[0]}:{args.agent[1]}")

    next_sweep = time.monotonic() + 10
    while True:
        for key, _ in sel.select(timeout=1.0):
            if key.data is None:  # from a robot
                try:
                    data, src = front.recvfrom(65535)
                except (BlockingIOError, ConnectionResetError):
                    continue
                up = upstream.get(src)
                if up is None:
                    up = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    up.connect(args.agent)
                    up.setblocking(False)
                    sel.register(up, selectors.EVENT_READ, src)
                    upstream[src] = up
                    log(f"new client {src[0]}:{src[1]} ({len(upstream)} active)")
                last_seen[src] = time.monotonic()
                try:
                    up.send(data)
                except OSError:
                    pass  # agent restarting: the robot's own retries cover it
            else:  # from the agent, for robot key.data
                src = key.data
                try:
                    data = key.fileobj.recv(65535)
                    front.sendto(data, src)
                except (BlockingIOError, ConnectionResetError, OSError):
                    continue
        now = time.monotonic()
        if now >= next_sweep:
            next_sweep = now + 10
            for src in [s for s, t in last_seen.items() if now - t > IDLE_S]:
                sock = upstream.pop(src)
                sel.unregister(sock)
                sock.close()
                del last_seen[src]
                log(f"dropped idle client {src[0]}:{src[1]}")


if __name__ == "__main__":
    main()
