#!/usr/bin/env python3
"""Store Wi-Fi credentials and the micro-ROS agent address on the robot.

The password is read with getpass (not echoed, not stored on the PC, not
written to any file) and sent once over the USB serial link to the ESP32,
which saves it in its NVS flash.

    python tools/provision.py --port COM5
"""
from __future__ import annotations

import argparse
import getpass
import re
import socket
import sys

from esp_console import Console, quote


def lan_ip() -> str:
    """This PC's address on the LAN (no packet is sent by a UDP connect)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def scanned_ssids(con: Console) -> list[str]:
    """Exact network names the robot hears (the console escapes odd bytes as \\xNN)."""
    out = con.command("scan", timeout=15)
    names = []
    for m in re.finditer(r'^"((?:[^"\\]|\\x[0-9a-f]{2})*)"', out, re.M):
        raw = re.sub(r"\\x([0-9a-f]{2})", lambda h: chr(int(h.group(1), 16)), m.group(1))
        names.append(raw.encode("latin-1").decode("utf-8", "replace"))
    return names


def fix_near_miss(con: Console, typed: str) -> str | None:
    """If the router's name differs from what was typed only by spaces or case
    (e.g. a trailing space that Windows doesn't show), switch to the exact name.
    Only the SSID is changed: the password stays on the robot."""
    key = typed.strip().casefold()
    for name in scanned_ssids(con):
        if name != typed and name.strip().casefold() == key:
            if "OK" in con.command(f"wifi --ssid {quote(name)}"):
                return name
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="COM5")
    ap.add_argument("--agent-ip", help="micro-ROS agent address (default: this PC's LAN IP)")
    ap.add_argument("--agent-port", type=int, default=8888)
    ap.add_argument("--skip-wifi", action="store_true", help="only set the agent address")
    args = ap.parse_args()

    agent_ip = args.agent_ip or lan_ip()
    with Console(args.port) as con:
        if not args.skip_wifi:
            # Not .strip(): network names can really start or end with a space.
            ssid = input("Wi-Fi network name (SSID, 2.4 GHz): ").rstrip("\r\n")
            password = getpass.getpass("Wi-Fi password (hidden, empty for open network): ")
            out = con.command(f"wifi {quote(ssid)} {quote(password)}" if password else f"wifi {quote(ssid)}")
            del password
            if "OK" not in out:
                print("Robot rejected the Wi-Fi settings (name 1-32 bytes, password empty or 8-63 characters).",
                      file=sys.stderr)
                return 1
            print(f"Wi-Fi settings saved on the robot for '{ssid}'.")

        out = con.command(f"agent {agent_ip} {args.agent_port}")
        if "OK" not in out:
            print(out, file=sys.stderr)
            return 1
        print(f"micro-ROS agent set to {agent_ip}:{args.agent_port}.")
        print("Watching the connection for up to 20 s ...")
        try:
            con.read_until(r"connected to \"", 20)
            print("Wi-Fi connected.")
        except TimeoutError:
            fixed = None if args.skip_wifi else fix_near_miss(con, ssid)
            if fixed is None:
                print("No Wi-Fi connection yet: check the name/password (2.4 GHz only). "
                      "`scan` in ./scripts/monitor.ps1 lists the exact names the robot hears.")
                return 1
            print(f"The router's exact name is {fixed!r} (spacing/case differs from what you typed); switched to it.")
            try:
                con.read_until(r"connected to \"", 20)
                print("Wi-Fi connected.")
            except TimeoutError:
                print("Still no connection: the password may be wrong. Run this script again.")
                return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
