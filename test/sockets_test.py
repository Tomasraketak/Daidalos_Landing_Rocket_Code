#!/usr/bin/env python3
"""gui/sockets.py must say what the board's netlist says about U33."""
import json
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "Ariadna_V2", "Examples", "Actuator_Console", "gui"))
from sockets import socket_label, socket_number, channel_of  # noqa: E402

with open(os.path.join(ROOT, "hardware", "Ariadna_V2", "Ariadna_V2_Netlist_2026-12-24.enet"),
          encoding="utf-8") as f:
    parts = json.load(f)["components"].values()
pins = next(p for p in parts if p.get("props", {}).get("Designator") == "U33")["pinInfoMap"]
# PCA9685PW: LED0..LED7 are pins 6..13, pin 14 is VSS, LED8..LED15 are pins 15..22
for ch in range(1, 16):
    pin = str(6 + ch if ch < 8 else 7 + ch)
    assert pins[pin]["net"] == socket_label(ch), (ch, pins[pin]["net"], socket_label(ch))
    assert socket_label(ch) == f"S{socket_number(ch)}" and channel_of(socket_number(ch)) == ch
print("sockets: GUI socket labels match the netlist")
