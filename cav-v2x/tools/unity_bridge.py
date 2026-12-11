#!/usr/bin/env python3
"""Tiny client for the ClaudeBridge TCP server: ub.py <cmd> [json-args]"""
import json, socket, sys

cmd = sys.argv[1]
args = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
with socket.create_connection(("127.0.0.1", 17932), timeout=30) as s:
    s.sendall((json.dumps({"cmd": cmd, "args": args}) + "\n").encode())
    buf = b""
    while not buf.endswith(b"\n"):
        chunk = s.recv(65536)
        if not chunk:
            break
        buf += chunk
print(json.dumps(json.loads(buf.decode().splitlines()[0]), indent=1)[:6000])
