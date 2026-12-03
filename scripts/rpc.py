#!/usr/bin/env python3
"""Raw msgpack-RPC client for arduino-router (chassis firmware).
Usage: sudo python3 scripts/rpc.py <method> [args...]
"""
import socket, sys, msgpack

def main():
    method = sys.argv[1]
    args = []
    for a in sys.argv[2:]:
        try:
            args.append(int(a))
        except ValueError:
            args.append(a)
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.connect("/var/run/arduino-router.sock")
    s.sendall(msgpack.packb([0, 1, method, args], use_bin_type=True))
    s.settimeout(5)
    u = msgpack.Unpacker(raw=False)
    while True:
        data = s.recv(4096)
        if not data:
            print("NO_RESPONSE"); return
        u.feed(data)
        for m in u:
            print(m)
            return

main()
