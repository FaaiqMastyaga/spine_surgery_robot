#!/usr/bin/env python3
"""Stand-in for IntraopPlanner on the robot link, for bench tests. Standard library only.

    fake_slicer_client.py <host> <port> [--align X,Y,Z DX,DY,DZ LENGTH_MM] [--drb drb_globus]
                          [--sha HEX | --drb-file PATH] [--segment L4-R] [--after S]
                          [--retract-after S] [--stop-after S] [--quiet-after S]

Connects, sends hello, pings every 0.5 s and prints every line it receives. --align sends one
align (entry and direction in the DRB frame, mm) --after seconds after connecting. --quiet-after
stops pinging (the bridge should time the link out); Ctrl-C drops the link.
"""
import argparse
import hashlib
import json
import socket
import sys
import time


def triple(text):
    values = [float(v) for v in text.split(',')]
    if len(values) != 3:
        raise argparse.ArgumentTypeError('need three comma-separated numbers')
    return values


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('host')
    ap.add_argument('port', type=int)
    ap.add_argument('--align', nargs=3, metavar=('ENTRY_MM', 'DIRECTION', 'LENGTH_MM'))
    ap.add_argument('--drb', default='drb_globus')
    ap.add_argument('--sha', default='')
    ap.add_argument('--drb-file', help='compute --sha from this .aimtool file')
    ap.add_argument('--segment', default='L4-R')
    ap.add_argument('--after', type=float, default=1.0)
    ap.add_argument('--retract-after', type=float)
    ap.add_argument('--stop-after', type=float)
    ap.add_argument('--quiet-after', type=float)
    args = ap.parse_args()

    sha = args.sha
    if args.drb_file:
        with open(args.drb_file, 'rb') as f:
            sha = hashlib.sha256(f.read()).hexdigest()

    sock = socket.create_connection((args.host, args.port), timeout=3.0)
    sock.settimeout(0.05)
    t0 = time.monotonic()

    def send(msg):
        line = json.dumps(msg, separators=(',', ':'))
        print(f'{time.monotonic() - t0:7.2f} >> {line}', flush=True)
        sock.sendall(line.encode() + b'\n')

    send({'type': 'hello', 'protocol': 1, 'client': 'fake_slicer_client'})
    pending = []
    if args.align:
        entry, direction, length = triple(args.align[0]), triple(args.align[1]), float(args.align[2])
        pending.append((args.after, {'type': 'align', 'id': 'a1', 'segment': args.segment, 'drb_tool': args.drb,
                                     'drb_file_sha256': sha, 'entry_mm': entry, 'direction': direction,
                                     'length_mm': length, 'mode': 'hold'}))
    if args.retract_after is not None:
        pending.append((args.retract_after, {'type': 'retract', 'id': 'r1'}))
    if args.stop_after is not None:
        pending.append((args.stop_after, {'type': 'stop', 'id': 's1'}))
    pending.sort(key=lambda item: item[0])

    buf, last_ping = b'', 0.0
    try:
        while True:
            now = time.monotonic() - t0
            while pending and now >= pending[0][0]:
                send(pending.pop(0)[1])
            if now - last_ping >= 0.5 and (args.quiet_after is None or now < args.quiet_after):
                sock.sendall(b'{"type":"ping"}\n')  # not echoed: too chatty
                last_ping = now
            try:
                data = sock.recv(65536)
            except socket.timeout:
                continue
            if not data:
                print(f'{now:7.2f} -- link closed by the bridge', flush=True)
                return 0
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                print(f'{now:7.2f} << {line.decode(errors="replace")}', flush=True)
    except KeyboardInterrupt:
        return 0
    finally:
        sock.close()


if __name__ == '__main__':
    sys.exit(main())
