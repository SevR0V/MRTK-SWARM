#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Ground Station test tool (UDP) with fixed struct formats and safe flags.
- Ground->USV packet: '=Qfffffff' (36 bytes)
- Telemetry packet:   '=Qffffffff' (40 bytes)
- POLL: unsigned bytes (=BB) or b'\\xFF\\xBB'
"""
import argparse
import socket
import struct
import time
import math
from pathlib import Path

def import_packets(path_hint: str = None):
    import importlib.util, sys
    candidates = []
    if path_hint:
        candidates.append(Path(path_hint))
    candidates += [Path("packets.py"), Path(__file__).parent / "packets.py"]
    for p in candidates:
        if p.exists():
            spec = importlib.util.spec_from_file_location("packets", str(p))
            mod = importlib.util.module_from_spec(spec)
            sys.modules["packets"] = mod
            spec.loader.exec_module(mod)
            return mod
    import packets as mod
    return mod

def flags_to_list(v: int, n: int = 3):
    return [ (v >> i) & 1 for i in range(n) ]

def unpack_ground(packet: bytes):
    if len(packet) != 36:
        raise ValueError(f"Wrong ground->USV packet length: {len(packet)}")
    data = struct.unpack_from('=Qfffffff', packet)
    flags_raw = data[0]
    flags = flags_to_list(flags_raw, 3)
    return {
        "flags": flags,
        "id": data[1],
        "self_x": data[2],
        "self_y": data[3],
        "forward_thrust": data[4],
        "yaw_thrust": data[5],
        "target_x": data[6],
        "target_y": data[7],
    }

def unpack_telemetry(packet: bytes):
    if len(packet) != 40:
        raise ValueError(f"Wrong telemetry packet length: {len(packet)}")
    data = struct.unpack_from('=Qffffffff', packet)
    flags_raw = data[0]
    flags = flags_to_list(flags_raw, 3)
    return {
        "flags": flags,
        "id": data[1],
        "self_x": data[2],
        "self_y": data[3],
        "yaw": data[4],
        "target_x": data[5],
        "target_y": data[6],
        "next_point_x": data[7],
        "next_point_y": data[8],
    }

def build_ground_packet(packets, args):
    # Precompute flags locally (avoid numpy bitwise ops)
    if isinstance(args, dict):
        enable = int(args.get("enable", 0))
        swarm = int(args.get("swarm", 0))
        move_to_target = int(args.get("move_to_target", 0))
        get = lambda k, d=0.0: args.get(k, d)
    else:
        enable = int(getattr(args, "enable", 0))
        swarm = int(getattr(args, "swarm", 0))
        move_to_target = int(getattr(args, "move_to_target", 0))
        get = lambda k, d=0.0: float(getattr(args, k))
    data_flags = (enable << 0) | (swarm << 1) | (move_to_target << 2)
    values = [
        int(data_flags),
        float(get("usv_id", 0)),
        float(get("self_x", 0)),
        float(get("self_y", 0)),
        float(get("forward_thrust", 0)),
        float(get("yaw_thrust", 0)),
        float(get("target_x", 0)),
        float(get("target_y", 0)),
    ]
    return packets.pack_ground_to_usv(values, None)

def make_poll_sig(packets):
    if hasattr(packets, "POLL_PACKET"):
        return struct.pack('=BB', *(int(x) & 0xFF for x in packets.POLL_PACKET))
    return b'\\xFF\\xBB'

def send_loop(sock, dest, packets, args):
    t0 = time.time()
    next_tx = 0.0
    next_poll = 0.0
    poll_sig = make_poll_sig(packets)

    while True:
        t = time.time() - t0
        fwd = args.forward_thrust
        yaw = args.yaw_thrust
        if args.demo_wave:
            fwd = fwd + 0.2 * math.sin(2*math.pi*0.2*t)
            yaw = yaw + 0.2 * math.cos(2*math.pi*0.1*t)

        if t >= next_tx:
            cmd_args = argparse.Namespace(**vars(args))
            cmd_args.forward_thrust = fwd
            cmd_args.yaw_thrust = yaw
            pkt = build_ground_packet(packets, cmd_args)
            if len(pkt) != 36:
                raise RuntimeError(f"Ground->USV packet size {len(pkt)} != 36")
            sock.sendto(pkt, dest)
            next_tx = t + 1.0/args.cmd_rate

        if args.poll and t >= next_poll:
            sock.sendto(poll_sig, dest)
            sock.settimeout(0.2)
            try:
                data, _ = sock.recvfrom(1024)
                if len(data) == 40:
                    tel = unpack_telemetry(data)
                    print(f"[TELEMETRY] id={int(tel['id'])} "
                          f"pos=({tel['self_x']:.2f},{tel['self_y']:.2f}) "
                          f"yaw={tel['yaw']:.1f}° target=({tel['target_x']:.2f},{tel['target_y']:.2f}) "
                          f"flags={tel['flags']}")
            except socket.timeout:
                pass
            finally:
                sock.settimeout(None)
            next_poll = t + 1.0/args.poll_rate

def main():
    ap = argparse.ArgumentParser(description="Ground Station test tool (UDP)")
    ap.add_argument("--ip", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=9000)
    ap.add_argument("--packets-path", default=None)
    ap.add_argument("--usv-id", type=int, default=1)
    ap.add_argument("--self-x", type=float, default=0.0)
    ap.add_argument("--self-y", type=float, default=0.0)
    ap.add_argument("--forward-thrust", type=float, default=0.0)
    ap.add_argument("--yaw-thrust", type=float, default=0.0)
    ap.add_argument("--target-x", type=float, default=0.0)
    ap.add_argument("--target-y", type=float, default=0.0)
    ap.add_argument("--enable", action="store_true")
    ap.add_argument("--swarm", action="store_true")
    ap.add_argument("--move-to-target", action="store_true")
    ap.add_argument("--cmd-rate", type=float, default=10.0)
    ap.add_argument("--poll", action="store_true")
    ap.add_argument("--poll-rate", type=float, default=2.0)
    ap.add_argument("--demo-wave", action="store_true")
    args = ap.parse_args()

    packets = import_packets(args.packets_path)
    test_pkt = build_ground_packet(packets, args)
    if len(test_pkt) != 36:
        raise RuntimeError("Ground->USV packet must be 36 bytes")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = (args.ip, args.port)
    print(f"Sending to {dest}, cmd_rate={args.cmd_rate}Hz, poll={args.poll}")
    try:
        send_loop(sock, dest, packets, args)
    except KeyboardInterrupt:
        print("\\nStopped.")
    finally:
        sock.close()

if __name__ == "__main__":
    main()
