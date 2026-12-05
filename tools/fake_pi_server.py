#!/usr/bin/env python3
"""Stand-in for the Pi's phone_bridge, to test the Android side without a Raspberry Pi.

Accepts the phone's WebSocket (PHONE_PI_INTERFACE.md, protocol v1), prints each message type,
checks the common fields, answers with time_sync_req (1 Hz) and pi_status (1 Hz), and prints
the estimated phone clock offset and message rates every 5 s.

    pip install websockets
    python tools/fake_pi_server.py --port 8765
    # then on the phone: long-press "Pi連携" and set ws://<this PC's IP>:8765/phone
"""
import argparse
import asyncio
import collections
import json
import sys
import time

import websockets

COMMON = ("v", "type", "seq", "t_unix_ms", "t_mono_ns", "map_epoch")


async def handle(ws):
    peer = ws.remote_address
    print(f"[connect] {peer}")
    counts = collections.Counter()
    offsets = []  # (rtt_ns, offset_ns)
    last_seq = None
    pose_dt_ms = collections.deque(maxlen=100)      # interval between pose observation times
    arcore_lag_ms = collections.deque(maxlen=100)   # t_mono_ns - arcore_ts_ns
    last_pose_mono = None
    stop = asyncio.Event()

    async def sender():
        sync_id = 0
        while not stop.is_set():
            sync_id += 1
            await ws.send(json.dumps({"v": 1, "type": "time_sync_req", "id": sync_id, "pi_t1_ns": time.time_ns()}))
            await ws.send(json.dumps({"v": 1, "type": "pi_status", "rtk": "fixed", "h_acc_m": 0.014, "sats": 24,
                                      "heading_source": "phone_compass", "mapped_obstacles": counts["obstacles"],
                                      "mapped_markers": 0}))
            await asyncio.sleep(1.0)

    async def reporter():
        t0 = time.monotonic()
        while not stop.is_set():
            await asyncio.sleep(5.0)
            dt = time.monotonic() - t0
            rates = ", ".join(f"{k} {v / dt:.1f}/s" for k, v in sorted(counts.items()))
            if pose_dt_ms:
                d = sorted(pose_dt_ms)
                print(f"[pose interval] median {d[len(d) // 2]:.0f} ms, min {d[0]:.0f}, max {d[-1]:.0f}")
            if arcore_lag_ms:
                d = sorted(arcore_lag_ms)
                print(f"[t_mono - arcore_ts] median {d[len(d) // 2]:.1f} ms, min {d[0]:.1f}, max {d[-1]:.1f}")
            best = min(offsets[-20:], default=None)
            off = f"offset {best[1] / 1e6:+.1f} ms (rtt {best[0] / 1e6:.1f} ms)" if best else "offset --"
            print(f"[rate] {rates} | {off}")

    tasks = [asyncio.create_task(sender()), asyncio.create_task(reporter())]
    try:
        async for text in ws:
            t2 = time.time_ns()
            msg = json.loads(text)
            kind = msg.get("type")
            counts[kind] += 1
            if kind == "time_sync_resp":
                t1 = msg["pi_t1_ns"]
                offsets.append((t2 - t1, (t1 + t2) // 2 - msg["phone_mono_ns"]))
                continue
            missing = [k for k in COMMON if k not in msg]
            if missing:
                print(f"[error] {kind} missing {missing}: {text[:200]}")
            seq = msg.get("seq")
            if last_seq is not None and seq is not None and seq != last_seq + 1:
                print(f"[warn] seq jump {last_seq} -> {seq}")
            last_seq = seq
            if kind == "pose":
                mono = msg["t_mono_ns"]
                if last_pose_mono is not None and mono <= last_pose_mono:
                    print(f"[warn] pose time not increasing: {(mono - last_pose_mono) / 1e6:+.1f} ms")
                if last_pose_mono is not None:
                    pose_dt_ms.append((mono - last_pose_mono) / 1e6)
                last_pose_mono = mono
                if msg.get("tracking") and msg.get("arcore_ts_ns"):
                    arcore_lag_ms.append((mono - msg["arcore_ts_ns"]) / 1e6)
            if kind == "hello":
                print(f"[hello] {json.dumps(msg, ensure_ascii=False)}")
            elif kind == "map_reset":
                print(f"[map_reset] epoch={msg['map_epoch']} reason={msg.get('reason')}")
            elif kind == "pose" and counts["pose"] % 50 == 1:
                print(f"[pose] {json.dumps(msg, ensure_ascii=False)}")
            elif kind == "markers" and msg.get("items"):
                print(f"[markers] {len(msg['items'])} items: {msg['items']}")
            elif kind == "obstacles" and msg.get("items"):
                print(f"[obstacles] {len(msg['items'])} items, first={msg['items'][0]}")
    except websockets.ConnectionClosed:
        pass
    finally:
        stop.set()
        for t in tasks:
            t.cancel()
        print(f"[disconnect] {peer} {dict(counts)}")


async def main():
    sys.stdout.reconfigure(encoding="utf-8")  # JSON is printed with ensure_ascii=False
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    args = ap.parse_args()
    async with websockets.serve(handle, args.host, args.port):
        print(f"listening on ws://{args.host}:{args.port}/phone")
        await asyncio.Future()


if __name__ == "__main__":
    asyncio.run(main())
