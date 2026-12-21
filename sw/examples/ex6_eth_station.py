"""Example 6: a 10BASE-T station made of two lanes and the core (programs/rv/eth_host.s).
The host puts a frame in the core's memory; the core computes the FCS and feeds lane 1, which
Manchester-codes it. TD+ is wired to RD, so lane 0 receives the frame, checks the FCS in
hardware, and the core stores it. With AUTOREPLY = 1 a frame addressed to the station is sent
back to its sender by the core alone.
Run:  cd sw && python3 examples/ex6_eth_station.py"""
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tests"))
import test_cooperation as T

if __name__ == "__main__":
    t, k, mac, core, send, recv = T.eth_station(autoreply=1)
    frame = mac + bytes.fromhex("0a0b0c0d0e0f") + b"\x88\xb5" + b"ping to the core" + bytes(30)
    send(frame)
    for n in (1, 2):
        data, stat, count = recv()
        print(f"frame {count}: {len(data)} bytes, dst {data[:6].hex()} src {data[6:12].hex()} "
              f"FCS {'ok' if stat & 1 else 'BAD'}{', for this station' if stat & 2 else ''}")
    print("core:", k.core_status())
