#!/usr/bin/env python3
"""Ground-station style checker for the IMU telemetry node.

Usage: copy lines from the Wokwi Serial Monitor into log.txt, then
    python3 verify_log.py log.txt

For every $...*CS sentence it recomputes the XOR checksum, flags corrupt
lines, detects dropped packets via the sequence number, and prints events.
"""
import sys

def xor_checksum(body: str) -> int:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return cs

def main(path: str) -> None:
    good = bad = missing = 0
    last_seq = None
    for line in open(path):
        line = line.strip()
        if not line.startswith("$") or "*" not in line:
            continue
        body, _, cs = line[1:].rpartition("*")
        try:
            ok = xor_checksum(body) == int(cs, 16)
        except ValueError:
            ok = False
        if not ok:
            bad += 1
            print(f"BAD CHECKSUM: {line}")
            continue
        fields = body.split(",")
        if fields[0] == "IMU":
            seq = int(fields[1])
            if last_seq is not None and seq != last_seq + 1:
                missing += seq - last_seq - 1
                print(f"GAP: seq {last_seq} -> {seq}")
            last_seq = seq
            good += 1
        elif fields[0] == "EVT":
            print(f"EVENT t={fields[1]} ms: {','.join(fields[2:])}")
    print(f"\nvalid IMU packets: {good} | corrupt: {bad} | missing: {missing}")

if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])