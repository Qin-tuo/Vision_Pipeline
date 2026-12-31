#!/usr/bin/env python3
"""Verify VP01 Eth UDP/TCP framing, big-endian header, fragment reassembly, and IEEE CRC32."""
import argparse
import socket
import struct
import time
import zlib

MAGIC = 0x56503031
HDR_FMT = "!IBBBBQQHHII"
HDR_SIZE = struct.calcsize(HDR_FMT)
assert HDR_SIZE == 36


def verify_crc(hdr_bytes: bytes, payload: bytes, expected_crc: int) -> bool:
    zeroed = hdr_bytes[:32] + b"\x00\x00\x00\x00"
    calc = zlib.crc32(payload, zlib.crc32(zeroed)) & 0xFFFFFFFF
    return calc == expected_crc


def recv_exact(conn: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            return b""
        buf.extend(chunk)
    return bytes(buf)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--proto", choices=["udp", "tcp"], required=True)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--duration", type=float, default=10.0)
    args = ap.parse_args()

    packets = 0
    crc_errors = 0
    magic_errors = 0
    meta_packets = 0
    keyframes = 0
    codecs = set()
    frags = {}
    frames = 0
    total_bytes = 0
    deadline = time.monotonic() + args.duration

    if args.proto == "udp":
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        s.bind((args.host, args.port))
        s.settimeout(0.5)
        while time.monotonic() < deadline:
            try:
                data, _ = s.recvfrom(65536)
            except socket.timeout:
                continue
            if len(data) < HDR_SIZE:
                magic_errors += 1
                continue
            hdr = data[:HDR_SIZE]
            payload = data[HDR_SIZE:]
            magic, ver, cam_id, stype, flags, seq, pts, fidx, ftot, plen, crc = struct.unpack(HDR_FMT, hdr)
            if magic != MAGIC or plen != len(payload):
                magic_errors += 1
                continue
            if not verify_crc(hdr, payload, crc):
                crc_errors += 1
                continue
            packets += 1
            total_bytes += len(data)
            codecs.add(stype)
            if stype == 4:
                meta_packets += 1
            else:
                key = (cam_id, stype, seq)
                entry = frags.setdefault(key, {"total": ftot, "parts": {}, "key": bool(flags & 1)})
                entry["parts"][fidx] = payload
                if len(entry["parts"]) == entry["total"]:
                    frames += 1
                    if entry["key"]:
                        keyframes += 1
                    del frags[key]
        s.close()
    else:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((args.host, args.port))
        srv.listen(1)
        srv.settimeout(args.duration)
        conn, _ = srv.accept()
        conn.settimeout(1.0)
        while time.monotonic() < deadline:
            try:
                hdr = recv_exact(conn, HDR_SIZE)
                if not hdr:
                    break
                magic, ver, cam_id, stype, flags, seq, pts, fidx, ftot, plen, crc = struct.unpack(HDR_FMT, hdr)
                if magic != MAGIC:
                    magic_errors += 1
                    break
                payload = recv_exact(conn, plen)
                if len(payload) != plen:
                    break
            except socket.timeout:
                continue
            if not verify_crc(hdr, payload, crc):
                crc_errors += 1
                continue
            packets += 1
            total_bytes += HDR_SIZE + plen
            codecs.add(stype)
            if stype == 4:
                meta_packets += 1
            else:
                frames += 1
                if flags & 1:
                    keyframes += 1
        conn.close()
        srv.close()

    print(f"ETH_RX proto={args.proto} packets={packets} frames={frames} keyframes={keyframes} "
          f"meta_packets={meta_packets} bytes={total_bytes} codecs={sorted(codecs)} "
          f"crc_errors={crc_errors} magic_errors={magic_errors}")


if __name__ == "__main__":
    main()
