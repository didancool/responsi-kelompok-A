#!/usr/bin/env python3
"""lora_tester.py - uji hop LoRa saja: laptop -> ESP32-3 -> E220 -> ESP32-4 -> laptop.

Menggantikan Laptop 1 + ESP32-1 + ESP32-2. Frame dikirim ke ESP32-3 lewat USB
seolah-olah datang dari SPI, lalu dirakit kembali dari USB ESP32-4.

Persiapan
---------
1. Flash ESP32-3 (spilora) dengan mode uji:
       ubah  #define LORA_TEST_USB 0  menjadi  1   di spilora.ino
   (atau compile dengan -DLORA_TEST_USB=1)
2. Flash ESP32-4 (ESP32_3_Transmitter) seperti biasa.
3. Pastikan kedua board mencetak  cfg=OK  dan nilai reg0/ch sama.
4. pip install pyserial

Contoh
------
    python tools/lora_tester.py --src COM3 --dst COM7 --file "sender py/hasil.jpg"
    python tools/lora_tester.py --src COM3 --file "sender py/hasil.jpg" --duration 20

Tanpa --dst, script hanya mengirim dan menampilkan log ESP32-3 (uji sisi kirim).
"""

import argparse
import re
import struct
import sys
import threading
import time
from binascii import crc_hqx
from hashlib import sha256
from pathlib import Path
from secrets import randbelow

SOF = b"\xAA\x55"
HEADER = struct.Struct("<2sBHHHB")      # sof, type, session, seq, total, len
DATA, ACK_MASK, EOF_FIN = 0x01, 0x02, 0x03
CRC_SIZE = 2
SHA256_SIZE = 32
MAX_PAYLOAD = 240
CREDIT_BYTE = 0x06                      # ACK dari ESP32-3 (mode LORA_TEST_USB)
ESP_LOG = re.compile(rb"\[ESP\][ -~]*\n")


def encode_frame(packet_type, session, sequence, total, payload):
    """Frame wire: header + payload aktif + CRC-16/CCITT-FALSE little-endian."""
    body = HEADER.pack(SOF, packet_type, session, sequence, total, len(payload)) + payload
    return body + crc_hqx(body, 0xFFFF).to_bytes(2, "little")


class TxLink:
    """Sambungan ke ESP32-3: kirim frame, terima kredit 0x06 + log teks."""

    def __init__(self, port, baud, verbose=True):
        from serial import Serial
        self.ser = Serial(port, baud, timeout=0.02)
        self.ser.reset_input_buffer()
        self.pending = 0
        self.text = bytearray()
        self.lock = threading.Lock()
        self.verbose = verbose
        self.lines = []

    def pump(self):
        """Baca semua yang tersedia; pisahkan byte kredit dari baris log."""
        n = self.ser.in_waiting
        data = self.ser.read(n) if n else self.ser.read(1)
        if not data:
            return
        for b in data:
            if b == CREDIT_BYTE:
                with self.lock:
                    self.pending += 1
            else:
                self.text.append(b)
        while True:
            idx = self.text.find(b"\n")
            if idx < 0:
                break
            line = bytes(self.text[:idx])
            del self.text[: idx + 1]
            s = line.decode("utf-8", "replace").strip()
            if s:
                self.lines.append(s)
                if self.verbose:
                    print(f"[ESP32-3] {s}", flush=True)
        if len(self.text) > 1024:          # buang fragmen tak berujung
            del self.text[:-1024]

    def send(self, frame, deadline):
        self.ser.write(frame)
        while True:
            with self.lock:
                if self.pending > 0:
                    self.pending -= 1
                    return
            self.pump()
            if time.monotonic() > deadline:
                raise TimeoutError(
                    "ESP32-3 tidak meng-ACK frame. Cek: LORA_TEST_USB=1? buffer penuh? port benar?"
                )

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


def read_frames(port, deadline, stop):
    """Generator frame valid dari USB ESP32-4 (sama seperti laptop2_receiver.py)."""
    pending = bytearray()
    log = bytearray()
    while not stop.is_set() and time.monotonic() < deadline:
        chunk = port.read(port.in_waiting or 1)
        if chunk:
            pending.extend(chunk)
            log.extend(chunk)
            for match in ESP_LOG.finditer(log):
                print(f"\n{match.group().decode(errors='replace').strip()}", flush=True)
            last_nl = log.rfind(b"\n")
            del log[: last_nl + 1]
            del log[:-512]

        while True:
            start = pending.find(SOF)
            if start == -1:
                pending[:] = SOF[:1] if pending.endswith(SOF[:1]) else b""
                break
            del pending[:start]
            if len(pending) < HEADER.size:
                break

            _, packet_type, session, sequence, total, size = HEADER.unpack_from(pending)
            if not 1 <= size <= MAX_PAYLOAD:
                del pending[0]
                continue
            body_size = HEADER.size + size
            frame_size = body_size + CRC_SIZE
            if len(pending) < frame_size:
                break

            crc = int.from_bytes(pending[body_size:frame_size], "little")
            if crc_hqx(pending[:body_size], 0xFFFF) != crc:
                del pending[0]
                continue

            payload = bytes(pending[HEADER.size:body_size])
            del pending[:frame_size]
            yield packet_type, session, sequence, total, payload


def main():
    ap = argparse.ArgumentParser(description="Uji hop LoRa ESP32-3 -> ESP32-4 tanpa SPI")
    ap.add_argument("--src", required=True, help="port USB ESP32-3 (mode LORA_TEST_USB), mis. COM3")
    ap.add_argument("--dst", help="port USB ESP32-4, mis. COM7 (opsional)")
    ap.add_argument("--file", required=True, type=Path, help="file yang dikirim")
    ap.add_argument("--chunk", type=int, default=188, help="ukuran payload (default 188, sama dengan produksi)")
    ap.add_argument("--src-baud", type=int, default=115200)
    ap.add_argument("--dst-baud", type=int, default=921600)
    ap.add_argument("--timeout", type=float, default=90.0, help="batas total detik (default 90)")
    ap.add_argument("--duration", type=float, default=20.0, help="lama uji kirim saja bila --dst tidak diberi")
    ap.add_argument("--out", type=Path, default=Path("hasil_terima.jpg"))
    ap.add_argument("--quiet", action="store_true", help="jangan cetak log board")
    args = ap.parse_args()

    try:
        from serial import Serial
    except ImportError:
        sys.exit("Pasang dulu:  python -m pip install pyserial")

    if not 1 <= args.chunk <= MAX_PAYLOAD:
        sys.exit(f"--chunk harus 1..{MAX_PAYLOAD}")

    image = args.file.read_bytes()
    if not image:
        sys.exit("File kosong.")
    total = (len(image) + args.chunk - 1) // args.chunk
    session = randbelow(65536)
    print(f"[info] {args.file} = {len(image)} byte -> {total} chunk + EOF, sesi {session}")
    print(f"[info] ESP32-3 @ {args.src} ({args.src_baud} bps)"
          + (f", ESP32-4 @ {args.dst} ({args.dst_baud} bps)" if args.dst else ""))

    stop = threading.Event()
    errors = []
    stats = {"frames": 0, "t_start": time.monotonic()}

    def tx_worker():
        tx = None
        try:
            tx = TxLink(args.src, args.src_baud, not args.quiet)
            deadline = time.monotonic() + args.timeout
            for seq, offset in enumerate(range(0, len(image), args.chunk)):
                frame = encode_frame(DATA, session, seq, total, image[offset:offset + args.chunk])
                tx.send(frame, deadline)
                stats["frames"] += 1
            tx.send(encode_frame(EOF_FIN, session, total, total, sha256(image).digest()), deadline)
            stats["frames"] += 1
            print(f"[info] semua {stats['frames']} frame masuk antrean ESP32-3", flush=True)
            while not stop.is_set():
                tx.pump()
                time.sleep(0.003)
        except Exception as exc:                       # noqa: BLE001
            errors.append(str(exc))
            stop.set()
        finally:
            if tx is not None:
                tx.close()

    threading.Thread(target=tx_worker, daemon=True).start()

    if not args.dst:
        time.sleep(args.duration)
        stop.set()
        print(f"[info] uji kirim selesai ({args.duration:.0f} s). "
              f"Cek [STAT] di serial ESP32-3 dan [ESP] di ESP32-4.")
        if errors:
            print(f"[gagal] {errors[0]}")
            sys.exit(1)
        return

    chunks = {}
    session_key = None
    expected_digest = None
    eof = False
    deadline = time.monotonic() + args.timeout

    with Serial(args.dst, args.dst_baud, timeout=0.1) as port:
        for ptype, sess, seq, tot, payload in read_frames(port, deadline, stop):
            is_data = ptype == DATA and seq < tot
            is_eof = ptype == EOF_FIN
            if tot == 0 or not (is_data or is_eof):
                continue

            if session_key is None:
                session_key = (sess, tot)
                print(f"[info] sesi diterima: ID {sess}, total {tot}", flush=True)
            elif (sess, tot) != session_key:
                if not is_data:
                    continue
                print(f"\n[info] ganti sesi: ID {sess}, total {tot}", flush=True)
                session_key = (sess, tot)
                chunks, expected_digest, eof = {}, None, False

            if is_data:
                if seq not in chunks:
                    chunks[seq] = payload
                    if len(chunks) % 16 == 0 or len(chunks) == tot:
                        print(f"\r[progress] {len(chunks)}/{tot} chunk", end="", flush=True)
            else:
                eof = True
                if len(payload) == SHA256_SIZE:
                    expected_digest = payload

            if eof and len(chunks) == tot:
                break

    stop.set()
    time.sleep(0.05)                     # beri kesempatan thread TX menutup port

    if session_key is None:
        print("\n[gagal] tidak ada frame valid diterima dari ESP32-4")
        if errors:
            print(f"[gagal] {errors[0]}")
        sys.exit(1)

    tot = session_key[1]
    if not eof or len(chunks) != tot:
        print(f"\n[gagal] tidak lengkap: {len(chunks)}/{tot} chunk, "
              f"EOF={'ya' if eof else 'tidak'}")
        if errors:
            print(f"[gagal] {errors[0]}")
        sys.exit(1)

    data = b"".join(chunks[i] for i in range(tot))
    digest = sha256(data)
    elapsed = time.monotonic() - stats["t_start"]
    rate = len(data) / elapsed / 1024 if elapsed > 0 else 0

    if expected_digest is not None and digest.digest() != expected_digest:
        print("\n[gagal] SHA-256 tidak cocok dengan EOF_FIN")
        sys.exit(1)

    args.out.write_bytes(data)
    print(f"\n[sukses] {len(data)} byte -> {args.out}")
    print(f"[sukses] SHA-256 {digest.hexdigest()}")
    print(f"[info] {elapsed:.2f} s, {rate:.2f} KB/s, {stats['frames']} frame dikirim")


if __name__ == "__main__":
    main()
