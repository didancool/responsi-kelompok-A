"""Merakit gambar dari stream serial USB ESP32-4."""

import argparse
from binascii import crc_hqx
from hashlib import sha256
from pathlib import Path
from re import compile as regex
from struct import Struct

BAUD_RATE = 921600
SOF = b"\xAA\x55"
DATA, EOF_FIN = 0x01, 0x03
CHUNK_SIZE = 240
SHA256_SIZE = 32
CRC_SIZE = 2
HEADER = Struct("<2sBHHHB")
ESP_LOG = regex(rb"\[ESP\][ -~]*\n")


def read_frames(port):
    """Membaca stream dan menghasilkan frame yang sudah lolos CRC."""
    pending = bytearray()
    log = bytearray()
    while True:
        # Baca yang sudah tersedia saja, agar tidak menunggu 4096 byte terkumpul
        chunk = port.read(port.in_waiting or 1)
        if chunk:
            pending.extend(chunk)
            log.extend(chunk)
            for match in ESP_LOG.finditer(log):
                print(f"\n{match.group().decode().strip()}", flush=True)
            last_newline = log.rfind(b"\n")
            del log[:last_newline + 1]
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
            if not 1 <= size <= CHUNK_SIZE:
                del pending[0]
                continue
            body_size = HEADER.size + size
            frame_size = body_size + CRC_SIZE
            if len(pending) < frame_size:
                break

            crc = int.from_bytes(pending[body_size:frame_size], "little")
            # Sama dengan ~esp_rom_crc16_be(0, ...) di ESP32 (CRC-16/CCITT-FALSE)
            if crc_hqx(pending[:body_size], 0xFFFF) != crc:
                del pending[0]
                continue
            payload = bytes(pending[HEADER.size:body_size])
            del pending[:frame_size]
            yield packet_type, session, sequence, total, payload


def receive_image(port):
    session_key = None
    chunks = {}
    expected_digest = None
    eof_received = False

    for packet_type, session, sequence, total, payload in read_frames(port):
        is_data = packet_type == DATA and sequence < total
        is_eof = packet_type == EOF_FIN
        if total == 0 or not (is_data or is_eof):
            continue

        if session_key is None:
            session_key = (session, total)
            print(f"[info] Sesi baru terdeteksi (ID: {session}, Total chunk: {total})", flush=True)
        if (session, total) != session_key:
            if not is_data:
                continue
            print(f"\n[info] Ganti ke sesi baru (ID: {session}, Total chunk: {total})", flush=True)
            session_key = (session, total)
            chunks, expected_digest, eof_received = {}, None, False

        if is_data:
            if sequence not in chunks:
                chunks[sequence] = payload
                print(f"\r[progress] Diterima {len(chunks)}/{total} chunk...", end="", flush=True)
            elif chunks[sequence] != payload:
                raise ValueError(f"Isi potongan {sequence} berbeda pada paket ulang.")
        else:
            eof_received = True
            if len(payload) == SHA256_SIZE:
                if expected_digest is not None and expected_digest != payload:
                    raise ValueError("SHA-256 berbeda pada paket EOF_FIN ulang.")
                expected_digest = payload

        if eof_received and len(chunks) == total:
            print()  # Baris baru setelah progress
            image = b"".join(chunks[index] for index in range(total))
            actual_digest = sha256(image).digest()
            if expected_digest is not None and actual_digest != expected_digest:
                raise ValueError("SHA-256 tidak cocok. Gambar gagal diverifikasi.")
            return image, actual_digest.hex()


def main():
    parser = argparse.ArgumentParser(description="Terima gambar dari ESP32-4 lewat USB")
    parser.add_argument("-p", "--port", required=True, help="Port serial ESP32-4 (misal: COM7)")
    parser.add_argument("-o", "--output", type=Path, default=Path("hasil_terima.jpg"), help="Nama file hasil")
    args = parser.parse_args()

    try:
        from serial import Serial, SerialException
    except ImportError:
        parser.exit(1, "Pasang dependensi dengan: python -m pip install pyserial\n")

    try:
        with Serial(args.port, BAUD_RATE, timeout=0.1) as port:
            print(f"[info] Menunggu gambar dari {args.port} @ {BAUD_RATE} baud...", flush=True)
            image, digest_hex = receive_image(port)

        args.output.write_bytes(image)
    except (OSError, SerialException, ValueError) as error:
        parser.exit(1, f"\n[error] Penerimaan gagal: {error}\n")
    except KeyboardInterrupt:
        parser.exit(130, "\n[info] Penerimaan dihentikan.\n")

    print(f"[sukses] Gambar disimpan ke '{args.output}' ({len(image)} byte).")
    print(f"[sukses] SHA-256: {digest_hex}")


if __name__ == "__main__":
    main()