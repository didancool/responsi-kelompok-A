"""Mengirim file gambar dari Laptop 1 ke antrean ESP32-1 lewat WebSocket."""

import argparse
from binascii import crc_hqx
from hashlib import sha256
from pathlib import Path
from secrets import randbelow
from struct import Struct

DEFAULT_URL = "ws://192.168.4.1:81/"
CHUNK_SIZE = 188
MAX_CHUNKS = 65535
SOF = b"\xAA\x55"
DATA, ACK_MASK, EOF_FIN = 0x01, 0x02, 0x03
# Header 10 byte mengikuti DataFrame di ESP32. Field 16-bit memakai little-endian.
HEADER = Struct("<2sBHHHB")


def encode_frame(packet_type, session, sequence, total, payload):
    body = HEADER.pack(SOF, packet_type, session, sequence, total, len(payload))
    body += payload
    # CRC mencakup header dan payload aktif, lalu ditulis setelah payload.
    return body + crc_hqx(body, 0xFFFF).to_bytes(2, "little")


def send_and_wait_ack(ws, packet_type, session, sequence, total, payload):
    ws.send_binary(encode_frame(packet_type, session, sequence, total, payload))
    # Bit 0 ACK_MASK mengonfirmasi bahwa ESP32-1 telah mengantrekan frame ini.
    expected = encode_frame(ACK_MASK, session, sequence, total, b"\x01\x00")
    if ws.recv() != expected:
        raise RuntimeError(f"ACK invalid atau koneksi tertutup pada frame {sequence}.")


def main():
    parser = argparse.ArgumentParser(description="Kirim gambar ke ESP32-1")
    parser.add_argument("gambar", type=Path, help="lokasi file gambar")
    parser.add_argument("--url", default=DEFAULT_URL, help="alamat WebSocket ESP32-1")
    args = parser.parse_args()

    try:
        from websocket import WebSocketException, create_connection
    except ImportError:
        parser.exit(1, "Pasang dependensi dengan: python3 -m pip install websocket-client\n")

    try:
        # Batasi pembacaan karena total_chunks hanya memuat 16 bit.
        max_size = CHUNK_SIZE * MAX_CHUNKS
        with args.gambar.open("rb") as source:
            image = source.read(max_size + 1)
        if not 1 <= len(image) <= max_size:
            parser.error(f"Ukuran file harus antara 1 dan {max_size} byte.")

        total = (len(image) + CHUNK_SIZE - 1) // CHUNK_SIZE
        session = randbelow(65536)
        ws = create_connection(args.url, timeout=5)
        try:
            # Kirim byte asli file secara berurutan dan tunggu ACK setiap frame.
            for sequence, offset in enumerate(range(0, len(image), CHUNK_SIZE)):
                chunk = image[offset : offset + CHUNK_SIZE]
                send_and_wait_ack(ws, DATA, session, sequence, total, chunk)

            # EOF_FIN memakai nomor urut setelah DATA dan membawa digest SHA-256 mentah.
            send_and_wait_ack(ws, EOF_FIN, session, total, total, sha256(image).digest())
        finally:
            ws.close()
    except (OSError, WebSocketException, RuntimeError) as error:
        parser.exit(1, f"Pengiriman gagal: {error}\n")

    print(f"ESP32-1 mengantrekan {total} potongan gambar dan paket EOF_FIN.")


if __name__ == "__main__":
    main()
