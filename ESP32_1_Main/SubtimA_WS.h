#pragma once
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <stddef.h>
#include <string.h>
#include "ProtocolContract.h"

// ESP32-1 membuka server pada port 81 dan meneruskan paket ke antrean UART.
static WebSocketsServer wsServer(81);
static FrameRingBuffer* wsTargetBuf = nullptr;
// Format di jaringan: header, payload aktif, lalu CRC 2 byte.
static constexpr size_t wsHeaderSize = offsetof(DataFrame, payload);
static constexpr size_t wsCrcSize = sizeof(DataFrame::crc16);
static constexpr size_t wsAckPayloadSize = 2;

inline void wsSendAck(uint8_t client, const DataFrame& received) {
    // Bentuk ACK dengan ID sesi, nomor urut, dan jumlah chunk dari paket masuk.
    DataFrame ack{};
    ack.sof[0] = 0xAA;
    ack.sof[1] = 0x55;
    ack.pkt_type = 0x02;
    ack.session_id = received.session_id;
    ack.seq_num = received.seq_num;
    ack.total_chunks = received.total_chunks;
    ack.payload_len = wsAckPayloadSize;
    ack.payload[0] = 0x01; // Bit 0 mengakui paket dengan seq_num ini.

    // Salin header dan dua byte bitmask ke buffer yang akan dikirim.
    constexpr size_t bodySize = wsHeaderSize + wsAckPayloadSize;
    uint8_t wire[bodySize + wsCrcSize];
    memcpy(wire, &ack, bodySize);
    // Hitung CRC dari header dan bitmask, lalu tulis byte rendah terlebih dahulu.
    const uint16_t crc = calculateCRC16(wire, bodySize);
    wire[bodySize] = static_cast<uint8_t>(crc);
    wire[bodySize + 1] = static_cast<uint8_t>(crc >> 8);
    // Kirim ACK sebagai pesan biner ke klien yang mengirim paket.
    wsServer.sendBIN(client, wire, sizeof(wire));
}

inline void onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t len) {
    // Proses pesan biner jika antrean tersedia dan pesan memuat minimal header dan CRC.
    if (type != WStype_BIN || wsTargetBuf == nullptr || payload == nullptr ||
        len < wsHeaderSize + wsCrcSize) {
        return;
    }

    // Baca header untuk memperoleh tipe paket dan jumlah byte payload aktif.
    DataFrame frame{};
    memcpy(&frame, payload, wsHeaderSize);
    const size_t bodySize = wsHeaderSize + frame.payload_len;
    // Terima DATA atau EOF_FIN dengan panjang payload yang sesuai ukuran pesan.
    if ((frame.pkt_type != 0x01 && frame.pkt_type != 0x03) ||
        frame.payload_len == 0 || frame.payload_len > sizeof(frame.payload) ||
        len != bodySize + wsCrcSize) {
        return;
    }

    // Salin payload aktif dan baca CRC little-endian tepat setelah payload.
    memcpy(frame.payload, payload + wsHeaderSize, frame.payload_len);
    frame.crc16 = static_cast<uint16_t>(payload[bodySize]) |
                  (static_cast<uint16_t>(payload[bodySize + 1]) << 8);
    // Validasi penanda awal dan CRC, lalu kirim ACK hanya jika paket masuk antrean.
    if (isFrameValid(&frame) && wsTargetBuf->push(&frame)) {
        wsSendAck(num, frame);
    }
}

inline void wsRx_init(FrameRingBuffer* buf) {
    // Aktifkan access point sebelum memulai server WebSocket.
    if (!WiFi.softAP("ESP32_BRIDGE_AP", "12345678")) {
        return;
    }
    // Simpan antrean tujuan, mulai server, dan daftarkan fungsi penangan pesan.
    wsTargetBuf = buf;
    wsServer.begin();
    wsServer.onEvent(onWsEvent);
}

inline void wsRx_step() {
    // Layani koneksi dan pesan WebSocket pada setiap iterasi loop utama jika server aktif.
    if (wsTargetBuf != nullptr) {
        wsServer.loop();
    }
}
