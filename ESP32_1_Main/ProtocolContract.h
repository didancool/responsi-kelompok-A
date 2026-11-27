#pragma once
#include <Arduino.h>
#include <esp_rom_crc.h>

// 1. STRUKTUR PAKET BINER TETAP (Maksimal 200 Byte = 1x Sub-Packet E220)
#pragma pack(push, 1)
struct DataFrame {
    uint8_t  sof[2];        // Penanda awal paket: 0xAA, 0x55
    uint8_t  pkt_type;      // 0x01: DATA, 0x02: ACK_MASK, 0x03: EOF_FIN
    uint16_t session_id;    // ID unik sesi pengiriman gambar
    uint16_t seq_num;       // Nomor urut chunk (0 .. total_chunks - 1)
    uint16_t total_chunks;  // Total seluruh chunk gambar
    uint8_t  payload_len;   // Panjang byte aktif di payload (1 .. 188)
    uint8_t  payload[188];  // Potongan biner gambar (atau 2-byte uint16_t ack_mask)
    uint16_t crc16;         // CRC-16/CCITT-FALSE dari sof[0] s/d payload[payload_len-1]
};
#pragma pack(pop)

// 2. ANTREAN RING BUFFER STATIS (128 Slot = +/- 25.6 KB SRAM)
#define RB_SIZE 128

struct FrameRingBuffer {
    DataFrame slots[RB_SIZE];
    uint8_t head = 0, tail = 0;

    uint8_t count() const { return (head - tail) & (RB_SIZE - 1); }
    bool isFull()   const { return count() >= (RB_SIZE - 1); }
    bool isEmpty()  const { return head == tail; }

    bool push(const DataFrame* f) {
        if (isFull()) return false;
        slots[head] = *f;
        head = (head + 1) & (RB_SIZE - 1);
        return true;
    }

    bool pop(DataFrame* out) {
        if (isEmpty()) return false;
        *out = slots[tail];
        tail = (tail + 1) & (RB_SIZE - 1);
        return true;
    }
};

// 3. FUNGSI VALIDASI CRC16 HARDWARE ROM ESP32
inline uint16_t calculateCRC16(const uint8_t* data, size_t len) {
    return (uint16_t)~esp_rom_crc16_be(0x0000, data, len);
}

inline bool isFrameValid(const DataFrame* f) {
    if (f->sof[0] != 0xAA || f->sof[1] != 0x55) return false;
    if (f->payload_len == 0 || f->payload_len > 188) return false;
    uint16_t calc = calculateCRC16((const uint8_t*)f, 10 + f->payload_len);
    return (calc == f->crc16);
}
