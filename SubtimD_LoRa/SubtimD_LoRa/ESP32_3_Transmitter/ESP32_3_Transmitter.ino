// ESP32_4_Main.ino -- Board 4 (Subtim D, LoRa RX) : LoRa W-16 -> USB -> Laptop 2
// Memakai ProtocolContract.h dan SubtimD_LoRa.h VERSI RECEIVER milik tim (satu folder).
//
// PENTING: Serial (USB) adalah jalur DATA BINER ke Laptop 2. Baud 921600 (sama dengan
// laptop2_receiver.py). Satu-satunya teks yang boleh dikirim adalah baris status "[ESP] ..."
// di antara frame (LORA_DEBUG), yang ditampilkan oleh laptop2_receiver.py.
//
// Format ke Laptop 2 (sesuai Bab 5 modul): tiap frame dikirim apa adanya
//   [sof 2][type 1][session 2][seq 2][total 2][len 1][payload len][crc16 2, little-endian]
// Frame dikirim sesuai urutan kedatangan. Karena ada kirim ulang selektif, urutan bisa tidak
// berurutan; laptop2_receiver.py HARUS menyusun ulang berdasarkan seq_num, dan menganggap
// pkt_type 0x03 (EOF_FIN) sebagai penanda akhir (seq_num EOF = total_chunks).
#include "ProtocolContract.h"
#include "SubtimD_LoRa.h"

// Konfigurasi modul LoRa E220 langsung dari main (harus sama dengan ESP32-3 Sender)
#define LORA_CFG_AIR_RATE  LORA_AIR_62K5   // 62.5 kbps (UART tetap 115200 bps)
#define LORA_CFG_CHANNEL   0x48            // Channel 72 -> 922.125 MHz
#define LORA_CFG_ADDR      0x0000          // ADDH/ADDL
#define LORA_CFG_POWER     LORA_PWR_22DBM  // 22 dBm

#define LORA_DEBUG 1      // 1 = kirim status tiap 2 detik, 0 = matikan

FrameRingBuffer buf4;

void setup() {
  // WAJIB sebelum begin(): tanpa ini availableForWrite() maksimal 128 byte, frame 200 byte
  // tidak pernah keluar, antrean penuh, dan ACK window tidak pernah lengkap.
  Serial.setTxBufferSize(2048);
  Serial.begin(921600);   // Jalur USB ke Laptop 2
  loraRx_init(LORA_CFG_AIR_RATE, LORA_CFG_CHANNEL, LORA_CFG_ADDR, LORA_CFG_POWER);
#if LORA_DEBUG
  Serial.printf("[ESP] E220 cfg=%s rlen=%u reg0=0x%02X ch=0x%02X aux=%d\n",
                loraStats.cfgOk ? "OK" : "FAIL",
                loraStats.cfgRespLen, loraStats.cfgReg0, loraStats.cfgChan,
                digitalRead(LORA_AUX_PIN));
#endif
}

void loop() {
  loraRx_step(&buf4);     // baca LoRa, simpan ke ring buffer, kirim ACK_MASK

  // Kirim 1 frame ke USB hanya jika buffer TX USB cukup ruang (tidak memblokir loop LoRa)
  if (!buf4.isEmpty()) {
    const DataFrame& f = buf4.slots[buf4.tail];
    uint16_t n = (uint16_t)10 + f.payload_len;
    if (Serial.availableForWrite() >= n + 2) {
      uint8_t out[sizeof(DataFrame)];
      memcpy(out, &f, n);
      out[n]     = f.crc16 & 0xFF;
      out[n + 1] = f.crc16 >> 8;
      Serial.write(out, n + 2);          // satu write per frame
      DataFrame dummy;
      buf4.pop(&dummy);                  // buang dari antrean setelah terkirim
    }
  }

#if LORA_DEBUG
  static uint32_t lastStat = 0;
  if (millis() - lastStat >= 2000) {
    char s[224];
    int len = snprintf(s, sizeof(s),
      "[ESP] rx=%lu ok=%lu uniq=%lu dup=%lu full=%lu old=%lu bad=%lu ack=%lu part=%lu idle=%lu auxF=%lu base=%u mask=0x%04X antre=%u aux=%d cfg=%d\n",
      (unsigned long)loraStats.rxBytes, (unsigned long)loraStats.okFrames,
      (unsigned long)loraStats.uniqFrames, (unsigned long)loraStats.dupFrames,
      (unsigned long)loraStats.fullDrops, (unsigned long)loraStats.oldFrames,
      (unsigned long)loraStats.badFrames, (unsigned long)loraStats.acksSent,
      (unsigned long)loraStats.partialAcks, (unsigned long)loraStats.idleAcks,
      (unsigned long)loraStats.auxForced,
      (unsigned)loraStats.ackBase, (unsigned)loraStats.ackMask,
      (unsigned)buf4.count(), digitalRead(LORA_AUX_PIN), loraStats.cfgOk ? 1 : 0);
    if (Serial.availableForWrite() >= len) {
      Serial.write((const uint8_t*)s, len);
      lastStat = millis();
    }
  }
#endif
}