#include "ProtocolContract.h"
#include "SubtimC_SPI.h"

FrameRingBuffer txBuf;

void setup() {
  Serial.begin(115200);
  delay(1000);

  // --- TAHAP 1: UJI MANDIRI CRC16 ---
  const char *testStr = "123456789";
  uint16_t crcTest = calculateCRC16((const uint8_t *)testStr, 9);
  Serial.printf("[TAHAP 1] Hasil CRC16 '123456789' = 0x%04X ", crcTest);
  if (crcTest == 0x29B1) {
    Serial.println("(VALID!)");
  } else {
    Serial.println("(GAGAL! Harusnya 0x29B1)");
    while (1)
      ; // Berhenti jika CRC salah
  }

  // --- INISIALISASI SPI MASTER ---
  spiTx_init();

  // --- TAHAP 2: ISI 50 PAKET DUMMY KE RING BUFFER ---
  Serial.println("[TAHAP 2] Mengisi 50 paket dummy ke Ring Buffer...");
  for (uint16_t i = 0; i < 50; i++) {
    DataFrame f;
    f.sof[0] = 0xAA;
    f.sof[1] = 0x55;
    f.pkt_type = 0x01; // DATA
    f.session_id = 101;
    f.seq_num = i;
    f.total_chunks = 50;

    // Isi payload tiruan sepanjang 188 byte
    f.payload_len = 188;
    for (uint8_t b = 0; b < 188; b++) {
      f.payload[b] = (i + b) & 0xFF;
    }

    // Hitung CRC16 dari header (10 byte) + payload aktif
    f.crc16 = calculateCRC16((const uint8_t *)&f, 10 + f.payload_len);
    txBuf.push(&f);
  }
  Serial.println("Mulai mengirim paket via SPI...");
}

void loop() {
  // Kirim non-blocking dari ring buffer ke ESP32-3
  if (!txBuf.isEmpty()) {
    // Beri jeda kecil khusus saat testing agar kamu sempat mencabut kabel di
    // tengah jalan
    static uint32_t lastSend = 0;
    if (millis() - lastSend >= 100) { // 10 paket/detik (50 paket = 5 detik)
      lastSend = millis();
      spiTx_step(&txBuf);
      Serial.printf("Terkirim! Sisa antrean di Master: %d\n", txBuf.count());
    }
  }
}