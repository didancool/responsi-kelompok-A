#include "ProtocolContract.h"
#include "SubtimC_SPI.h"

FrameRingBuffer rxBuf;
uint16_t validCount = 0;

void setup() {
  Serial.begin(115200);
  // Tunggu sebentar agar USB CDC Serial S3 siap terbaca di PC
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0 < 2000))
    ;

  // Verifikasi CRC16 Tahap 1 di sisi S3 juga
  const char *testStr = "123456789";
  uint16_t crcTest = calculateCRC16((const uint8_t *)testStr, 9);
  Serial.printf("[S3 SLAVE] Cek CRC16 '123456789' = 0x%04X (%s)\n", crcTest,
                (crcTest == 0x29B1) ? "VALID" : "ERROR");

  spiRx_init();
  Serial.printf("[S3 SLAVE READY] FSPI Pins -> SCK:%d, MISO:%d, MOSI:%d, "
                "CS:%d, READY:%d\n",
                PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS,
                PIN_SPI_READY);
}

void loop() {
  // Polling non-blocking penerimaan SPI Slave
  spiRx_step(&rxBuf);

  // Ambil paket valid dari Ring Buffer dan tampilkan
  DataFrame inFrame;
  if (rxBuf.pop(&inFrame)) {
    validCount++;
    Serial.printf(
        "[TERIMA #%02d] Seq: %02d/%02d | Len: %d | CRC: 0x%04X (VALID)\n",
        validCount, inFrame.seq_num, inFrame.total_chunks - 1,
        inFrame.payload_len, inFrame.crc16);
  }
}