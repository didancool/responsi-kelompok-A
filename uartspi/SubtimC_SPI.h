#pragma once

#include "ProtocolContract.h"
#include <SPI.h>
#include <driver/spi_slave.h>
#include <esp_heap_caps.h>

// Pinout standar ESP32 DevKit V1 (VSPI)
#define SPI_SLAVE_HOST VSPI_HOST
#define PIN_SPI_SCK    18
#define PIN_SPI_MISO   19
#define PIN_SPI_MOSI   23
#define PIN_SPI_CS     5
#define PIN_SPI_READY  21 // Flow control: Output di Slave (ESP32-3), Input di Master (ESP32-2)

// =========================================================================
// BAGIAN 1: MASTER SENDER (Dipanggil oleh ESP32-2)
// =========================================================================
inline void spiTx_init() {
  pinMode(PIN_SPI_CS, OUTPUT);
  digitalWrite(PIN_SPI_CS, HIGH);
  pinMode(PIN_SPI_READY, INPUT);

  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS);
  Serial.printf("[SPI TX INIT] Master siap (SCK:%d, MISO:%d, MOSI:%d, CS:%d, RDY:%d)\n",
                PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS, PIN_SPI_READY);
}

inline void spiTx_step(FrameRingBuffer *buf) {
  // Jangan kirim jika buffer kosong atau ESP32-3 (Slave) sedang menahan (HIGH)
  if (buf->isEmpty() || digitalRead(PIN_SPI_READY) == HIGH) {
    return;
  }

  DataFrame txFrame;
  if (!buf->pop(&txFrame)) {
    return;
  }

  // Gunakan 1 MHz agar stabil melewati kabel jumper dupont
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_SPI_CS, LOW);
  delayMicroseconds(5); // Beri jeda singkat agar DMA Slave siap menangkap CS LOW
  SPI.transferBytes((uint8_t *)&txFrame, nullptr, sizeof(DataFrame));
  delayMicroseconds(5);
  digitalWrite(PIN_SPI_CS, HIGH);
  SPI.endTransaction();
}

// =========================================================================
// BAGIAN 2: SLAVE RECEIVER (Dipanggil oleh ESP32-3 - Driver DMA ESP-IDF)
// =========================================================================
static uint8_t *spiSlaveRxBuf = nullptr;
static spi_slave_transaction_t spiSlaveTrans;

inline void spiRx_init() {
  pinMode(PIN_SPI_READY, OUTPUT);
  digitalWrite(PIN_SPI_READY, LOW);

  // Alokasi buffer khusus memori DMA (32-bit aligned, ukuran kelipatan 4 byte)
  size_t dmaBufSize = (sizeof(DataFrame) + 3) & ~3;
  spiSlaveRxBuf = (uint8_t *)heap_caps_malloc(dmaBufSize, MALLOC_CAP_DMA);
  if (spiSlaveRxBuf == nullptr) {
    Serial.println("[SPI RX ERR] Gagal alokasi memori DMA!");
    return;
  }
  memset(spiSlaveRxBuf, 0, dmaBufSize);

  spi_bus_config_t buscfg = {};
  buscfg.mosi_io_num = PIN_SPI_MOSI;
  buscfg.miso_io_num = PIN_SPI_MISO;
  buscfg.sclk_io_num = PIN_SPI_SCK;
  buscfg.quadwp_io_num = -1;
  buscfg.quadhd_io_num = -1;
  buscfg.max_transfer_sz = dmaBufSize;

  spi_slave_interface_config_t slvcfg = {};
  slvcfg.mode = 0; // SPI_MODE0
  slvcfg.spics_io_num = PIN_SPI_CS;
  slvcfg.queue_size = 4;
  slvcfg.flags = 0;

  // Inisialisasi SPI Slave dengan DMA otomatis
  esp_err_t errInit = spi_slave_initialize(SPI_SLAVE_HOST, &buscfg, &slvcfg, SPI_DMA_CH_AUTO);
  Serial.printf("[SPI RX INIT] Slave init: %s | StructSize: %u B | DMA Buf: %u B\n",
                esp_err_to_name(errInit), sizeof(DataFrame), dmaBufSize);

  // Masukkan transaksi pertama ke antrean DMA
  memset(&spiSlaveTrans, 0, sizeof(spiSlaveTrans));
  spiSlaveTrans.length = sizeof(DataFrame) * 8; // Satuan dalam bit
  spiSlaveTrans.rx_buffer = spiSlaveRxBuf;
  esp_err_t errQ = spi_slave_queue_trans(SPI_SLAVE_HOST, &spiSlaveTrans, portMAX_DELAY);
  Serial.printf("[SPI RX INIT] Queue trans pertama: %s\n", esp_err_to_name(errQ));
}

inline void spiRx_step(FrameRingBuffer *buf) {
  if (spiSlaveRxBuf == nullptr) return;

  // Backpressure otomatis jika buffer >= 100 slot
  digitalWrite(PIN_SPI_READY, (buf->count() >= 100) ? HIGH : LOW);

  spi_slave_transaction_t *retTrans = nullptr;
  // Non-blocking polling (timeout = 0 ticks)
  if (spi_slave_get_trans_result(SPI_SLAVE_HOST, &retTrans, 0) == ESP_OK) {
    DataFrame *f = reinterpret_cast<DataFrame *>(spiSlaveRxBuf);

    if (isFrameValid(f)) {
      buf->push(f);
    } else {
      // Log diagnostic jika sinyal SPI masuk tapi gagal validasi header/CRC
      Serial.printf("[SPI RX INVALID] Byte0-3: %02X %02X %02X %02X | Len:%u | CRC:%04X\n",
                    spiSlaveRxBuf[0], spiSlaveRxBuf[1], spiSlaveRxBuf[2], spiSlaveRxBuf[3],
                    f->payload_len, f->crc16);
    }

    // Daftarkan kembali buffer ke antrean DMA untuk transaksi berikutnya
    memset(&spiSlaveTrans, 0, sizeof(spiSlaveTrans));
    spiSlaveTrans.length = sizeof(DataFrame) * 8;
    spiSlaveTrans.rx_buffer = spiSlaveRxBuf;
    spi_slave_queue_trans(SPI_SLAVE_HOST, &spiSlaveTrans, portMAX_DELAY);
  }
}