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
#define SPI_DMA_QUEUE_SIZE 4
static uint8_t *spiSlaveRxBufs[SPI_DMA_QUEUE_SIZE] = { nullptr };
static spi_slave_transaction_t spiSlaveTrans[SPI_DMA_QUEUE_SIZE];
static bool spiRxReady = false;

inline void spiRx_init() {
  pinMode(PIN_SPI_READY, OUTPUT);
  digitalWrite(PIN_SPI_READY, LOW);

  // Alokasi buffer khusus memori DMA (32-bit aligned, ukuran kelipatan 4 byte)
  size_t dmaBufSize = (sizeof(DataFrame) + 3) & ~3;
  for (int i = 0; i < SPI_DMA_QUEUE_SIZE; i++) {
    spiSlaveRxBufs[i] = (uint8_t *)heap_caps_malloc(dmaBufSize, MALLOC_CAP_DMA);
    if (spiSlaveRxBufs[i] == nullptr) {
      Serial.printf("[SPI RX ERR] Gagal alokasi memori DMA slot %d!\n", i);
      return;
    }
    memset(spiSlaveRxBufs[i], 0, dmaBufSize);
  }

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
  slvcfg.queue_size = SPI_DMA_QUEUE_SIZE;
  slvcfg.flags = 0;

  // Inisialisasi SPI Slave dengan DMA otomatis
  esp_err_t errInit = spi_slave_initialize(SPI_SLAVE_HOST, &buscfg, &slvcfg, SPI_DMA_CH_AUTO);
  Serial.printf("[SPI RX INIT] Slave init: %s | StructSize: %u B | DMA Buf: %u B x%d\n",
                esp_err_to_name(errInit), sizeof(DataFrame), dmaBufSize, SPI_DMA_QUEUE_SIZE);
  if (errInit != ESP_OK) return;

  // Masukkan seluruh buffer ke antrean DMA agar transaksi beruntun tidak terlewat
  for (int i = 0; i < SPI_DMA_QUEUE_SIZE; i++) {
    memset(&spiSlaveTrans[i], 0, sizeof(spiSlaveTrans[i]));
    spiSlaveTrans[i].length = sizeof(DataFrame) * 8; // Satuan dalam bit
    spiSlaveTrans[i].rx_buffer = spiSlaveRxBufs[i];
    esp_err_t errQ = spi_slave_queue_trans(SPI_SLAVE_HOST, &spiSlaveTrans[i], portMAX_DELAY);
    if (errQ != ESP_OK) {
      Serial.printf("[SPI RX INIT] Queue slot %d gagal: %s\n", i, esp_err_to_name(errQ));
      return;
    }
  }
  spiRxReady = true;
}

inline void spiRx_step(FrameRingBuffer *buf) {
  if (!spiRxReady) return;

  // Backpressure otomatis jika buffer >= 100 slot
  digitalWrite(PIN_SPI_READY, (buf->count() >= 100) ? HIGH : LOW);

  spi_slave_transaction_t *retTrans = nullptr;
  // Drain semua transaksi DMA yang sudah selesai tanpa memblokir
  while (!buf->isFull() && spi_slave_get_trans_result(SPI_SLAVE_HOST, &retTrans, 0) == ESP_OK) {
    uint8_t *rxPtr = (uint8_t *)retTrans->rx_buffer;
    DataFrame *f = reinterpret_cast<DataFrame *>(rxPtr);

    bool valid = isFrameValid(f);
    uint8_t b0 = rxPtr[0], b1 = rxPtr[1], b2 = rxPtr[2], b3 = rxPtr[3];
    uint8_t plen = f->payload_len;
    uint16_t fcrc = f->crc16;

    if (valid) {
      buf->push(f);
    }

    // Daftarkan kembali buffer ke antrean DMA SEBELUM mencetak log
    memset(retTrans, 0, sizeof(spi_slave_transaction_t));
    retTrans->length = sizeof(DataFrame) * 8;
    retTrans->rx_buffer = rxPtr;
    spi_slave_queue_trans(SPI_SLAVE_HOST, retTrans, portMAX_DELAY);

    if (!valid && Serial.availableForWrite() >= 80) {
      Serial.printf("[SPI RX INVALID] Byte0-3: %02X %02X %02X %02X | Len:%u | CRC:%04X\n",
                    b0, b1, b2, b3, plen, fcrc);
    }
  }

  digitalWrite(PIN_SPI_READY, (buf->count() >= 100) ? HIGH : LOW);
}