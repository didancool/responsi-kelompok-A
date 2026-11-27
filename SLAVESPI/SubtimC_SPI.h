#pragma once

#include "ProtocolContract.h"
#include <SPI.h>
#include <driver/spi_slave.h>


#if defined(CONFIG_IDF_TARGET_ESP32S3)
// Pinout khusus ESP32-S3 SuperMini (SPI2_HOST / FSPI)
#define SPI_SLAVE_HOST SPI2_HOST
#define PIN_SPI_SCK 12
#define PIN_SPI_MISO 13
#define PIN_SPI_MOSI 11
#define PIN_SPI_CS 10
#define PIN_SPI_READY 9 // Flow control (Output di Slave, Input di Master)
#else
// Pinout standar ESP32 DevKit V1 sesuai Modul Praktikum (VSPI)
#define SPI_SLAVE_HOST VSPI_HOST
#define PIN_SPI_SCK 18
#define PIN_SPI_MISO 19
#define PIN_SPI_MOSI 23
#define PIN_SPI_CS 5
#define PIN_SPI_READY 21
#endif

// --- BAGIAN 1: MASTER SENDER (Dipanggil oleh ESP32-2) ---
inline void spiTx_init() {
  pinMode(PIN_SPI_CS, OUTPUT);
  digitalWrite(PIN_SPI_CS, HIGH);
  pinMode(PIN_SPI_READY, INPUT);
  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS);
}

inline void spiTx_step(FrameRingBuffer *buf) {
  if (buf->isEmpty() || digitalRead(PIN_SPI_READY) == HIGH)
    return;

  DataFrame txFrame;
  buf->pop(&txFrame);

  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_SPI_CS, LOW);
  SPI.transferBytes((uint8_t *)&txFrame, nullptr, sizeof(DataFrame));
  digitalWrite(PIN_SPI_CS, HIGH);
  SPI.endTransaction();
}

// --- BAGIAN 2: SLAVE RECEIVER (Driver Bawaan ESP-IDF DMA) ---
// Buffer penerima wajib 32-bit aligned (WORD_ALIGNED_ATTR) agar aman dibaca DMA
WORD_ALIGNED_ATTR static uint8_t spiSlaveRxBuf[sizeof(DataFrame)];
static spi_slave_transaction_t spiSlaveTrans;

inline void spiRx_init() {
  pinMode(PIN_SPI_READY, OUTPUT);
  digitalWrite(PIN_SPI_READY, LOW);

  spi_bus_config_t buscfg = {};
  buscfg.mosi_io_num = PIN_SPI_MOSI;
  buscfg.miso_io_num = PIN_SPI_MISO;
  buscfg.sclk_io_num = PIN_SPI_SCK;
  buscfg.quadwp_io_num = -1;
  buscfg.quadhd_io_num = -1;
  buscfg.max_transfer_sz = sizeof(DataFrame);

  spi_slave_interface_config_t slvcfg = {};
  slvcfg.mode = 0; // SPI_MODE0
  slvcfg.spics_io_num = PIN_SPI_CS;
  slvcfg.queue_size = 2;
  slvcfg.flags = 0;

  // Inisialisasi SPI Slave dengan DMA otomatis
  spi_slave_initialize(SPI_SLAVE_HOST, &buscfg, &slvcfg, SPI_DMA_CH_AUTO);

  // Masukkan transaksi pertama ke antrean DMA
  memset(&spiSlaveTrans, 0, sizeof(spiSlaveTrans));
  spiSlaveTrans.length =
      sizeof(DataFrame) * 8; // Satuan panjang dalam bit (200 * 8 = 1600 bit)
  spiSlaveTrans.rx_buffer = spiSlaveRxBuf;
  spi_slave_queue_trans(SPI_SLAVE_HOST, &spiSlaveTrans, portMAX_DELAY);
}

inline void spiRx_step(FrameRingBuffer *buf) {
  // Backpressure otomatis jika buffer >= 100 slot
  digitalWrite(PIN_SPI_READY, (buf->count() >= 100) ? HIGH : LOW);

  spi_slave_transaction_t *retTrans = nullptr;
  // Non-blocking polling (timeout = 0 ticks)
  if (spi_slave_get_trans_result(SPI_SLAVE_HOST, &retTrans, 0) == ESP_OK) {
    DataFrame *f = reinterpret_cast<DataFrame *>(spiSlaveRxBuf);
    if (isFrameValid(f)) {
      buf->push(f);
    }

    // Daftarkan kembali buffer ke antrean DMA untuk transaksi berikutnya
    memset(&spiSlaveTrans, 0, sizeof(spiSlaveTrans));
    spiSlaveTrans.length = sizeof(DataFrame) * 8;
    spiSlaveTrans.rx_buffer = spiSlaveRxBuf;
    spi_slave_queue_trans(SPI_SLAVE_HOST, &spiSlaveTrans, portMAX_DELAY);
  }
}