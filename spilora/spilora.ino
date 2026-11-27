#include "ProtocolContract.h"
#include "SubtimC_SPI.h"
#include "SubtimD_LoRa.h"

// Mode uji hop LoRa saja (tanpa ESP32-1/2 dan tanpa SPI).
// 0 = produksi: frame masuk lewat SPI dari ESP32-2
// 1 = uji: frame masuk lewat USB Serial, dikirim oleh tools/lora_tester.py
#ifndef LORA_TEST_USB
#define LORA_TEST_USB 1
#endif

// Konfigurasi modul LoRa E220 langsung dari main (harus sama dengan ESP32-4 Receiver)
#define LORA_CFG_AIR_RATE  LORA_AIR_62K5   // 62.5 kbps (UART tetap 115200 bps)
#define LORA_CFG_CHANNEL   0x48            // Channel 72 -> 922.125 MHz
#define LORA_CFG_ADDR      0x0000          // ADDH/ADDL
#define LORA_CFG_POWER     LORA_PWR_22DBM  // 22 dBm

FrameRingBuffer buf3;

// Variabel pemantauan & statistik
uint32_t lastDebugMs   = 0;
uint32_t totalSpiRx    = 0;
uint32_t totalLoraPop  = 0;
uint32_t lastTxWritten = 0;
uint32_t lastTxRetry   = 0;
uint32_t lastTxWinDone = 0;

// Helper mengubah kode state LoRa menjadi teks
const char* getLoraStateName(uint8_t state) {
  switch (state) {
    case 0: return "FILL";
    case 1: return "BURST";
    case 2: return "WAIT_ACK";
    default: return "UNKNOWN";
  }
}

#if LORA_TEST_USB
// Sumber frame pengganti SPI: terima frame wire dari USB dan ACK 1 byte (0x06)
// setelah frame benar-benar masuk antrean. Tanpa ACK = antrean penuh, sehingga
// pengirim di Python ikut menahan laju (backpressure) dan tidak ada frame hilang.
static LoraFrameParser usbParser;
static DataFrame        usbPending;
static bool             usbHasPending = false;
static uint32_t         usbBytes = 0, usbFrames = 0, usbBad = 0;

inline void loraTestUsb_step(FrameRingBuffer* buf) {
  if (usbHasPending) {
    if (buf->isFull()) return;                    // tunggu sampai ada ruang
    buf->push(&usbPending);
    usbHasPending = false;
    Serial.write((uint8_t)0x06);
  }

  int n = 0;
  while (Serial.available() && n++ < 256) {
    uint8_t b = (uint8_t)Serial.read();
    usbBytes++;
    bool crcFailed = false;
    if (usbParser.feed(b, &usbPending, true, &crcFailed)) {
      usbFrames++;
      if (!buf->push(&usbPending)) { usbHasPending = true; return; }
      Serial.write((uint8_t)0x06);
    } else if (crcFailed) {
      usbBad++;
    }
  }
}
#endif

void setup() {
  Serial.setTxBufferSize(2048);
#if LORA_TEST_USB
  Serial.setRxBufferSize(4096);   // wajib sebelum begin()
#endif
  Serial.begin(115200);
  delay(500);

  Serial.println("\n==========================================");
  Serial.println("[BOOT] ESP32-3 (SPI Slave -> LoRa TX) Siap");
#if LORA_TEST_USB
  Serial.println("[INFO] MODE UJI: frame masuk lewat USB (SPI tidak dipakai)");
#else
  Serial.println("[INFO] MODE PRODUKSI: frame masuk lewat SPI");
#endif
  Serial.printf("[INFO] Kapasitas RingBuffer: %d slot\n", RB_SIZE);
  Serial.printf("[INFO] Pin SPI  -> SCK:%d, MISO:%d, MOSI:%d, CS:%d, RDY:%d\n",
                PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS, PIN_SPI_READY);
  Serial.printf("[INFO] Pin LoRa -> RX:%d, TX:%d, M0:%d, M1:%d, AUX:%d\n",
                LORA_RX_PIN, LORA_TX_PIN, LORA_M0_PIN, LORA_M1_PIN, LORA_AUX_PIN);
  Serial.println("==========================================\n");

#if !LORA_TEST_USB
  spiRx_init();
#endif
  loraTx_init(LORA_CFG_AIR_RATE, LORA_CFG_CHANNEL, LORA_CFG_ADDR, LORA_CFG_POWER);
  Serial.printf("[INFO] E220 cfg=%s rlen=%u reg0=0x%02X ch=0x%02X aux=%d\n",
                loraCfgOk ? "OK" : "FAIL",
                loraCfgRespLen, loraCfgReg0, loraCfgChan,
                digitalRead(LORA_AUX_PIN));
}

void loop() {
  // Catat posisi head & tail serta counter transmisi LoRa sebelum step dijalankan
  uint8_t  headBefore    = buf3.head;
  uint8_t  tailBefore    = buf3.tail;
  uint32_t writtenBefore = loraTxWritten;
  uint32_t retryBefore   = loraTxRetry;
  uint32_t ackRecvBefore = loraTxAckRecv;
  uint32_t ackBadBefore  = loraTxAckBad;
  uint32_t staleBefore   = loraTxAckStale;
  uint32_t holeBefore    = loraTxHoleCount;
  uint32_t auxToBefore   = loraTxAuxTimeout;
  uint32_t sessBefore    = loraTxSessionAbort;

  // Sumber frame (SPI saat produksi, USB saat uji) lalu pengiriman LoRa
#if LORA_TEST_USB
  loraTestUsb_step(&buf3);
#else
  spiRx_step(&buf3);
#endif
  loraTx_step(&buf3);

  uint8_t headAfter = buf3.head;
  uint8_t tailAfter = buf3.tail;

  // --- 1. CEK TERIMA DATA DARI SPI (head bergeser maju) ---
  if (headAfter != headBefore) {
    uint8_t pushed = (headAfter - headBefore) & (RB_SIZE - 1);
    totalSpiRx += pushed;

    uint8_t rxIdx = (headAfter - 1) & (RB_SIZE - 1);
    DataFrame* f = &buf3.slots[rxIdx];

    if (Serial.availableForWrite() >= 100) {
      Serial.printf("[SPI RX]  Terima <- Tipe: 0x%02X | SID: %u | Seq: %u/%u | Len: %u B | Buf: %u/%d\n",
                    f->pkt_type, f->session_id, f->seq_num, f->total_chunks,
                    f->payload_len, buf3.count(), RB_SIZE);
    }
  }

  // --- 2. CEK DATA DIAMBIL OLEH WINDOW LORA (tail bergeser maju) ---
  if (tailAfter != tailBefore) {
    uint8_t popped = (tailAfter - tailBefore) & (RB_SIZE - 1);
    totalLoraPop += popped;

    DataFrame* f = &buf3.slots[tailBefore];
    if (Serial.availableForWrite() >= 100) {
      Serial.printf("[LORA IN] Antre  -> Tipe: 0x%02X | SID: %u | Seq: %u/%u | State: %s\n",
                    f->pkt_type, f->session_id, f->seq_num, f->total_chunks,
                    getLoraStateName(loraTxState));
    }
  }

  // --- 3. CEK PENGIRIMAN PAKET KE MODUL LORA E220 ---
  if (loraTxWritten > writtenBefore && Serial.availableForWrite() >= 80) {
    Serial.printf("[LORA TX] Kirim seq %u (base %u, total %lu)\n",
                  loraTxLastSeq, loraTxBase, (unsigned long)loraTxWritten);
  }

  // --- 4. CEK JIKA TERJADI KIRIM ULANG (TIMEOUT ACK) ---
  if (loraTxRetry > retryBefore && Serial.availableForWrite() >= 80) {
    Serial.printf("[LORA RETRY] Timeout ACK! base %u (Retry ke-%lu)\n",
                  loraTxBase, (unsigned long)loraTxRetry);
  }

  // --- 4b. CEK PENERIMAAN ACK ---
  if (loraTxAckRecv > ackRecvBefore && Serial.availableForWrite() >= 80) {
    Serial.printf("[LORA ACK] base %u acked=0x%04X (Total:%lu)\n",
                  loraTxBase, loraTxAckMask, (unsigned long)loraTxAckRecv);
  }
  if (loraTxAckBad > ackBadBefore && Serial.availableForWrite() >= 80) {
    Serial.printf("[LORA ACK BAD] Frame RX dari LoRa gagal CRC/tipe (Bad:%lu, RxB:%lu)\n",
                  (unsigned long)loraTxAckBad, (unsigned long)loraTxRxBytes);
  }
  if (loraTxAckStale > staleBefore && Serial.availableForWrite() >= 80) {
    Serial.printf("[LORA STALE] ACK tidak cocok base=%u (Stale:%lu)\n",
                  loraTxBase, (unsigned long)loraTxAckStale);
  }
  if (loraTxHoleCount > holeBefore && Serial.availableForWrite() >= 80) {
    Serial.printf("[LORA HOLE] base=%u missing=0x%04X (Holes:%lu)\n",
                  loraTxBase, loraTxHoleMask, (unsigned long)loraTxHoleCount);
  }
  if (loraTxAuxTimeout > auxToBefore && Serial.availableForWrite() >= 80) {
    Serial.printf("[LORA AUXTO] base=%u AUX tidak HIGH (Count:%lu)\n",
                  loraTxBase, (unsigned long)loraTxAuxTimeout);
  }
  if (loraTxSessionAbort > sessBefore && Serial.availableForWrite() >= 80) {
    Serial.printf("[LORA SESABORT] base=%u sesi baru (Count:%lu)\n",
                  loraTxBase, (unsigned long)loraTxSessionAbort);
  }

  // --- 5. HEARTBEAT STATUS TIAP 1 DETIK ---
  if (millis() - lastDebugMs >= 1000) {
    lastDebugMs = millis();

    bool spiReadyHigh = (digitalRead(PIN_SPI_READY) == HIGH);
    bool loraAuxHigh  = (digitalRead(LORA_AUX_PIN) == HIGH);

    uint32_t deltaWritten = loraTxWritten - lastTxWritten;
    uint32_t deltaRetry   = loraTxRetry   - lastTxRetry;
    uint32_t deltaWin     = loraTxWinDone - lastTxWinDone;

    lastTxWritten = loraTxWritten;
    lastTxRetry   = loraTxRetry;
    lastTxWinDone = loraTxWinDone;

    Serial.printf("[STAT] Buf:%3u/%d (%s) | SPI_In:%lu | LoRa:%-8s base:%u P:%04X A:%04X E:%04X AUX:%s | TX:%lu (+%lu) Retry:%lu (+%lu) Done:%lu (+%lu) Ack:%lu Stale:%lu Bad:%lu AuxTO:%lu Hole:%lu Stall:%lums\n",
                  buf3.count(),
                  RB_SIZE,
                  spiReadyHigh ? "FULL/HOLD" : "READY",
                  (unsigned long)totalSpiRx,
                  getLoraStateName(loraTxState),
                  (unsigned)loraTxBase,
                  (unsigned)loraTxPresent,
                  (unsigned)loraTxAckMask,
                  (unsigned)loraTxExpected,
                  loraAuxHigh ? "IDLE" : "BUSY",
                  (unsigned long)loraTxWritten, (unsigned long)deltaWritten,
                  (unsigned long)loraTxRetry, (unsigned long)deltaRetry,
                  (unsigned long)loraTxWinDone, (unsigned long)deltaWin,
                  (unsigned long)loraTxAckRecv, (unsigned long)loraTxAckStale,
                  (unsigned long)loraTxAckBad, (unsigned long)loraTxAuxTimeout,
                  (unsigned long)loraTxHoleCount, (unsigned long)loraTxFillStallMax);

#if LORA_TEST_USB
    Serial.printf("[USB] rx=%lu frame=%lu bad=%lu buf=%u\n",
                  (unsigned long)usbBytes, (unsigned long)usbFrames,
                  (unsigned long)usbBad, buf3.count());
#endif
  }
}