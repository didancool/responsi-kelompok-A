#include "ProtocolContract.h"
#include "SubtimB_UART.h"
#include "SubtimC_SPI.h"

FrameRingBuffer buf2;

// Variabel pemantauan & statistik
uint32_t lastDebugMs = 0;
uint32_t totalUartRx = 0;   // Total paket masuk dari ESP32-1 (UART)
uint32_t totalSpiTx  = 0;   // Total paket terkirim ke ESP32-3 (SPI)
uint32_t lastUartRx  = 0;
uint32_t lastSpiTx   = 0;

void setup() {
  // 1. Wajib dipanggil pertama karena uartRx_init() mencetak "UART RX READY"
  Serial.begin(115200);
  delay(500);

  Serial.println("\n==========================================");
  Serial.println("[BOOT] ESP32-2 (UART RX -> SPI Master TX) Siap");
  Serial.printf("[INFO] Kapasitas RingBuffer: %d slot\n", RB_SIZE);
  Serial.printf("[INFO] Pin UART2 -> RX:%d, TX:%d, CTS:%d (Baud: 921600)\n",
                PIN_UART_RX, PIN_UART_TX, PIN_UART_CTS);
  Serial.printf("[INFO] Pin SPI   -> SCK:%d, MISO:%d, MOSI:%d, CS:%d, RDY:%d\n",
                PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS, PIN_SPI_READY);
  Serial.println("==========================================\n");

  // 2. Inisialisasi UART Receiver & SPI Master Transmitter
  uartRx_init();
  spiTx_init();
}

void loop() {
  // Catat posisi head & tail sebelum step dijalankan
  uint8_t headBefore = buf2.head;
  uint8_t tailBefore = buf2.tail;

  // Jalankan proses penerimaan UART dan pengiriman SPI
  uartRx_step(&buf2);
  spiTx_step(&buf2);

  uint8_t headAfter = buf2.head;
  uint8_t tailAfter = buf2.tail;

  // --- DEBUG 1: DATA DITERIMA DARI UART (head bergeser maju) ---
  if (headAfter != headBefore) {
    uint8_t pushed = (headAfter - headBefore) & (RB_SIZE - 1);
    totalUartRx += pushed;

    uint8_t rxIdx = (headAfter - 1) & (RB_SIZE - 1);
    DataFrame* f = &buf2.slots[rxIdx];

    Serial.printf("[UART RX] Diterima <- Tipe: 0x%02X | SID: %u | Seq: %u/%u | Len: %u B | Buf: %u/%d\n",
                  f->pkt_type, f->session_id, f->seq_num, f->total_chunks,
                  f->payload_len, buf2.count(), RB_SIZE);
  }

  // --- DEBUG 2: DATA TERKIRIM KE SPI (tail bergeser maju) ---
  if (tailAfter != tailBefore) {
    uint8_t popped = (tailAfter - tailBefore) & (RB_SIZE - 1);
    totalSpiTx += popped;

    // Slot pada tailBefore berisi frame yang baru saja di-pop oleh spiTx_step()
    DataFrame* f = &buf2.slots[tailBefore];

    Serial.printf("[SPI TX]  Terkirim -> Tipe: 0x%02X | SID: %u | Seq: %u/%u | Len: %u B | Buf: %u/%d\n",
                  f->pkt_type, f->session_id, f->seq_num, f->total_chunks,
                  f->payload_len, buf2.count(), RB_SIZE);
  }

  // --- DEBUG 3: HEARTBEAT STATUS SETIAP 1 DETIK ---
  if (millis() - lastDebugMs >= 1000) {
    lastDebugMs = millis();

    bool uartCtsHold  = (digitalRead(PIN_UART_CTS) == HIGH);
    bool spiReadyHold = (digitalRead(PIN_SPI_READY) == HIGH);

    uint32_t deltaRx = totalUartRx - lastUartRx;
    uint32_t deltaTx = totalSpiTx  - lastSpiTx;
    lastUartRx = totalUartRx;
    lastSpiTx  = totalSpiTx;

    Serial.printf("[STAT] Buf:%3u/%d | UART_CTS:%s | SPI_RDY:%s | RX_Total:%lu (+%lu/s) | TX_Total:%lu (+%lu/s)\n",
                  buf2.count(),
                  RB_SIZE,
                  uartCtsHold  ? "HIGH(HOLD)" : "LOW(GO)",
                  spiReadyHold ? "HIGH(BUSY)" : "LOW(READY)",
                  totalUartRx, deltaRx,
                  totalSpiTx, deltaTx);
  }
}