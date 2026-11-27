#include "ProtocolContract.h"
#include "SubtimA_WS.h"
#include "SubtimB_UART.h"

FrameRingBuffer buf1;

// Variabel pemantauan & statistik
uint32_t lastDebugMs = 0;
uint32_t totalWsIn = 0;      // Total paket valid masuk dari Laptop 1 (WS)
uint32_t totalUartPop = 0;   // Total paket diambil dari buffer oleh UART TX
uint32_t lastWsIn = 0;
uint32_t lastUartPop = 0;
int lastClientCount = -1;

void setup() {
  // 1. Wajib dipanggil pertama kali karena uartTx_init() memanggil Serial.println()
  Serial.begin(115200);
  delay(500);

  Serial.println("\n==========================================");
  Serial.println("[BOOT] ESP32-1 (WebSocket RX -> UART TX) Siap");
  Serial.printf("[INFO] Kapasitas RingBuffer: %d slot\n", RB_SIZE);
  Serial.printf("[INFO] Pin UART2 -> RX:%d, TX:%d, CTS:%d (Baud: 921600)\n",
                PIN_UART_RX, PIN_UART_TX, PIN_UART_CTS);

  // 2. Inisialisasi WiFi AP + WebSocket Server & UART TX
  wsRx_init(&buf1);
  uartTx_init();

  // Tampilkan informasi jaringan AP untuk mempermudah koneksi dari Laptop 1
  Serial.printf("[WIFI] AP SSID  : %s\n", WiFi.softAPSSID().c_str());
  Serial.printf("[WIFI] IP Server: ws://%s:81/\n", WiFi.softAPIP().toString().c_str());
  Serial.println("==========================================\n");
}

void loop() {
  // Catat posisi head & tail sebelum step dijalankan
  uint8_t headBefore = buf1.head;
  uint8_t tailBefore = buf1.tail;

  // Jalankan proses WebSocket dan UART
  wsRx_step();
  uartTx_step(&buf1);

  uint8_t headAfter = buf1.head;
  uint8_t tailAfter = buf1.tail;

  // --- DEBUG EVENT 1: Paket baru masuk dari WebSocket (head bergeser) ---
  if (headAfter != headBefore) {
    uint8_t pushed = (headAfter - headBefore) & (RB_SIZE - 1);
    totalWsIn += pushed;

    uint8_t lastIdx = (headAfter - 1) & (RB_SIZE - 1);
    DataFrame* f = &buf1.slots[lastIdx];

    // Cetak log saat chunk awal (seq 0) atau paket terakhir EOF_FIN (0x03)
    if (f->seq_num == 0 || f->pkt_type == 0x03) {
      Serial.printf("[WS RX] %s -> SID: %u | Seq: %u/%u | Len: %u B | Buf: %u/%d\n",
                    (f->pkt_type == 0x03) ? "EOF_FIN" : "START",
                    f->session_id, f->seq_num, f->total_chunks,
                    f->payload_len, buf1.count(), RB_SIZE);
    }
  }

  // --- DEBUG EVENT 2: Paket diambil dari buffer untuk dikirim ke UART ---
  if (tailAfter != tailBefore) {
    uint8_t popped = (tailAfter - tailBefore) & (RB_SIZE - 1);
    totalUartPop += popped;
  }

  // --- DEBUG EVENT 3: Perubahan status koneksi WiFi Client (Laptop 1) ---
  int clientCount = WiFi.softAPgetStationNum();
  if (clientCount != lastClientCount) {
    lastClientCount = clientCount;
    Serial.printf("[WIFI] Perangkat terhubung ke AP: %d\n", clientCount);
  }

  // --- DEBUG HEARTBEAT: Laporan ringkasan setiap 1 detik ---
  if (millis() - lastDebugMs >= 1000) {
    lastDebugMs = millis();

    bool ctsBlocked = (digitalRead(PIN_UART_CTS) == HIGH);
    uint32_t deltaWs   = totalWsIn - lastWsIn;
    uint32_t deltaUart = totalUartPop - lastUartPop;
    lastWsIn    = totalWsIn;
    lastUartPop = totalUartPop;

    Serial.printf("[STAT] Client:%d | Buf:%3u/%d | CTS:%s | WS_In:%lu (+%lu/s) | UART_Pop:%lu (+%lu/s)\n",
                  clientCount,
                  buf1.count(),
                  RB_SIZE,
                  ctsBlocked ? "HIGH (HOLD)" : "LOW (GO)",
                  totalWsIn, deltaWs,
                  totalUartPop, deltaUart);
  }
}