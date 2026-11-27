#pragma once
#include "ProtocolContract.h"

// SubtimD_LoRa.h - VERSI RECEIVER (ESP32-4). Hanya penerima.
#define LORA_RX_PIN  16   // sambung ke TXD modul E220
#define LORA_TX_PIN  17   // sambung ke RXD modul E220
#define LORA_M0_PIN  25
#define LORA_M1_PIN  26
#define LORA_AUX_PIN 27   // HIGH = idle/siap, LOW = sibuk

// --- Pengaturan waktu ACK (ms) ---
#define ACK_TURNAROUND_MS   40    // window lengkap: ACK cepat setelah frame terakhir (jangan < 30)
#define ACK_IDLE_MS         80    // window bolong: ACK setelah jalur hening; harus > jarak antar-frame
#define ACK_AUX_MAX_WAIT_MS 200   // AUX LOW terus: tetap kirim ACK setelah ini
#define FRAME_TIMEOUT_MS    1500  // frame terpotong dibuang setelah hening selama ini
#define SESSION_RESET_MS    30000 // hening selama ini = transfer berikutnya dianggap baru

// Pilihan Air Data Rate E220 (REG0 bit 2..0) - UART tetap 115200 bps 8N1
#define LORA_AIR_2K4   0x02
#define LORA_AIR_4K8   0x03
#define LORA_AIR_9K6   0x04
#define LORA_AIR_19K2  0x05
#define LORA_AIR_38K4  0x06
#define LORA_AIR_62K5  0x07

// Pilihan TX Power E220 (REG1 bit 1..0)
#define LORA_PWR_22DBM 0x00
#define LORA_PWR_17DBM 0x01
#define LORA_PWR_13DBM 0x02
#define LORA_PWR_10DBM 0x03

// --- Statistik untuk diagnosa ---
struct LoraStats {
  uint32_t rxBytes = 0, okFrames = 0, badFrames = 0, acksSent = 0;
  uint32_t uniqFrames = 0, dupFrames = 0, fullDrops = 0, oldFrames = 0;
  uint32_t auxForced = 0, partialAcks = 0, idleAcks = 0, sessionResets = 0;
  uint16_t ackBase = 0, ackMask = 0;
  bool     cfgOk = false;
  uint8_t  cfgRespLen = 0, cfgReg0 = 0, cfgChan = 0;
};
static LoraStats loraStats;

// Bit yang wajib ada pada window yang mulai di `base` (identik dengan sisi sender).
inline uint16_t loraRxExpectedMask(uint16_t base, uint16_t total) {
  if (total < base) return 0;
  uint32_t n = (uint32_t)total - (uint32_t)base + 1u;
  if (n >= 16u) return 0xFFFF;
  return (uint16_t)((1u << n) - 1u);
}

// Perkiraan air data rate dari kode yang dikirim ke E220.
inline uint32_t loraAirBps(uint8_t airRate) {
  switch (airRate & 0x07) {
    case LORA_AIR_2K4:  return 2400;
    case LORA_AIR_4K8:  return 4800;
    case LORA_AIR_9K6:  return 9600;
    case LORA_AIR_19K2: return 19200;
    case LORA_AIR_38K4: return 38400;
    case LORA_AIR_62K5: return 62500;
    default:            return 2400;
  }
}

// Jeda hening sebelum ACK. Harus lebih besar dari jarak antar-frame dari sender,
// kalau tidak ACK terkirim di tengah burst dan window kehilangan manfaatnya.
static uint16_t loraAckIdleMs = 80;

inline void loraWaitAuxHigh(uint32_t timeoutMs = 500) {
  uint32_t t0 = millis();
  while (digitalRead(LORA_AUX_PIN) == LOW && (millis() - t0 < timeoutMs)) {
    delay(2);
  }
}

inline void loraHardwareInit(uint8_t airRate = LORA_AIR_62K5,
                             uint8_t channel = 0x48,
                             uint16_t addr   = 0x0000,
                             uint8_t txPower = LORA_PWR_22DBM) {
  pinMode(LORA_M0_PIN, OUTPUT);
  pinMode(LORA_M1_PIN, OUTPUT);
  pinMode(LORA_AUX_PIN, INPUT);

  // Masuk mode konfigurasi E220 (M0=HIGH, M1=HIGH) pada 9600 bps 8N1
  digitalWrite(LORA_M0_PIN, HIGH);
  digitalWrite(LORA_M1_PIN, HIGH);
  loraWaitAuxHigh(500);
  delay(50);

  Serial2.begin(9600, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
  while (Serial2.available()) Serial2.read();

  // REG0: UART 115200 (0xE0) + 8N1 (0x00) + AirRate; REG1: Sub-packet 200B + txPower; REG3: Transparent
  uint8_t reg0 = (uint8_t)(0xE0 | (airRate & 0x07));
  uint8_t reg1 = (uint8_t)(txPower & 0x03);
  const uint8_t cfg[9] = {
    0xC0, 0x00, 0x06,
    (uint8_t)(addr >> 8),
    (uint8_t)(addr & 0xFF),
    reg0,
    reg1,
    channel,
    0x00
  };
  Serial2.write(cfg, sizeof(cfg));
  Serial2.flush();

  uint8_t resp[16] = {0};
  uint8_t rlen = 0;
  uint32_t t0 = millis();
  while ((millis() - t0 < 400) && rlen < sizeof(resp)) {
    if (Serial2.available()) resp[rlen++] = (uint8_t)Serial2.read();
  }
  loraStats.cfgRespLen = rlen;
  loraStats.cfgOk = (rlen >= 9 && resp[0] == 0xC1 && resp[1] == 0x00 && resp[2] == 0x06);
  if (rlen >= 8) {
    loraStats.cfgReg0 = resp[5];
    loraStats.cfgChan = resp[7];
  }

  // Kembali ke mode normal transparan (M0=LOW, M1=LOW) & pindah ke 115200 bps
  digitalWrite(LORA_M0_PIN, LOW);
  digitalWrite(LORA_M1_PIN, LOW);
  loraWaitAuxHigh(500);
  delay(50);

  Serial2.end();
  delay(10);
  Serial2.setRxBufferSize(4096);
  Serial2.begin(115200, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
  while (Serial2.available()) Serial2.read();
}

inline void loraRx_init(uint8_t airRate = LORA_AIR_62K5,
                        uint8_t channel = 0x48,
                        uint16_t addr   = 0x0000,
                        uint8_t txPower = LORA_PWR_22DBM) {
  loraHardwareInit(airRate, channel, addr, txPower);

  uint32_t bps   = loraAirBps(airRate);
  uint32_t airMs = (200u * 8u * 1000u + bps - 1u) / bps;   // 200 byte di udara
  uint32_t v     = airMs + 40u;
  if (v < 80u)   v = 80u;
  if (v > 3000u) v = 3000u;
  loraAckIdleMs = (uint16_t)v;
}

inline void loraSendAckMask(uint16_t sid, uint16_t base, uint16_t total, uint16_t mask) {
  DataFrame a;
  a.sof[0] = 0xAA; a.sof[1] = 0x55;
  a.pkt_type = 0x02;
  a.session_id = sid;
  a.seq_num = base;
  a.total_chunks = total;
  a.payload_len = 2;
  a.payload[0] = mask & 0xFF;
  a.payload[1] = mask >> 8;
  a.crc16 = calculateCRC16((const uint8_t*)&a, 12);
  uint8_t out[14];                       // ACK = 14 byte (bukan sizeof(DataFrame))
  memcpy(out, &a, 12);
  out[12] = a.crc16 & 0xFF;
  out[13] = a.crc16 >> 8;
  Serial2.write(out, sizeof(out));       // satu write agar tidak terpecah
}

inline void loraRx_step(FrameRingBuffer* buf) {
  static uint8_t raw[sizeof(DataFrame)];
  static uint8_t st = 0;
  static uint16_t idx = 0, need = 0;
  static uint16_t curBase = 0xFFFF, mask = 0, sid = 0, total = 0;
  static bool ackPending = false;
  static uint32_t lastRx = 0;     // waktu byte terakhir dari LoRa
  static bool windowEnd = false;  // frame terakhir window sudah datang (sticky)
  static uint16_t ackBase = 0, ackMask = 0;
  static uint16_t prevBase = 0xFFFF, prevMask = 0;   // riwayat 1 window untuk retransmisi lama
  static bool prevComplete = false, dueSet = false;
  static uint32_t dueMs = 0;

  // Frame terpotong: buang agar tidak "memakan" frame berikutnya
  if (st != 0 && !Serial2.available() && millis() - lastRx > FRAME_TIMEOUT_MS) {
    st = 0;
    loraStats.badFrames++;
  }

  int n = 0;
  while (Serial2.available() && n++ < 256) {
    uint8_t b = Serial2.read();
    uint32_t gap = millis() - lastRx;
    lastRx = millis();
    loraStats.rxBytes++;
    if (gap > SESSION_RESET_MS) {
      curBase = 0xFFFF; st = 0;
      ackPending = false; windowEnd = false;
      prevBase = 0xFFFF; prevComplete = false;
      loraStats.sessionResets++;
    }

    if (st == 0) {
      if (b == 0xAA) { raw[0] = b; st = 1; }
    } else if (st == 1) {
      if (b == 0x55) { raw[1] = b; idx = 2; st = 2; }
      else if (b == 0xAA) { raw[0] = b; }
      else st = 0;
    } else if (st == 2) {
      raw[idx++] = b;
      if (idx == 10) {
        uint8_t len = raw[9];
        if (len == 0 || len > 240) st = 0;
        else { need = (uint16_t)10 + len + 2; st = 3; }
      }
    } else {
      raw[idx++] = b;
      if (idx == need) {
        st = 0;
        uint8_t len = raw[9];
        DataFrame f;
        memcpy(&f, raw, 10 + len);
        f.crc16 = raw[10 + len] | (raw[11 + len] << 8);

        // Terima baik DATA (0x01) maupun EOF_FIN (0x03)
        if (isFrameValid(&f) && (f.pkt_type == 0x01 || f.pkt_type == 0x03)) {
          uint16_t base = (uint16_t)((f.seq_num / 16u) * 16u);
          uint8_t  bit  = (uint8_t)(f.seq_num & 0x0F);

          loraStats.okFrames++;
          if (curBase == 0xFFFF || f.session_id != sid || f.total_chunks != total || base > curBase) {
            bool sameSession = (curBase != 0xFFFF && f.session_id == sid && f.total_chunks == total);
            prevBase = sameSession ? curBase : 0xFFFF;
            prevMask = mask;
            prevComplete = sameSession &&
                           ((mask & loraRxExpectedMask(curBase, total)) == loraRxExpectedMask(curBase, total));
            curBase = base; mask = 0; sid = f.session_id; total = f.total_chunks;
            windowEnd = false;
          }

          if (base < curBase) {
            // Window lama: jawab dengan mask sebenarnya, jangan klaim 0xFFFF buta
            ackBase = base;
            ackMask = (base == prevBase) ? (prevComplete ? 0xFFFF : prevMask) : 0x0000;
            loraStats.oldFrames++;
          } else {
            if (!((mask >> bit) & 1u)) {
              if (buf->isFull()) {
                loraStats.fullDrops++;          // bit sengaja tetap 0 -> sender retry
              } else {
                buf->push(&f);
                mask = (uint16_t)(mask | (uint16_t)(1u << bit));
                loraStats.uniqFrames++;
              }
            } else {
              loraStats.dupFrames++;
            }
            ackBase = curBase; ackMask = mask;
          }
          ackPending = true;
          windowEnd = windowEnd || (f.seq_num == f.total_chunks) || (bit == 15);
        } else {
          loraStats.badFrames++;
        }
      }
    }
  }

  if (ackPending) {
    uint16_t expected = loraRxExpectedMask(ackBase, total);
    bool complete = ((ackMask & expected) == expected);

    uint32_t idle = millis() - lastRx;
    bool due = ((complete || windowEnd) && idle >= ACK_TURNAROUND_MS) || idle >= loraAckIdleMs;

    if (!due) {
      dueSet = false;
    } else {
      if (!dueSet) { dueSet = true; dueMs = millis(); }
      bool auxHigh = (digitalRead(LORA_AUX_PIN) == HIGH);
      bool force   = (millis() - dueMs) > ACK_AUX_MAX_WAIT_MS;
      if (auxHigh || force) {
        if (!auxHigh) loraStats.auxForced++;
        if (!complete) {
          loraStats.partialAcks++;
          if (!windowEnd) loraStats.idleAcks++;
        }
        loraSendAckMask(sid, ackBase, total, ackMask);
        loraStats.acksSent++;
        loraStats.ackBase = ackBase;
        loraStats.ackMask = ackMask;
        ackPending = false;
        windowEnd = false;
        dueSet = false;
      }
    }
  }
}