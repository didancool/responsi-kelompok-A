#pragma once
#include "ProtocolContract.h"

// SubtimD_LoRa.h - VERSI TRANSMITTER (ESP32-3). Hanya sender.
// E220-900T22D via Serial2 + pin M0, M1, AUX
#define LORA_RX_PIN  16   // sambung ke TXD modul E220
#define LORA_TX_PIN  17   // sambung ke RXD modul E220
#define LORA_M0_PIN  25
#define LORA_M1_PIN  26
#define LORA_AUX_PIN 27   // HIGH = idle/siap, LOW = sibuk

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

static bool     loraCfgOk = false;
static uint8_t  loraCfgRespLen = 0, loraCfgReg0 = 0, loraCfgChan = 0;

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
  loraCfgRespLen = rlen;
  loraCfgOk = (rlen >= 9 && resp[0] == 0xC1 && resp[1] == 0x00 && resp[2] == 0x06);
  if (rlen >= 8) {
    loraCfgReg0 = resp[5];
    loraCfgChan = resp[7];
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

// ---------------------------------------------------------------
// Parser frame byte-per-byte (non-blocking). Dipakai sender (baca ACK)
// dan sketch ESP32-3 dummy (baca frame dari USB).
// ---------------------------------------------------------------
struct LoraFrameParser {
  uint8_t raw[sizeof(DataFrame)];
  uint8_t st = 0;                       // 0:cari AA, 1:cari 55, 2:header, 3:payload+crc
  uint16_t idx = 0, need = 0;

  bool feed(uint8_t b, DataFrame* out, bool checkCrc = true, bool* crcFailed = nullptr) {
    if (crcFailed) *crcFailed = false;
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
        memcpy(out, raw, 10 + len);
        out->crc16 = (uint16_t)(raw[10 + len] | (raw[11 + len] << 8));
        if (!checkCrc) return true;
        bool ok = isFrameValid(out);
        if (!ok && crcFailed) *crcFailed = true;
        return ok;
      }
    }
    return false;
  }
};

// ---------------------------------------------------------------
// BAGIAN 1: SELECTIVE REPEAT WINDOW-16 (ESP32-3)
// Satu window = 16 slot (base kelipatan 16). Semua frame dalam window
// dikirim berurutan (paced oleh AUX), receiver membalas SATU ACK_MASK
// 16-bit. Hanya frame yang belum di-ACK yang dikirim ulang, sehingga
// satu ACK meng-cover 16 frame dan udara tidak terbuang menunggu ACK.
// State: 0 FILL, 1 BURST, 2 WAIT_ACK.
// ---------------------------------------------------------------
#define LORA_WIN_SLOTS        16
#define LORA_FILL_BATCH        8    // frame maksimum di-pop per panggilan loop
#define LORA_ACK_TIMEOUT_MS  1200   // jaring terakhir; ACK parsial memicu retransmisi lebih cepat
#define LORA_AUX_MAX_MS      2500   // batas tunggu AUX per frame (aman sampai air rate 2.4k)

// Statistik sender (untuk diagnosis lewat sketch ESP32-3)
static uint32_t loraTxWritten = 0, loraTxRetry = 0, loraTxWinDone = 0;
static uint32_t loraTxRxBytes = 0, loraTxAckRecv = 0, loraTxAckBad = 0;
static uint32_t loraTxAckStale = 0, loraTxHoleCount = 0, loraTxAuxTimeout = 0;
static uint32_t loraTxSessionAbort = 0, loraTxBadWindow = 0, loraTxUpDup = 0;
static uint32_t loraTxFillStallMax = 0;
static uint16_t loraTxHoleMask = 0;
static uint8_t  loraTxState = 0;
static uint16_t loraTxBase = 0, loraTxAckMask = 0, loraTxPresent = 0, loraTxExpected = 0;
static uint16_t loraTxLastSeq = 0;

// Bit yang wajib ada pada window yang mulai di `base`.
// DATA seq base..total-1 ditambah EOF_FIN (seq == total).
inline uint16_t loraExpectedMask(uint16_t base, uint16_t total) {
  if (total < base) return 0;                          // defensif: jangan 0xFFFF saat underflow
  uint32_t n = (uint32_t)total - (uint32_t)base + 1u;
  if (n >= (uint32_t)LORA_WIN_SLOTS) return 0xFFFF;
  return (uint16_t)((1u << n) - 1u);                   // n di [1,15], aman digeser
}

static DataFrame loraWin[LORA_WIN_SLOTS];
static uint16_t loraAcked = 0, loraSent = 0;
static uint16_t loraSid = 0, loraTotal = 0, loraLastDoneBase = 0xFFFF;
static uint32_t loraTimer = 0, loraTxStartMs = 0, loraStallSince = 0;

inline void loraTx_init(uint8_t airRate = LORA_AIR_62K5,
                        uint8_t channel = 0x48,
                        uint16_t addr   = 0x0000,
                        uint8_t txPower = LORA_PWR_22DBM) {
  loraHardwareInit(airRate, channel, addr, txPower);
  loraStallSince = millis();
}

inline void loraTx_sendFrame(const DataFrame* p, uint32_t* lastWriteUs, uint32_t* txGuardUs, uint32_t* txStartMs) {
  uint16_t bodyLen = 10 + p->payload_len;
  uint16_t frameLen = bodyLen + 2;
  uint8_t out[sizeof(DataFrame)];
  memcpy(out, p, bodyLen);
  out[bodyLen]     = p->crc16 & 0xFF;
  out[bodyLen + 1] = p->crc16 >> 8;
  Serial2.write(out, frameLen);                            // 1x write utuh agar tidak terpecah
  *lastWriteUs = micros();
  // Cukup tunggu UART selesai (~87 us/byte @ 115200); pacing udara diatur pin AUX.
  *txGuardUs = (uint32_t)frameLen * 10UL * 1000000UL / 115200UL + 3000UL;
  *txStartMs = millis();
  loraTxWritten++;
}

inline void loraTx_step(FrameRingBuffer* buf) {
  static LoraFrameParser parser;
  static uint32_t lastWriteUs = 0, txGuardUs = 0;
  static uint16_t prevAcked = 0;

  // --- selalu baca ACK_MASK yang masuk ---
  {
    DataFrame a;
    int n = 0;
    while (Serial2.available() && n++ < 256) {
      loraTxRxBytes++;
      bool crcFailed = false;
      if (parser.feed((uint8_t)Serial2.read(), &a, true, &crcFailed)) {
        if (a.pkt_type == 0x02 && a.payload_len == 2) {
          uint16_t m = (uint16_t)(a.payload[0] | (a.payload[1] << 8));
          if (loraTxState != 0 && a.session_id == loraSid &&
              a.total_chunks == loraTotal && a.seq_num == loraTxBase) {
            prevAcked = loraAcked;
            loraAcked = (uint16_t)(loraAcked | (uint16_t)(m & loraTxExpected));
            loraTxAckMask = loraAcked;
            loraTxAckRecv++;
          } else if (loraTxState != 0) {
            loraTxAckStale++;              // ACK valid tapi base/sesi/total tidak cocok
          }
        } else {
          loraTxAckBad++;
        }
      } else if (crcFailed) {
        loraTxAckBad++;
      }
    }
  }

  if (loraTxState == 0) {                   // ---------------- FILL ----------------
    if (loraTxExpected == 0) {
      if (buf->isEmpty()) {
        uint32_t d = millis() - loraStallSince;
        if (d > loraTxFillStallMax) loraTxFillStallMax = d;
        return;
      }
      DataFrame* h = &buf->slots[buf->tail];

      if (h->pkt_type != 0x01 && h->pkt_type != 0x03) {
        DataFrame t; buf->pop(&t); loraTxBadWindow++; return;
      }
      uint16_t nb = (uint16_t)((h->seq_num / LORA_WIN_SLOTS) * LORA_WIN_SLOTS);
      if (nb == loraLastDoneBase && h->session_id == loraSid && h->total_chunks == loraTotal) {
        DataFrame t; buf->pop(&t); loraTxUpDup++; return;    // duplikat window yang sudah selesai
      }
      uint16_t ne = loraExpectedMask(nb, h->total_chunks);
      if (ne == 0) {                                          // frame cacat / di luar rentang
        DataFrame t; buf->pop(&t); loraTxBadWindow++; return;
      }
      loraTxBase     = nb;
      loraSid        = h->session_id;
      loraTotal      = h->total_chunks;
      loraTxExpected = ne;
      loraTxPresent  = 0;
      loraAcked = loraSent = 0;
      prevAcked = 0;
      loraStallSince = millis();
    }

    uint8_t filled = 0;
    bool later = false;
    while (filled < LORA_FILL_BATCH && !buf->isEmpty()) {
      DataFrame* h = &buf->slots[buf->tail];
      if (h->session_id != loraSid || h->total_chunks != loraTotal) { later = true; break; }
      uint16_t b = (uint16_t)((h->seq_num / LORA_WIN_SLOTS) * LORA_WIN_SLOTS);
      if (b != loraTxBase) {
        if (b < loraTxBase) { DataFrame t; buf->pop(&t); loraTxUpDup++; continue; }
        later = true; break;                                  // frame window berikutnya
      }
      uint8_t bit = (uint8_t)(h->seq_num & (LORA_WIN_SLOTS - 1));
      buf->pop(&loraWin[bit]);
      loraTxPresent = (uint16_t)(loraTxPresent | (uint16_t)(1u << bit));
      filled++;
      loraStallSince = millis();
      if ((loraTxPresent & loraTxExpected) == loraTxExpected) break;
    }

    if ((loraTxPresent & loraTxExpected) == loraTxExpected) {
      loraSent = loraAcked;
      loraTxStartMs = millis();
      loraTxState = 1;
    } else if (later) {
      // Frame window berikutnya sudah tiba sementara window ini bolong:
      // lubang permanen di jalur upstream (SPI/UART), tidak bisa dipulihkan di sini.
      loraTxHoleMask = (uint16_t)(loraTxExpected & (uint16_t)~loraTxPresent);
      loraTxHoleCount++;
      if (buf->slots[buf->tail].session_id != loraSid) loraTxSessionAbort++;
      loraTxExpected = 0;
      loraStallSince = millis();
    } else {
      uint32_t d = millis() - loraStallSince;                 // upstream lambat: tunggu, jangan buang
      if (d > loraTxFillStallMax) loraTxFillStallMax = d;
    }

  } else if (loraTxState == 1) {            // ---------------- BURST ----------------
    uint16_t todo = (uint16_t)(loraTxPresent & loraTxExpected & (uint16_t)~loraSent);
    if (todo == 0) {
      loraTimer = millis();
      loraTxState = 2;
    } else if (digitalRead(LORA_AUX_PIN) == HIGH && (micros() - lastWriteUs) >= txGuardUs) {
      uint8_t bit = 0;
      while (((todo >> bit) & 1u) == 0) bit++;
      loraTxLastSeq = (uint16_t)(loraTxBase + bit);
      loraTx_sendFrame(&loraWin[bit], &lastWriteUs, &txGuardUs, &loraTxStartMs);
      loraSent = (uint16_t)(loraSent | (uint16_t)(1u << bit));
    } else if ((millis() - loraTxStartMs) > LORA_AUX_MAX_MS) {
      loraTxAuxTimeout++;                    // AUX tidak pernah HIGH: jangan menggantung
      loraTimer = millis();
      loraTxState = 2;
    }
    if (!buf->isEmpty() &&
        (buf->slots[buf->tail].session_id != loraSid || buf->slots[buf->tail].total_chunks != loraTotal)) {
      loraTxSessionAbort++;
      loraTxExpected = 0;
      loraTxState = 0;
    }

  } else {                                   // ---------------- WAIT_ACK ----------------
    if ((loraAcked & loraTxExpected) == loraTxExpected) {
      loraTxWinDone++;
      loraLastDoneBase = loraTxBase;
      loraTxExpected = 0;
      loraTxPresent = 0;
      loraAcked = loraSent = 0;
      loraTxState = 0;
    } else if (loraAcked != prevAcked) {
      prevAcked = loraAcked;                 // ACK parsial: langsung kirim ulang yang bolong
      loraSent = loraAcked;
      loraTxStartMs = millis();
      loraTxState = 1;
    } else if ((millis() - loraTimer) > LORA_ACK_TIMEOUT_MS &&
               digitalRead(LORA_AUX_PIN) == HIGH &&
               (micros() - lastWriteUs) >= txGuardUs) {
      loraTxRetry++;
      loraSent = loraAcked;
      loraTxStartMs = millis();
      loraTxState = 1;
    }
    if (!buf->isEmpty() &&
        (buf->slots[buf->tail].session_id != loraSid || buf->slots[buf->tail].total_chunks != loraTotal)) {
      loraTxSessionAbort++;
      loraTxExpected = 0;
      loraTxState = 0;
    }
  }
}
