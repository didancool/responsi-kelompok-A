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
// BAGIAN 1: STOP-AND-WAIT SENDER (ESP32-3)
// Kirim 1 paket -> tunggu E220 selesai TX (AUX HIGH) -> tunggu ACK -> lanjut.
// State: 0 IDLE, 1 TX_WAIT, 2 WAIT_ACK.
// ---------------------------------------------------------------
#define LORA_ACK_TIMEOUT_MS   3500  // Timeout ACK cukup longgar untuk RF + turnaround receiver
#define LORA_AUX_WAIT_MAX_MS  5000  // Batas aman menunggu AUX HIGH setelah kirim UART

// Statistik sender (untuk diagnosis lewat sketch ESP32-3)
static uint32_t loraTxWritten = 0, loraTxRetry = 0, loraTxWinDone = 0;
static uint32_t loraTxRxBytes = 0, loraTxAckRecv = 0, loraTxAckBad = 0;
static uint8_t  loraTxState = 0;
static uint16_t loraTxBase = 0, loraTxAckMask = 0;

inline void loraTx_init(uint8_t airRate = LORA_AIR_62K5,
                        uint8_t channel = 0x48,
                        uint16_t addr   = 0x0000,
                        uint8_t txPower = LORA_PWR_22DBM) {
  loraHardwareInit(airRate, channel, addr, txPower);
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
  // Tunggu UART selesai kirim (~87 us/byte @ 115200 bps) + jeda antar-frame E220 (>5 ms)
  *txGuardUs = (uint32_t)frameLen * 95 + 5000;
  *txStartMs = millis();
  loraTxWritten++;
}

inline void loraTx_step(FrameRingBuffer* buf) {
  static DataFrame cur;
  static bool ackMatched = false;
  static uint8_t state = 0;
  static uint32_t timer = 0, lastWriteUs = 0, txGuardUs = 0, txStartMs = 0;
  static LoraFrameParser parser;

  // --- selalu baca ACK_MASK yang masuk ---
  {
    DataFrame a;
    int n = 0;
    while (Serial2.available() && n++ < 256) {
      loraTxRxBytes++;
      bool crcFailed = false;
      if (parser.feed((uint8_t)Serial2.read(), &a, true, &crcFailed)) {
        if (state != 0 && a.pkt_type == 0x02 && a.payload_len == 2 && a.session_id == cur.session_id) {
          uint16_t curBase = (cur.seq_num / 16) * 16;
          uint8_t  curBit  = cur.seq_num % 16;
          uint16_t mask    = (uint16_t)(a.payload[0] | (a.payload[1] << 8));
          loraTxAckMask = mask;
          if (a.seq_num == curBase && ((mask >> curBit) & 1)) {
            ackMatched = true;
            loraTxAckRecv++;
          }
        } else if (a.pkt_type != 0x02 || a.payload_len != 2) {
          loraTxAckBad++;
        }
      } else if (crcFailed) {
        loraTxAckBad++;
      }
    }
  }

  if (state == 0) {                       // ---- IDLE: ambil 1 paket & kirim ----
    if (!buf->isEmpty() &&
        digitalRead(LORA_AUX_PIN) == HIGH &&
        (micros() - lastWriteUs) >= txGuardUs) {
      if (buf->pop(&cur)) {
        ackMatched = false;
        loraTx_sendFrame(&cur, &lastWriteUs, &txGuardUs, &txStartMs);
        state = 1;
      }
    }

  } else if (state == 1) {                // ---- TX_WAIT: tunggu E220 selesai pancar ----
    if (ackMatched) {
      ackMatched = false;
      loraTxWinDone++;
      state = 0;
    } else {
      bool uartDone = (micros() - lastWriteUs) >= txGuardUs;
      bool auxIdle  = (digitalRead(LORA_AUX_PIN) == HIGH);
      if ((uartDone && auxIdle) || (millis() - txStartMs > LORA_AUX_WAIT_MAX_MS)) {
        timer = millis();
        state = 2;
      }
    }

  } else {                                // ---- WAIT_ACK: tunggu ACK paket aktif ----
    if (ackMatched) {
      ackMatched = false;
      loraTxWinDone++;
      state = 0;
    } else if ((millis() - timer > LORA_ACK_TIMEOUT_MS) &&
               digitalRead(LORA_AUX_PIN) == HIGH &&
               (micros() - lastWriteUs) >= txGuardUs) {
      loraTx_sendFrame(&cur, &lastWriteUs, &txGuardUs, &txStartMs);
      loraTxRetry++;
      state = 1;
    }
  }
  loraTxState = state;
  loraTxBase = cur.seq_num;
}
