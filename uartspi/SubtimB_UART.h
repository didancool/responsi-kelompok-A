
#pragma once
#include "ProtocolContract.h"

// KONFIGURASI PIN UART
#define PIN_UART_RX 16
#define PIN_UART_TX 17
#define PIN_UART_CTS 4

// ==========================================
// BAGIAN 1: SENDER (ESP32-1)
// ==========================================

inline void uartTx_init() {
    pinMode(PIN_UART_CTS, INPUT_PULLUP);

    Serial2.begin(
        921600,
        SERIAL_8N1,
        PIN_UART_RX,
        PIN_UART_TX
    );

    Serial.println("UART TX READY");
}

// Fungsi mengirim satu paket
inline void uartSendFrame(DataFrame* frame) {
    Serial2.write(
        (uint8_t*)frame,
        10 + frame->payload_len
    );

    Serial2.write(
        (uint8_t*)&frame->crc16,
        2
    );
}

inline void uartTx_step(FrameRingBuffer* buf) {
    static DataFrame txFrame;
    static bool hasPending = false;
    static uint32_t ackTimer = 0;

    // Memeriksa ACK dari Receiver
    while (Serial2.available()) {
        uint8_t ack = Serial2.read();

        if (hasPending && ack == 0x06) {
            hasPending = false;

            Serial.printf(
                "ACK RECEIVED: %u\n",
                txFrame.seq_num
            );
        }
    }

    // Mengirim paket baru
    if (!hasPending) {

        if (buf->isEmpty()) return;

        if (digitalRead(PIN_UART_CTS) == HIGH) {
            return;
        }

        if (!buf->pop(&txFrame)) return;

        hasPending = true;

        uartSendFrame(&txFrame);

        ackTimer = millis();

        Serial.printf(
            "TX PACKET: %u\n",
            txFrame.seq_num
        );
    }

    // Retransmisi jika ACK timeout
    else if (millis() - ackTimer >= 25) {

        if (digitalRead(PIN_UART_CTS) == HIGH) {
            return;
        }

        uartSendFrame(&txFrame);

        ackTimer = millis();

        Serial.printf(
            "RETRANSMIT: %u\n",
            txFrame.seq_num
        );
    }
}


// ==========================================
// BAGIAN 2: RECEIVER (ESP32-2)
// ==========================================

inline void uartRx_init() {
    pinMode(PIN_UART_CTS, OUTPUT);

    digitalWrite(PIN_UART_CTS, LOW);

    Serial2.setRxBufferSize(4096);

    Serial2.begin(
        921600,
        SERIAL_8N1,
        PIN_UART_RX,
        PIN_UART_TX
    );

    Serial.println("UART RX READY");
}

inline void uartRx_step(FrameRingBuffer* buf) {

    static uint8_t raw[252];
    static uint16_t index = 0;
    static uint16_t expectedLength = 0;
    static uint32_t lastByteTime = 0;

    // Identitas paket terakhir
    static bool hasLastFrame = false;
    static uint16_t lastSession = 0;
    static uint16_t lastSequence = 0;
    static uint8_t lastType = 0;

    // Flow control
    digitalWrite(
        PIN_UART_CTS,
        (buf->count() >= 100) ? HIGH : LOW
    );

    // Reset parser jika paket terputus
    if (index > 0 &&
        millis() - lastByteTime > 10) {

        index = 0;
        expectedLength = 0;
    }

    // Membaca data UART
    while (Serial2.available()) {

        uint8_t b = Serial2.read();
        lastByteTime = millis();

        // Mencari SOF pertama
        if (index == 0) {
            if (b == 0xAA) {
                raw[index++] = b;
            }
            continue;
        }

        // Mencari SOF kedua
        if (index == 1) {
            if (b == 0x55) {
                raw[index++] = b;
            }
            else if (b == 0xAA) {
                raw[0] = b;
                index = 1;
            }
            else {
                index = 0;
            }
            continue;
        }

        // Mengumpulkan byte
        raw[index++] = b;

        // Header telah lengkap
        if (index == 10) {

            uint8_t payloadLength = raw[9];

            if (payloadLength == 0 ||
                payloadLength > 240) {

                index = 0;
                expectedLength = 0;
                continue;
            }

            expectedLength =
                10 + payloadLength + 2;
        }

        // Paket telah diterima lengkap
        if (expectedLength > 0 &&
            index == expectedLength) {

            DataFrame rxFrame = {};

            uint8_t payloadLength = raw[9];

            // Menyalin header dan payload
            memcpy(
                &rxFrame,
                raw,
                10 + payloadLength
            );

            // Menyalin CRC secara terpisah
            memcpy(
                &rxFrame.crc16,
                raw + 10 + payloadLength,
                2
            );

            // Memeriksa validitas paket
            if (isFrameValid(&rxFrame)) {

                // Memeriksa duplikasi paket
                bool duplicate =
                    hasLastFrame &&
                    lastSession == rxFrame.session_id &&
                    lastSequence == rxFrame.seq_num &&
                    lastType == rxFrame.pkt_type;

                if (duplicate) {

                    // ACK ulang tanpa menyimpan duplikat
                    Serial2.write((uint8_t)0x06);

                    Serial.println(
                        "DUPLICATE - ACK RESENT"
                    );
                }

                else if (buf->push(&rxFrame)) {

                    hasLastFrame = true;
                    lastSession = rxFrame.session_id;
                    lastSequence = rxFrame.seq_num;
                    lastType = rxFrame.pkt_type;

                    // Mengirim ACK
                    Serial2.write((uint8_t)0x06);

                    Serial.printf(
                        "RX PACKET: %u | CRC OK\n",
                        rxFrame.seq_num
                    );
                }
                else {
                    Serial.println("BUFFER FULL");
                }
            }

            else {
                Serial.println("CRC ERROR");
            }

            // Reset parser
            index = 0;
            expectedLength = 0;
        }

        // Perlindungan buffer
        if (index >= sizeof(raw)) {
            index = 0;
            expectedLength = 0;
        }

        // Memperbarui flow control
        digitalWrite(
            PIN_UART_CTS,
            (buf->count() >= 100) ? HIGH : LOW
        );
    }
}
