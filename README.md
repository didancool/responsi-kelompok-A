# responshi

Rantai transfer file gambar dari **Laptop 1** ke **Laptop 2** melalui empat board ESP32 yang dirangkai bertingkat. Tiga hop pertama memakai kabel (WebSocket → UART → SPI), hop terakhir memakai radio **EByte E220-900T22D** (UART transparan, bukan LoRa SPI). Tujuannya agar gambar tetap sampai walau kedua ujung terpisah jarak.

## Arsitektur

```
laptop1_sender.py
      │  WebSocket (AP ESP32-1, ws://192.168.4.1:81/)
      ▼
   ESP32-1        WebSocket RX ──► UART TX
      │  921600 8N1, CTS di GPIO4
      ▼
   ESP32-2        UART RX ──► SPI Master
      │  SPI 1 MHz, MODE0, 252 byte/frame, READY di GPIO21
      ▼
   ESP32-3        SPI Slave ──► E220 LoRa TX
      │  115200 8N1 transparan, M0=25 M1=26 AUX=27
      ▼   ══════ udara ══════
   ESP32-4        E220 LoRa RX ──► USB Serial
      │  921600
      ▼
laptop2_receiver.py
```

Setiap hop menyimpan frame di ring buffer 128 slot sebelum diteruskan, sehingga tiap tahap bisa menahan laju tahap sebelumnya saat antrean menumpuk.

## Peta direktori

| Path | Isi |
|---|---|
| `ESP32_1_Main/` | Firmware **ESP32-1**: AP WiFi + WebSocket server + UART TX |
| `uartspi/` | Firmware **ESP32-2**: UART RX + SPI master |
| `spilora/` | Firmware **ESP32-3**: SPI slave + LoRa TX (stop-and-wait) |
| `SubtimD_LoRa/SubtimD_LoRa/ESP32_3_Transmitter/` | ⚠️ Nama menyesatkan: ini firmware **ESP32-4 (receiver)**, bukan transmitter |
| `SubtimD_LoRa/SubtimD_LoRa/receiver/` | `laptop2_receiver.py` + contoh hasil |
| `sender py/` | `laptop1_sender.py` + `hasil.jpg` (gambar uji 20.173 byte) |
| `MASTERSPI/`, `SLAVESPI/` | Sketch uji SPI terpisah |
| `sender py.zip` | Arsip lama folder `sender py/` |

## Format paket

Semua hop memakai `DataFrame` yang sama (dari `ProtocolContract.h`), dikirim **apa adanya** di atas kabel tetapi dengan CRC dipindah ke belakang payload aktif:

```c
#pragma pack(push, 1)
struct DataFrame {
  uint8_t  sof[2];        // 0xAA 0x55
  uint8_t  pkt_type;      // 0x01 DATA, 0x02 ACK_MASK, 0x03 EOF_FIN
  uint16_t session_id;    // acak per transfer
  uint16_t seq_num;       // 0..total-1, EOF = total
  uint16_t total_chunks;
  uint8_t  payload_len;   // 1..240
  uint8_t  payload[240];
  uint16_t crc16;         // di struct: offset 250
};
#pragma pack(pop)
```

Di udara/kabel urutannya:

```
[sof 2] [type 1] [session 2] [seq 2] [total 2] [len 1] [payload len] [crc16 2 LE]
 0..1     2        3..4        5..6      7..8       9        10..         10+len
```

- CRC memakai **CRC-16/CCITT-FALSE** (init `0xFFFF`), dihitung atas byte `0 … 9+payload_len`. Di ESP32: `~esp_rom_crc16_be(0x0000, data, len)`; di Python: `binascii.crc_hqx(body, 0xFFFF)`.
- **CRC di wire berada di `10 + payload_len`**, bukan offset 250. Setiap hop menyalin ulang posisinya secara eksplisit.
- **Ada dua ukuran struct.** `ESP32_1_Main` memakai `payload[188]` (struct 200 byte); `spilora`, `uartspi`, dan firmware ESP32-4 memakai `payload[240]` (struct 252 byte). Wire tetap kompatibel karena panjang selalu dibawa `payload_len` — jangan "menyeragamkan" struct ini.
- `laptop1_sender.py` memotong gambar per **188 byte** (`CHUNK_SIZE`), `laptop2_receiver.py` menerima sampai **240 byte**.
- ACK_MASK selalu berukuran 14 byte di hop LoRa (10 header + 2 payload + 2 CRC) dan 12 byte di hop WebSocket.

## Mekanisme ACK per hop

| Hop | Media | ACK | Timeout / flow control |
|---|---|---|---|
| laptop1 → ESP32-1 | WebSocket | `ACK_MASK` per frame (bit 0 = 0x01) | Sender memblokir di `ws.recv()`; ACK hanya dikirim jika frame masuk antrean |
| ESP32-1 → ESP32-2 | UART 921600 | satu byte `0x06` per frame | Retransmit 25 ms; CTS GPIO4 HIGH = tahan; dedup berdasarkan frame terakhir |
| ESP32-2 → ESP32-3 | SPI 1 MHz | tidak ada | Pin READY (GPIO21) HIGH saat antrean slave ≥ 100 slot |
| ESP32-3 → ESP32-4 | E220 LoRa | `ACK_MASK` 14 byte | **Stop-and-wait**: 1 frame menunggu ACK; timeout 3500 ms |
| ESP32-4 → laptop2 | USB 921600 | tidak ada | Satu arah; host merakit ulang per `seq_num`, menunggu EOF_FIN + SHA-256 |

**Stop-and-wait di hop LoRa** (`spilora/SubtimD_LoRa.h`) punya tiga state:

- `IDLE` — ambil satu frame dari buffer, kirim ke E220.
- `TX_WAIT` — tunggu UART selesai + AUX kembali HIGH (modul selesai memancar), maksimal 5 detik.
- `WAIT_ACK` — tunggu ACK_MASK yang bit-nya cocok. Timeout 3500 ms → kirim ulang frame yang sama.

ACK diterima hanya jika `pkt_type == 0x02`, `payload_len == 2`, `session_id` cocok, `seq_num` sama dengan window base frame aktif, dan bit `seq_num % 16` bernilai 1.

Di sisi receiver (`SubtimD_LoRa.h` versi ESP32-4) ACK dikirim setelah jalur hening **80 ms** (atau 60 ms jika window dianggap lengkap), dan hanya jika AUX modul HIGH. Frame duplikat tidak di-push dua kali; frame dari window lama di-ACK ulang.

## Konfigurasi radio E220

| Item | Nilai |
|---|---|
| Pin | RX=16, TX=17, M0=25, M1=26, AUX=27 |
| Mode operasi | transparan (M0=LOW, M1=LOW) |
| UART data | 115200, 8N1 |
| UART mode config | 9600, 8N1 |
| Konfigurasi | ditulis sendiri saat boot |

Kedua board (ESP32-3 dan ESP32-4) masuk mode konfigurasi saat `setup()`, mengirim frame `C0 00 06 00 00 E6 00 48 00`, lalu kembali ke mode transparan pada 115200 bps. Hasilnya dicetak saat boot:

```
[INFO] E220 cfg=OK rlen=9 reg0=0xE6 ch=0x48 aux=1
```

`cfg` dan `ch` **harus sama di kedua board**. Kalau tidak, kedua modul berada di channel/air-rate berbeda dan link tidak akan pernah tersambung.

## Cara menjalankan

1. Nyalakan ESP32-1 … ESP32-4. Pastikan keduanya (3 dan 4) mencetak `cfg=OK`.
2. Jalankan penerima lebih dulu:

   ```powershell
   python "SubtimD_LoRa\SubtimD_LoRa\receiver\laptop2_receiver.py" -p COM7
   ```

3. Sambungkan laptop1 ke AP `ESP32_BRIDGE_AP`, lalu kirim gambar:

   ```powershell
   python "sender py\laptop1_sender.py" "sender py\hasil.jpg"
   ```

4. Hasil tersimpan sebagai `hasil_terima.jpg`. Script penerima memverifikasi SHA-256 dan akan gagal jika ada chunk yang hilang.

> Jalankan `laptop2_receiver.py` **sebelum** transfer. Kalau port ESP32-4 tidak dibaca siapa pun, antrean 128 slot bisa penuh dan receiver berhenti meng-ACK frame baru.

## Membaca log

### ESP32-3 (`[STAT]`, tiap 1 detik)

```
[STAT] Buf: 12/128 (READY) | SPI_In:42 | LoRa:WAIT_ACK (Seq:41, Mask:0x0002, AUX:IDLE) |
       TX:42 (+1) | Retry:0 (+0) | Done:41 (+1) | Ack:41/0 RxB:42
```

| Field | Arti |
|---|---|
| `Buf` | Isi ring buffer ESP32-3 (menahan SPI saat ≥ 100) |
| `LoRa` | State: `IDLE`, `TX_WAIT`, `WAIT_ACK` |
| `Seq` | Nomor frame yang sedang dikirim/ditunggu |
| `Mask` | Mask ACK terakhir yang diterima |
| `AUX` | `IDLE` = modul siap, `BUSY` = sedang memancar |
| `TX` | Jumlah frame yang ditulis ke E220 |
| `Retry` | Jumlah kirim ulang karena timeout ACK |
| `Done` | Jumlah frame yang ACK-nya cocok |
| `Ack` / `AckBad` | ACK diterima / frame RX gagal CRC |
| `RxB` | Total byte diterima dari E220 |

### ESP32-4 (`[ESP]`, tiap 2 detik, tampil di terminal laptop2)

```
[ESP] rx=8400 ok=42 bad=0 ack=42 base=32 mask=0x03FF antre=1 aux=1 cfg=1
```

| Field | Arti |
|---|---|
| `rx` | Byte diterima dari E220 |
| `ok` / `bad` | Frame valid / gagal CRC |
| `ack` | ACK yang dikirim |
| `base` / `mask` | Window ACK terakhir |
| `antre` | Isi ring buffer menuju USB (mendekati 127 = penuh) |
| `aux` | Level pin AUX saat sampel |
| `cfg` | Hasil konfigurasi E220 saat boot |

## Status & masalah yang diketahui

Link LoRa saat ini **macet setelah beberapa frame pertama**: `[LORA RETRY]` muncul, tetapi ACK yang cocok tidak pernah datang.

Yang sudah dieliminasi:

- Konfigurasi E220 — `cfg=OK` di kedua board.
- Kabel AUX — pin berganti-ganti `IDLE`/`BUSY` secara normal.
- Antrean receiver — `laptop2_receiver.py` berjalan, `antre` tidak penuh.

Tiga kandidat yang masih terbuka:

1. Frame tidak sampai ke ESP32-4 (masalah RF/modul).
2. ACK sampai tetapi ditolak karena `base`/bit tidak cocok.
3. ACK tidak pernah dikirim oleh ESP32-4 (gerbang AUX atau state ACK).

Pembeda yang paling cepat: lihat `rx`/`ok`/`ack` di `[ESP]` saat `TX` di ESP32-3 naik.

> **Catatan diagnosis:** ACK yang datang tetapi tidak lolos pengecekan saat ini **tidak dihitung dan tidak dicetak** — blok `if` di `spilora/SubtimD_LoRa.h` tidak punya cabang `else`. Akibatnya "tidak menerima ACK" dan "menerima ACK tapi ditolak" terlihat identik di layar. Menambahkan counter `mismatch` adalah langkah diagnosis pertama yang disarankan.

## Catatan penting

- Jangan mengubah layout `DataFrame` — struct ini dipakai bersama oleh SPI hop dan kedua script Python.
- CRC selalu berada di `10 + payload_len` pada jalur wire, bukan di offset 250.
- `CHUNK_SIZE` di `laptop1_sender.py` harus tetap **188** agar muat di `payload[188]` milik ESP32-1.
- Pin READY (GPIO21) HIGH berarti **slave menahan**; jangan balik polaritasnya.
- `Serial.setTxBufferSize(2048)` di ESP32-4 wajib dipanggil **sebelum** `Serial.begin()`.
