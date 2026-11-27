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
| `tools/` | `lora_tester.py` — uji hop LoRa saja lewat USB, tanpa ESP32-1/2 |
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
| ESP32-3 → ESP32-4 | E220 LoRa | `ACK_MASK` 14 byte per window | **Selective repeat window-16**: satu ACK meng-cover 16 frame; timeout 1200 ms + retransmisi cepat dari ACK parsial |
| ESP32-4 → laptop2 | USB 921600 | tidak ada | Satu arah; host merakit ulang per `seq_num`, menunggu EOF_FIN + SHA-256 |

**Selective repeat window-16 di hop LoRa** (`spilora/SubtimD_LoRa.h`) memakai mask 16-bit yang sudah ada di `ACK_MASK`. Window = 16 slot, `base = (seq / 16) * 16`:

- `FILL` — kumpulkan frame window aktif dari ring buffer; kirim hanya setelah semuanya ada.
- `BURST` — kirim `present & expected & ~sent` berurutan, tiap frame digerbangi `AUX HIGH`.
- `WAIT_ACK` — satu ACK_MASK mewakili seluruh window. Bit yang belum di-ACK langsung dikirim ulang (tanpa menunggu timeout); 1200 ms hanya jaring terakhir.

Jumlah frame wajib per window (termasuk EOF_FIN di `seq == total`):

```
n = total_chunks - base + 1
expected = (n >= 16) ? 0xFFFF : (1 << n) - 1
```

Untuk 108 chunk: window 0..80 → `0xFFFF`, window 96 → `0x1FFF` (12 DATA + EOF). ACK diterima hanya jika `pkt_type == 0x02`, `payload_len == 2`, `session_id` dan `total_chunks` cocok, serta `seq_num == base`.

Di sisi receiver (`SubtimD_LoRa.h` versi ESP32-4) ACK dikirim **40 ms** setelah byte terakhir bila window lengkap; bila window bolong, setelah jalur hening `loraAckIdleMs` (otomatis: waktu udara satu frame + 40 ms, minimum 80 ms). Bila AUX tetap LOW, ACK dipaksa keluar setelah 200 ms. Frame duplikat tidak di-push dua kali; frame window lama dijawab dengan mask sebenarnya (bukan klaim `0xFFFF` buta).

## Konfigurasi radio E220

| Item | Nilai |
|---|---|
| Pin | RX=16, TX=17, M0=25, M1=26, AUX=27 |
| Mode operasi | transparan (M0=LOW, M1=LOW) |
| UART data | 115200, 8N1 |
| UART mode config | 9600, 8N1 |
| Air data rate | **62.5 kbps** (`LORA_AIR_62K5`) |
| Channel | `0x48` → 922.125 MHz |
| TX power | 22 dBm (`LORA_PWR_22DBM`) |
| Konfigurasi | ditulis sendiri saat boot |

Kedua board (ESP32-3 dan ESP32-4) masuk mode konfigurasi saat `setup()`, menulis register E220, lalu kembali ke mode transparan pada 115200 bps. Nilai air rate, channel, alamat, dan power diatur lewat `#define LORA_CFG_*` di masing-masing `.ino`. Hasilnya dicetak saat boot:

```
[INFO] E220 cfg=OK rlen=9 reg0=0xE7 ch=0x48 aux=1
```

`cfg`, `reg0`, dan `ch` **harus sama di kedua board**. Kalau tidak, kedua modul berada di channel/air-rate berbeda dan link tidak akan pernah tersambung. Firmware **menimpa** EEPROM modul setiap boot, jadi perubahan lewat `RF_Setting(E220-RD)` akan hilang — ubah `LORA_CFG_*` di kedua sketch.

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

## Uji hop LoRa saja (tanpa ESP32-1/2)

Untuk menguji **hanya** ESP32-3 → E220 → ESP32-4 tanpa merakit rantai penuh:

1. Set `#define LORA_TEST_USB 1` di `spilora/spilora.ino`, lalu flash ESP32-3.
   Di mode ini frame masuk lewat USB — bukan SPI — dan setiap frame yang masuk
   antrean dibalas satu byte `0x06` sebagai backpressure.
2. Flash ESP32-4 seperti biasa.
3. Jalankan:

   ```powershell
   python tools/lora_tester.py --src COM3 --dst COM7 --file "sender py/hasil.jpg"
   ```

Frame dikirim ke ESP32-3 lewat USB (pengganti jalur SPI), dirakit kembali dari
USB ESP32-4, lalu diverifikasi SHA-256. Tanpa `--dst`, script hanya mengirim
selama `--duration` detik dan menampilkan log ESP32-3 — berguna untuk menguji
sisi kirim saja.

Kembalikan `LORA_TEST_USB` ke `0` sebelum board dipakai di rantai penuh.

## Membaca log

### ESP32-3 (`[STAT]`, tiap 1 detik)

```
[STAT] Buf: 12/128 (READY) | SPI_In:42 | LoRa:WAIT_ACK base:32 P:FFFF A:FFFF E:FFFF AUX:IDLE |
       TX:58 (+16) Retry:0 (+0) Done:3 (+1) Ack:3 Stale:0 Bad:0 AuxTO:0 Hole:0 Stall:0ms
```

| Field | Arti |
|---|---|
| `Buf` | Isi ring buffer ESP32-3 (menahan SPI saat ≥ 100) |
| `LoRa` | State: `FILL`, `BURST`, `WAIT_ACK` |
| `base` | Window base frame yang sedang dikirim |
| `P` / `A` / `E` | Mask present / acked / expected window aktif |
| `AUX` | `IDLE` = modul siap, `BUSY` = sedang memancar |
| `TX` | Jumlah frame yang ditulis ke E220 |
| `Retry` | Kirim ulang karena timeout ACK 1200 ms |
| `Done` | Jumlah **window** yang selesai (bukan frame) |
| `Ack` | ACK yang cocok diterima |
| `Stale` | ACK valid tapi base/sesi/total tidak cocok |
| `Bad` | Frame RX dari LoRa gagal CRC/tipe |
| `AuxTO` | AUX tidak pernah HIGH saat burst |
| `Hole` | Window dibuang karena frame upstream hilang permanen |
| `Stall` | Lama maksimum menunggu frame dari upstream (ms) |

### ESP32-4 (`[ESP]`, tiap 2 detik, tampil di terminal laptop2)

```
[ESP] rx=12800 ok=64 uniq=64 dup=0 full=0 old=0 bad=0 ack=4 part=0 idle=0 auxF=0 base=32 mask=0xFFFF antre=2 aux=1 cfg=1
```

| Field | Arti |
|---|---|
| `rx` | Byte diterima dari E220 |
| `ok` / `bad` | Frame valid / gagal CRC |
| `uniq` / `dup` | Frame unik yang disimpan / duplikat |
| `full` | Frame dibuang karena ring buffer penuh |
| `old` | Frame dari window lama |
| `ack` | ACK yang dikirim |
| `part` / `idle` | ACK dengan mask tidak lengkap / ACK karena idle |
| `auxF` | ACK dipaksa keluar saat AUX LOW |
| `base` / `mask` | Window ACK terakhir |
| `antre` | Isi ring buffer menuju USB (mendekati 127 = penuh) |
| `aux` / `cfg` | Level pin AUX / hasil konfigurasi E220 |

## Status & tuning

Hop LoRa sudah diubah dari stop-and-wait ke **selective repeat window-16**. Pada 62.5 kbps, throughput teoritis naik dari ~1,7 KB/s menjadi ~6,4 KB/s (≈3,6×); 108 chunk turun dari ~11 detik menjadi ~3 detik.

Yang harus terlihat saat sehat:

- ESP32-3: `Done:+1` setiap window (7 window untuk 108 chunk), `Retry:0`, `Stale:0`, `Hole:0`, `AuxTO:0`.
- ESP32-4: `uniq` = `ok`, `full:0`, `old:0`, `idle:0`, `antre` kembali ke 0.
- laptop2: `108/108` + `[sukses]` dan SHA-256 cocok.

Kalau tidak sehat:

| Gejala | Artinya |
|---|---|
| `idle` naik | `loraAckIdleMs` terlalu kecil untuk air rate saat itu |
| `AuxTO` naik | modul atau kabel AUX bermasalah, bukan protokol |
| `Stale` naik | base/sesi sender dan receiver berbeda |
| `Hole` naik | frame hilang di upstream (SPI/UART), bukan di radio; SHA akan gagal |
| `full` naik | laptop2 tidak membaca port ESP32-4 |
| `Retry` terus naik | ACK tidak sampai; cek `rx`/`ok` di `[ESP]` |

### Knob tuning

| Knob | Lokasi | Default | Efek |
|---|---|---|---|
| `LORA_CFG_AIR_RATE` | kedua `.ino` | `LORA_AIR_62K5` | Naikkan untuk cepat, turunkan untuk jangkauan. **Harus sama di kedua board.** |
| `LORA_CFG_POWER` | kedua `.ino` | `LORA_PWR_22DBM` | Turunkan bila ingin hemat daya |
| `LORA_WIN_SLOTS` | sender | `16` | Maksimum 16 (batas mask 16-bit) |
| `LORA_ACK_TIMEOUT_MS` | sender | `1200` | Jaring terakhir bila ACK hilang total |
| `ACK_TURNAROUND_MS` | receiver | `40` | ACK cepat untuk window lengkap; jangan < 30 |
| `loraAckIdleMs` | receiver (otomatis) | air-time + 40 ms | Jeda ACK untuk window bolong |

Rollback ke versi stop-and-wait:

```powershell
git checkout c8f3076 -- spilora/SubtimD_LoRa.h spilora/spilora.ino `
  SubtimD_LoRa/SubtimD_LoRa/ESP32_3_Transmitter/SubtimD_LoRa.h `
  SubtimD_LoRa/SubtimD_LoRa/ESP32_3_Transmitter/ESP32_3_Transmitter.ino
```

## Catatan penting

- Jangan mengubah layout `DataFrame` — struct ini dipakai bersama oleh SPI hop dan kedua script Python.
- CRC selalu berada di `10 + payload_len` pada jalur wire, bukan di offset 250.
- `CHUNK_SIZE` di `laptop1_sender.py` harus tetap **188** agar muat di `payload[188]` milik ESP32-1.
- Pin READY (GPIO21) HIGH berarti **slave menahan**; jangan balik polaritasnya.
- `Serial.setTxBufferSize(2048)` di ESP32-4 wajib dipanggil **sebelum** `Serial.begin()`.
