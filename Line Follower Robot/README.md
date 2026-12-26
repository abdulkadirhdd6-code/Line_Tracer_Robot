# Robot Line Follower – Kelompok 2

Arena Mini Competition – Line Follower, ITS Robotics (Kabinet Potentia).

## Anggota
| No | Nama | NRP |
|---|---|---|
| 1 | Ridhallah Achmad Mukhlis | 2040241002 |
| 2 | Adji Wahyudi | 2040241034 |
| 3 | Abdul Kadir Al Hadad | 2040241048 |
| 4 | Attila Jenar Widyananda | 2040241080 |

## Perangkat keras
- Mikrokontroler: ESP32-WROOM-32 (PCB custom)
- Sensor: 14 sensor IR, dibaca lewat multiplexer CD74HC4067
- Penggerak: 2 motor DC, driver BTS7960B
- Daya: baterai 3S 11,1 V
- Input: 6 tombol (UP, DOWN, LEFT, RIGHT, OK, BACK)
- Layar: OLED 128x64 virtual, tampil di dashboard WiFi

## Isi repositori
| Folder / file | Keterangan |
|---|---|
| `source/kode_coy_tuned/kode_coy_tuned.ino` | Source code program (C1) |
| `binary/kode_coy_tuned.ino.bin` | Binary hasil compile (C2) |
| `binary/kode_coy_tuned.ino.merged.bin` | Binary utuh, di-flash dari alamat 0x0 |
| `docs/Flowchart_Program_Line_Follower.pdf` | Flowchart program dan diagram blok (C3) |
| `docs/Diagram_Blok_Robot_Line_Follower.png` | Diagram blok perangkat keras |

## Cara compile
1. Pasang Arduino IDE 2.x dan board **esp32** (Espressif) lewat Boards Manager.
2. Pasang library lewat Library Manager: **Adafruit GFX Library** dan **Adafruit SSD1306**. Library lain (`WiFi`, `WebServer`, `ArduinoOTA`, `Preferences`, `Wire`) sudah ikut paket ESP32.
3. Buka `kode_coy_tuned.ino`. Nama folder sketch harus sama dengan nama file.
4. Pilih board **ESP32 Dev Module**, lalu *Sketch → Verify/Compile*.
5. Untuk membuat binary: *Sketch → Export Compiled Binary*.

## Cara memasukkan program ke robot
- Lewat kabel USB: upload dari Arduino IDE, atau flash `merged.bin` dari alamat `0x0` (mis. dengan esptool).
- Lewat WiFi (OTA): sambungkan ke WiFi robot, lalu upload dari Arduino IDE ke port jaringan.

## Cara memakai dashboard
1. Nyalakan robot. Robot membuat WiFi sendiri bernama **SpeedBot** (password `12345678`).
2. Sambungkan HP atau laptop ke WiFi itu.
3. Buka `http://192.168.4.1` di browser.
4. Dashboard menampilkan layar OLED virtual dan tombolnya. Kalibrasi sensor dilakukan di layar Kalibrasi sebelum robot dijalankan.
