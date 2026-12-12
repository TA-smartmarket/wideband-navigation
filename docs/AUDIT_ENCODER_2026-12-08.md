# Audit encoder AS5600 — 8 Desember 2026

Audit sumber, tes host, status dashboard saat ini, dan rekaman sesi COM9
sebelumnya. Tidak mengubah firmware/flag, tidak upload, dan tidak menggerakkan
motor selama audit ini. Flag lokal tetap `NAVIGATION_ENABLE_WHEEL_CLOSED_LOOP=0`.

## Kesimpulan

Belum terbukti bahwa penyebab awal adalah encoder rusak atau gagal
diinisialisasi. Kode proyek mencampurkan beberapa kondisi berbeda menjadi
pesan `Menunggu AS5600`. Kode pembacaan sensor dan validasi proyek juga berbeda
dari sketch mandiri yang diberikan pengguna.

Saat ini dashboard menerima `encoder_feedback_enabled=false`, tanpa paket
`wheel_telemetry`. Ini sesuai dengan flag 0: pembacaan AS5600, task wheel
control, odometri encoder, dan publikasi wheel telemetry tidak dijalankan.
Tampilan menunggu pada kondisi ini menyesatkan.

## Arsitektur dan berkas yang diperiksa

- Panduan: `AGENTS.md`, `README.md`, `docs/architecture.md`,
  `docs/data_contract.md`, `docs/ENCODER_CALIBRATION.md`.
- Konfigurasi: `config/navigation.json`, `platformio.ini`,
  `firmware/include/app_config.hpp`, `pin_config.hpp`, dan flag lokal terpilih.
- Firmware: `as5600_encoder.hpp/.cpp`, `wheel_control.hpp/.cpp`, `main.cpp`,
  `telemetry.hpp/.cpp`, `config_store.cpp`, dan jalur serial output.
- Core: `wheel_encoder.hpp/.cpp`, odometri/PID roda beserta tes terkait;
  antarmuka `c_api.h` dan `navigation_fsm.hpp`.
- Dashboard: `main.py`, bridge serial/MQTT, `static/app.js`, dan tes terkait.
- Sketch encoder lampiran dan rekaman `hardware_logs/reupload_2026-12-08/`.

Pembacaan hardware berada di firmware; unwrap, RPM, dan validasi ada di core
C++ bersama. Dashboard hanya menerima telemetri. Tidak ditemukan kebutuhan
untuk menggandakan algoritma navigasi atau odometri di Python.

## Temuan, berdasarkan dampak

1. **Tinggi — status web tidak membedakan nonaktif, belum ada data, dan fault.**
   `app.js:setTelemetry()` hanya memilih antara `AS5600 sehat` dan
   `Menunggu AS5600` pada sumber encoder. Flag `encoder_feedback_enabled`,
   umur wheel telemetry, dan `encoder_diagnostics` tidak digunakan untuk
   menjelaskan kegagalan. Backend juga mengubah health menjadi false ketika
   paket wheel melewati 1,5 detik, sehingga sensor fault dan telemetry timeout
   terlihat sama. Perbaikan yang disarankan: tampilkan status terpisah dan
   diagnostik tiap sensor, tanpa menjadikan data lama sebagai data valid.

2. **Tinggi — keberhasilan init bukan pemeriksaan sensor.**
   `DualAs5600::begin()` hanya mengonfigurasi tracker dan memanggil
   `TwoWire::begin()`. Tidak ada pembacaan alamat/register sensor pada tahap
   itu. `main.cpp` tetap mencetak `dual AS5600 + wheel PID initialized`.
   Tes host berhasil mereproduksi init sukses ketika pembacaan sensor kanan
   selalu gagal. Ini menjelaskan mengapa log init tidak cukup untuk menyatakan
   kedua sensor siap. Perlu membedakan bus initialized dan sensor ready.

3. **Tinggi — anggaran waktu I2C tidak menjamin kontinuitas tracker.**
   Task roda menargetkan 10 ms. Default timeout Wire adalah 50 ms per
   transaksi; pembacaan dual sensor mempunyai beberapa transaksi berurutan.
   Tracker dengan batas 600 RPM menolak interval >=50 ms untuk menghindari
   salah hitung putaran. Setelah jeda ambigu, timestamp baseline dipertahankan
   dan sampel berikutnya tetap ditolak sampai reset tracker eksplisit.
   Ini perilaku keselamatan yang diuji, bukan alasan untuk melonggarkan
   validasi. Sketch mandiri justru menginisialisasi ulang baseline setelah
   pembacaan gagal. Perbedaan ini membuat sketch bisa kembali menampilkan
   sudut ketika proyek masih fault. Belum terbukti bahwa timeout I2C merupakan
   pemicu pertama pada hardware ini.

4. **Sedang — counter komunikasi juga menghitung penolakan matematis.**
   `DualAs5600::sample()` memanggil `markCommunicationFailure()` ketika
   `tracker.update()` menolak timestamp/kecepatan, walaupun transaksi I2C
   sukses. Tes dengan timestamp duplikat mereproduksi rejected=1 dan
   communicationFailures=1 tanpa kesalahan bus. Pada rekaman terakhir, kiri
   mempunyai failures=1988 dan rejected=1987. Counter tersebut tidak dapat
   dipakai untuk menyimpulkan 1988 kegagalan fisik I2C.

5. **Sedang — diagnostik magnet dapat menyimpan nilai lama.**
   Jika pembacaan register gagal, `As5600Device::read()` mengembalikan false
   tanpa menghapus parameter `magnet_detected`. Tes mereproduksi flag magnet
   masih true setelah read gagal, sementara status register diset nol.
   Gate motor menggunakan hasil read/tracker sehingga temuan ini tidak
   membuktikan motor bisa berjalan dengan feedback invalid.

6. **Sedang — serial sudah hampir/penuh pada publikasi 5 Hz.**
   Rekaman sebelum tambahan diagnostik berisi rata-rata 1133 byte navigation,
   1030 byte wheel, dan 216 byte verification per siklus: sekitar 11.896 byte/s
   pada 5 Hz, melebihi kapasitas payload 11.520 byte/s untuk UART 115200 8N1,
   belum termasuk log/ack. Interval aktual median sekitar 207 ms.
   Diagnostik tambahan menambah payload. Penulisan serial dan mutex bersifat
   blocking; task navigasi juga mencetak log/event dan berebut jalur ini.
   Rekaman menunjukkan control-loop overruns. Ini risiko latensi dan
   freshness, tetapi bukan bukti langsung penyebab read sensor kanan gagal.

## Bukti hardware dan batas interpretasi

Rekaman historis ketika flag 1 menunjukkan wheel telemetry sempat sehat,
kemudian fault dan E-stop, dengan hitungan STEP tetap nol pada percobaan
tersebut. Pada sesi diagnostik berikutnya sensor kanan tidak mempunyai sampel
valid sejak boot (`right_timestamp_us=0`), sementara kiri menghasilkan sampel.
Status kanan nol diset kode ketika pembacaan salah satu register gagal;
status itu bukan bukti mandiri kerusakan sensor, tidak adanya magnet, atau
kesalahan kabel. Sesi diagnostik tersebut memakai timeout percobaan 5 ms yang
sudah dikembalikan ke default di sumber; hasilnya tidak boleh digeneralisasi
ke konfigurasi final atau dibandingkan tanpa memperhatikan versi firmware.

Proyek memerlukan MD dan tidak adanya warning magnet; sketch pengguna hanya
menolak MD=0 dan tetap menampilkan angka saat warning weak/strong. Perbedaan
kebijakan ini direproduksi dengan bus tiruan, tetapi belum dibuktikan sebagai
penyebab pada hardware pengguna. Mapping/direction motor yang sekarang telah
dikonfirmasi pengguna berfungsi, terpisah dari audit encoder.

## Verifikasi

- `pio test -e native -f test_encoder_odometry -f test_input_safety`:
  15 kasus lulus, compiler MSYS2 UCRT64.
- `python -m unittest dashboard.test_safety dashboard.test_mission`:
  14 kasus lulus.
- `node --test dashboard/test_controls.cjs`: 4 kasus lulus.
- Harness C++ sementara mengompilasi `as5600_encoder.cpp` asli dan tracker
  asli dengan bus Wire tiruan: lima pemeriksaan di atas lulus sebagai
  reproduksi perilaku, bukan verifikasi hardware I2C.
- GET `/api/state`: serial COM9 terhubung, firmware IDLE,
  feedback disabled, tidak ada wheel telemetry. Tidak ada command gerak/reset
  atau perubahan mode selama audit.

Prioritas tindak lanjut: perjelas status web dan kategori diagnostik terlebih
dahulu, lalu uji pembacaan kedua bus dengan motor tetap diinhibisi dan
konfigurasi firmware yang tercatat. Jangan mengaktifkan closed-loop sebagai
perbaikan tampilan atau menghapus latch E-stop untuk mengatasi pesan menunggu.

## Tindak lanjut: inisialisasi fisik dengan flag 1

Atas permintaan pengguna setelah audit, flag closed-loop diaktifkan kembali
dan firmware di-upload ke COM9. Perubahan: hapus flag magnet lama saat read
gagal, jangan hitung penolakan tracker sebagai kegagalan pembacaan, perjelas
pesan konfigurasi bus/status web, serta turunkan publikasi ke 2 Hz/500 ms
untuk memberi ruang UART. Sampling/kontrol roda tetap 100 Hz; validasi gap,
magnet, dan latch E-stop dipertahankan. Mapping/DIR motor tidak diubah.

Telemetri fisik teramati sampai uptime lebih dari 100 detik: kedua status
sensor 103 (MD aktif tanpa warning weak/strong), timestamp kedua encoder
bertambah, `encoder_healthy=true`, kegagalan read=0, rejected=0,
deadline misses=0, tracking fault=false, state IDLE. Bukti berada di
`hardware_logs/encoder_initialization_2026-12-08/baseline.jsonl` dan
`stability.jsonl`. Ini memverifikasi akuisisi sensor ketika diam pada firmware
tersebut; tidak membuktikan polaritas feedback atau loop PID saat bergerak,
dan tidak mengisolasi satu penyebab tunggal kegagalan sesi lama.

Pada pengamatan lanjutan setelah 100 detik, counter kegagalan baca kiri
bertambah satu; kedua encoder kemudian tetap sehat, rejected=0, deadline
misses=0, dan tidak ada tracking fault. Snapshot akhir beserta SHA-256 binary
tersimpan di `hardware_logs/encoder_initialization_2026-12-08/verified.json`.
Karena ada kegagalan baca sementara, sesi ini tidak boleh dilaporkan sebagai
operasi bebas error atau bukti kesiapan PID roda bergerak.

Pemeriksaan tambahan: `python scripts/test_as5600_driver.py` mengompilasi
driver asli dengan Wire tiruan dan menguji read valid, timestamp ditolak,
bus error, short read, serta warning magnet. Semua assert lulus. Lima tes
JavaScript (termasuk lima kondisi tampilan encoder) dan 14 tes dashboard
terkait lulus; validasi konfigurasi dan build/upload ESP32 berhasil.
