# Audit kondisi macet setelah kontrol manual, 9 Desember 2026

Pembaruan kebijakan atas instruksi operator: firmware sekarang memisahkan
FAULT_STOP otomatis dari E-stop. Hanya command E-stop operator yang mengunci
E-stop; detail perilaku terbaru ada di `MOTION_CONTROL.md`. Bukti kejadian
dan pengujian di bawah merekam firmware sebelum perubahan kebijakan ini.

## Bukti kejadian aktual

Snapshot sebelum reset disimpan pada
`hardware_logs/manual_lock_audit_20261209/fault_snapshot.json`.
ESP masih mengirim telemetri COM9: ini bukan bukti CPU hang atau kehilangan
daya. State EMERGENCY_STOP, fault_reason **right_tracking**, sensor healthy,
I2C failures/rejected 0, wheel deadline misses 0. Target/output sudah nol.

Riwayat `logs/hardware_20261209_130354.jsonl` mencatat:

| Uptime ms | Target kanan RPM | Feedback kanan RPM | Error RPM | Fault |
| --- | ---: | ---: | ---: | --- |
| 600522 | 23.438 | 2.627 | 20.811 | none |
| 601023 | 51.130 | -44.244 | 95.374 | none |
| 601522 | 51.130 | -45.239 | 96.369 | none |
| 602029 | 0 | -5.137 | 0 setelah reset controller | right_tracking |

`WheelVelocityController` memicu fault jika absolut error >25 RPM selama
500 ms. WheelControlSystem mematikan driver dan mempertahankan E-stop.
TaskNavigation meneruskan latch ke FSM. Manual berikutnya tidak boleh
mengaktifkan kembali motor selama latch aktif. Ini menjelaskan mengapa
perangkat masih online, tetapi tidak merespons gerakan setelah kejadian.
Heartbeat timeout hanya menghentikan target dan bukan penyebab latch
right_tracking tersebut.

Status sensor healthy memverifikasi akuisisi/timestamp/magnet, bukan
kebenaran sudut terhadap poros. Kanan dapat melaporkan +10 sampai -45 RPM
pada window ini; kiri mengikuti target. Operator memastikan magnet kanan
diametral seperti kiri. Belum terbukti apakah sumbernya sensor/kopling/medan
magnet atau gerakan mekanis motor kanan yang tidak mengikuti STEP.
Mengubah inversion, menaikkan ambang fault, atau mematikan feedback tidak
dibuktikan dapat memperbaiki sebab ini.

## Defek software yang ditemukan dan diperbaiki

Heartbeat manual sebelumnya selalu memanggil `fsm.stopNavigation()`, yang
mereset executor dan mencetak INFO ke UART pada setiap heartbeat. Log
menunjukkan banyak pesan stop dan loop overrun sekitar 160 ms terhadap
periode 50 ms. UART dan mutex serial dapat memblokir navigation task saat
telemetri panjang sedang dikirim. Perbaikan: transfer dari autonomous ke
manual sekali saat mengambil kepemilikan; heartbeat berikutnya hanya
memperbarui command. Manual ketika latch aktif tidak mengambil kepemilikan
lagi dan tidak menghasilkan stop log berulang.

STOP/CANCEL juga membuang `command_manual_update` yang sudah antre agar
heartbeat sebelumnya tidak mengambil kembali kepemilikan manual pada
siklus pemrosesan stop yang sama. Ini tidak mengubah latch tracking.

UI sekarang menampilkan `fault_reason`, dan khusus right_tracking
menyebut feedback roda kanan; pengguna dapat membedakan latch pengaman
dari koneksi putus. Reset E-stop tetap eksplisit dan tidak memulai gerakan.

Audit jalur terkait: firmware main/wheel_control/stepper_driver/as5600_encoder,
serial_output, app_context, core wheel_velocity_controller/navigation_fsm,
dashboard app.js dan serial bridge, konfigurasi dan log hardware. Batas
kontrol serta latch keselamatan dipertahankan.

## Validasi

Harness host manual lulus (reversal, paket cepat, stall, latch, reset,
encoder recovery, calibration); 12 tes JavaScript kontrol/route/websocket
lulus. Pengujian ini tidak membuktikan bahwa motor kanan mengikuti STEP
secara mekanis. Hasil upload dan regresi perangkat dicatat setelah selesai.

Upload pertama pada 921600 baud berhenti di tengah transfer. Upload berikut
bertabrakan dengan dashboard yang kembali membuka COM9 (akses port ditolak).
Kecepatan upload diturunkan ke 115200; dashboard dihentikan sementara agar
port eksklusif bagi uploader. Ini insiden deployment terpisah dari fault
right_tracking yang sudah direkam sebelum upload.

Regresi perangkat pertama pada firmware tanpa spam heartbeat:
`hardware_logs/manual_recovery_20261209_132544/trace.jsonl`. Tiga siklus
maju-stop-mundur-stop berhasil, latch menolak command, reset saja tidak
menggerakkan roda, command baru mengeluarkan pulsa kembali; boot ID tetap
4208870410 sepanjang uji. Fault yang sengaja digunakan untuk pemulihan
adalah **external_estop**, bukan right_tracking. Jadi hasil ini tidak
membuktikan feedback kanan sembuh atau semua fault tracking terpulihkan
di hardware. Masih tercatat enam event loop overrun dan empat heartbeat
timeout pada seluruh urutan termasuk sela berhenti; tidak ada dasar
menyatakan seluruh masalah timing sudah hilang. Perbaikan pending manual
STOP/CANCEL ditambahkan sesudah sesi pertama tersebut dan diuji ulang.

Firmware akhir berhasil di-upload dan diverifikasi hash oleh esptool pada
115200 baud. Sesi ulang `hardware_logs/manual_recovery_20261209_132757/`
lulus tiga siklus maju-stop-mundur-stop, penolakan command saat latch,
reset-tetap-diam, serta gerak dengan command baru, dengan boot ID tetap
3050192604. Ringkasan dan hash binary disimpan di `summary.json`.
Pada urutan ini ada **0 heartbeat timeout**, lima event loop overrun,
dan 14 pesan stop (termasuk stop eksplisit untuk tiap fase). Ini membuktikan
regresi singkat dan pemulihan external_estop; bukan operasi panjang,
pemulihan right_tracking aktual, atau pembuktian akurasi roda kanan.
Kondisi akhir E-stop perintah, kedua target/output nol, dashboard tersambung.

Diagnosis fisik belum selesai. Uji pembeda yang diminta kepada operator:
putaran poros/roda kanan terukur secara manual saat output dihentikan,
untuk membandingkan monotonisitas raw angle tanpa dorongan STEP. Jawaban
dan pengukuran ini masih ditunggu; belum ada alasan menyatakan sensor
rusak atau mengubah kalibrasi/direction berdasarkan dugaan.

## Pemeriksaan lanjutan tanpa menggerakkan motor

`hardware_logs/manual_lock_audit_20261209/stationary_encoder_samples.json`
menyimpan 11 snapshot selama sekitar 5.5 detik dalam E-stop: STEP kedua
kanal tidak bertambah, kiri raw 3518 tetap, kanan raw 490–491, count bersih
kedua kanal tidak berubah, akuisisi tetap healthy. Jadi pada kondisi diam
ini tidak terlihat drift besar atau putusnya sampling.

Periksa juga trace manual konstan tiga detik
`hardware_logs/web_manual_observation_20261209_131446/snapshots.jsonl`:
target kanan tetap +6.015 RPM sedangkan kecepatan encoder berubah tanda.
Perubahan arah sudah terlihat pada **raw_angle** tanpa melintasi rollover
0/4095. Dengan demikian, mengganti gain, tanda global, atau algoritma
unwrap tidak menghilangkan pembalikan lokal raw angle tersebut. Ini
mempersempit diagnosis ke jalur sensor/medan/kopling atau gerakan fisik
poros, bukan menetapkan komponen mana yang rusak.

## Pemeriksaan lanjutan waktu validasi navigasi

Reproduksi tanpa gerak pada firmware sebelum perbaikan waktu:
`hardware_logs/manual_lock_audit_20261209/timing_before.json`. Dengan E-stop
tetap aktif dan posisi encoder dipilih, delapan STOP menghasilkan kenaikan
invalid_sample_count dari 0 menjadi 2. Loop mengambil `now_ms` sebelum
memproses command/log UART yang dapat memblokir; posisi yang lebih baru
kemudian dibandingkan dengan waktu awal itu dan terlihat dari masa depan.
ARM juga dapat memeriksa feedback baru terhadap waktu siklus yang lama,
atau memeriksa deadline command terhadap waktu yang sudah kedaluwarsa.

Perbaikan di taskNavigation: ambil waktu pemeriksaan execution setelah
snapshot feedback disalin, ambil waktu validasi posisi setelah posisi
dibaca, dan gunakan waktu aktual saat update FSM. Tidak mengubah aturan
timestamp di shared core atau mengganti timestamp milik sensor.

Build/upload berhasil. Uji sesudah perbaikan:
`hardware_logs/manual_lock_audit_20261209/timing_after.json`, 24 STOP,
invalid_sample_count **0→0**, STEP tidak bertambah, encoder tetap healthy,
E-stop tetap aktif. Tujuh tes native input_safety lulus, termasuk timestamp
masa depan, duplikat, sampling gap encoder, dan latch ramp. Harness AS5600
juga lulus. Ini memperbaiki race waktu yang direproduksi, bukan membuktikan
semua kemungkinan race antar-task atau timing log sudah terselesaikan.

Regresi gerak setelah perbaikan waktu juga lulus dalam mode posisi encoder:
`hardware_logs/manual_recovery_20261209_133642/`. Tiga siklus maju-stop-
mundur-stop dan recovery external_estop berhasil tanpa reboot, boot ID
4202941354 tetap. Pengujian ini tetap tidak menggantikan pemeriksaan
putaran poros kanan dengan acuan fisik yang diketahui.

## Regresi host dengan fault yang sama seperti kejadian pengguna

`scripts/test_manual_control.py` sekarang menguji implementasi firmware
WheelControlSystem dengan feedback kanan bergerak berlawanan STEP,
sementara kiri tetap mengikuti. Hasil tes aktual lulus:

- Fault `right_tracking` muncul walaupun akuisisi encoder healthy dan
  deadline_misses=0; driver berhenti dan command baru tidak menembus latch.
- Reset dengan feedback masih terbalik tetap diam sampai command baru;
  setelah command baru, fault `right_tracking` muncul lagi.
- Setelah feedback plant host dikembalikan benar, reset tetap tidak
  menggerakkan motor; command eksplisit berikutnya bergerak tanpa membuat
  ulang WheelControlSystem atau melakukan begin/reset ESP.

Ini menjelaskan secara teruji mengapa reset saja tidak menghilangkan
masalah bila feedback tetap salah. Plant di tes bersifat sintetis, GPIO dan
I2C stub; tes ini **tidak menetapkan penyebab fisik kanan** dan tidak
membuktikan kanal kanan perangkat sudah diperbaiki. Uji putaran manual
terukur masih menjadi pembeda yang diperlukan.

## Kejadian berikutnya dan reset fault aktual melalui serial

Pada pemeriksaan berikutnya dashboard port 8000 tidak berjalan
(ConnectionRefused); jadi tombol web saat itu tidak dapat mengirim reset.
Log terakhir kembali menunjukkan right_tracking setelah target kanan
36.562 RPM dan feedback 8.467 RPM, kemudian feedback -12.059 saat berhenti.

`hardware_logs/reset_incident_20261209_134746/` merekam pemeriksaan serial
pasif dengan DTR/RTS tidak diaktifkan. Sebelum reset: boot ID 2161180424,
fault **right_tracking**, encoder healthy, EMERGENCY_STOP. Perintah
`estop.reset` berhasil: IDLE, fault none, kedua output nol, boot ID masih
2161180424. Ini memverifikasi pemulihan latch right_tracking aktual tanpa
reboot pada kejadian ini; tidak membuktikan sebab feedback kanan hilang.

Dashboard kemudian dihidupkan sebagai proses latar Windows dan dihubungkan
kembali ke COM9. Setelah reconnect, telemetri mengonfirmasi IDLE, fault none,
dan output kedua roda nol. Reconnect terpisah dari bukti reset tanpa reboot
di atas; koneksi serial dashboard dapat me-reset ESP melalui DTR.
