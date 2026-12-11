# Audit kontrol manual dan kalibrasi — 11 Desember 2026

## ARM/START dashboard

Laporan START tetap disabled sesudah ARM ditemukan bersama mode mock UWB,
`pose_reset_count=0`, posisi tidak valid, dan tujuan perangkat `-1`.
PREPARE belum menghasilkan pose/tujuan aktif. Selain itu timestamp ARM
diambil mentah dari telemetry 2 Hz, sehingga dapat melampaui batas firmware
350 ms. Backend kini menambahkan umur lokal sejak paket navigation telemetry
diterima; paket wheel/verification tidak memperbarui umur anchor tersebut.
Batas firmware tetap 350 ms. UI menjelaskan mode mock, encoder tidak sehat,
pose belum disiapkan, posisi belum fresh, dan tujuan belum dikirim.
52 tes dashboard Python dan 12 tes kontrol JavaScript lulus. Dashboard
dijalankan ulang, sumber encoder dipilih, tanpa menginisialisasi pose fiktif
atau mengirim START. Penerimaan ARM fisik sesudah PREPARE masih perlu diuji.

## Koreksi arah fisik setelah umpan balik operator

**Pemetaan terbaru setelah laporan belok kanan menjadi kiri:** kedua pasangan
motor/encoder ditukar sisi logisnya. Motor kiri sekarang memakai kanal yang
sebelumnya kanan, beserta encoder dan polaritasnya; sebaliknya untuk kanan.
Nilai inversion terbaru kiri `true`, kanan `false`, untuk motor dan encoder.
Ini berbeda dari konfigurasi awal karena **pin motor dan encoder juga ditukar**.
W/S menghasilkan keluaran fisik yang sama seperti sebelum pertukaran sisi;
belokan kiri/kanan serta tanda heading odometri dibalik bersama. Wiring fisik
tidak diubah. Mapping ada di `pin_config.hpp`, tabel wiring/README diperbarui.
Read-back menambahkan `left_step_pin`, `right_step_pin`, `left_encoder_sda`,
`right_encoder_sda` agar pemetaan dapat diperiksa pada image aktif. Bukti ada
di `hardware_logs/turn_mapping_20261211/`. Regresi W/S dan A/D/Q/E lulus;
verifikasi fisik kedua belokan setelah upload masih diperlukan.

Operator kemudian memastikan **W mundur dan S maju**. Konsistensi tanda
encoder pada pengujian sebelumnya tidak membuktikan arah depan fisik.
Konfigurasi terbaru membalik kedua DIR motor sekaligus kedua tanda encoder:
motor kiri `false`, kanan `true`; encoder kiri `false`, kanan `true`.
Mapping W/S dan rumus differential drive tetap sama. Dengan demikian perintah
linear positif berbalik secara fisik, sedangkan PID dan odometri tetap memakai
tanda yang konsisten. Semua nilai diameter, track dan PID tetap.

31 tes native encoder/stepper, 10 tes kontrol JavaScript, validasi konfigurasi,
dan matriks simulator produk lulus. Bukti upload/read-back terbaru berada di
`hardware_logs/forward_polarity_20261211/`. Bukti dan skrip sesi sebelumnya
adalah riwayat konfigurasi lama; jangan menjalankan ulang skrip itu sebagai
preset konfigurasi terbaru. Arah depan fisik setelah koreksi dan skala jarak
masih perlu diverifikasi; hasil ARRIVED lama tetap gagal validasi fisik.

**Validasi fisik: GAGAL.** Operator melaporkan trolley maju lurus tetapi jarak
tidak sesuai dan belum mencapai tujuan fisik. Perangkat melaporkan rute
1 → 2 → 6 → 10 `ARRIVED` setelah 68,399 detik dan berhenti; error 0,027 m
hanya menurut odometri. Kalibrasi jarak menunggu pengukuran independen ruas
pertama (target 2,40 m). Ini bukan kalibrasi UWB atau bukti akurasi lantai.

## Temuan dan perubahan

1. **Arah motor kiri bertentangan dengan perintah maju.** Log
   `logs/hardware_20261211_152825.jsonl` memuat 59 sampel target kedua roda
   positif dan sama: seluruh feedback kiri negatif, kanan positif. Operator
   melaporkan W membuat trolley berputar. `stepper.left.invert_direction`
   di `config/navigation.json` diubah menjadi `true`. Tanda encoder tetap
   kiri `true`, kanan `false`; DIR kanan tetap `false`. GPIO tidak diubah.
2. **Putaran terbalik pada RPM rendah lolos ambang error absolut.** Shared
   `WheelVelocityController` kini memasukkan feedback berlawanan tanda di
   luar deadband sebagai tracking error, memakai timeout yang sama. Masa
   transisi pembalikan arah tetap tersedia. Regresi mencakup kedua arah,
   batas timeout, pulih sebelum timeout, dan noise sekitar nol.
3. **Timeout I2C bawaan melebihi periode kontrol.** Setelah uji manual,
   preflight rute merekam satu kegagalan komunikasi kiri, satu deadline miss,
   lalu kedua tracker menolak sampel karena gap. Pembacaan raw berikutnya
   tersedia tetapi tidak boleh dianggap perpindahan yang terukur selama gap.
   Driver firmware sebelumnya memakai timeout Wire 50 ms, sedangkan kontrol
   berjalan 100 Hz dan batas ambigu encoder 600 RPM adalah 50 ms.
   Kedua bus sekarang memakai timeout transaksi 5 ms. Ini membatasi tunggu
   transaksi; tidak membuktikan penyebab listrik maupun menjamin semua jitter
   scheduler hilang. Fault dan kebutuhan reset setelah gap tetap dipertahankan.
4. `config.get` sekarang mengembalikan empat boolean arah motor/encoder untuk
   memeriksa konfigurasi efektif, termasuk kemungkinan override NVS.
5. Harness JavaScript kini menguji `commandFromKeys()` sebenarnya, bukan
   pengganti yang selalu menghasilkan maju. W diperiksa menghasilkan kecepatan
   linear positif dengan kecepatan sudut nol.
6. **Serial memblokir task navigasi.** `serialLogSink()` serta
   `TelemetryPublisher::publishEvent()` sebelumnya menunggu mutex dan transmisi
   serial. Percobaan START gagal `not ready`, dengan overrun sampai 414291 us.
   Log dan event sekarang masuk antrean 16 pesan dengan timeout nol, lalu
   dikirim task telemetry di luar mutex status. Antrean penuh menjatuhkan
   diagnostik, bukan menunda motor. Host harness menguji enqueue tanpa sink I/O
   atau semaphore wait, antrean penuh, drain dan mirror. Sesudah perbaikan,
   START diterima dan perjalanan selesai. Satu overrun 153320 us saat planning
   masih tercatat; tidak ada wheel deadline miss atau kehilangan posisi.
7. **Reconnect dashboard mereset ESP32.** Pembukaan port langsung mengaktifkan
   DTR/RTS; boot ID berubah dan pose hilang saat dashboard dihubungkan setelah
   uji. `SerialBridge.connect()` kini mengatur kedua sinyal false sebelum
   membuka port. Tes baru memeriksa urutan dan nilai sinyal saat open.
   Uji reconnect pada perangkat mempertahankan boot ID `3157076294`, state
   EMERGENCY_STOP, dan output kedua motor nol (`dashboard_reconnect_check.json`).

## Lingkup yang diperiksa

README, architecture/data contract, map/graph/navigation config, C ABI dan FSM,
motion executor, differential drive, encoder tracker/driver, wheel PID,
STEP/DIR timer, firmware task/command path, config store, dashboard kontrol
keyboard/API dan pengujian serial/safety, serta simulator encoder bersama C++.
Perubahan lokal yang sudah ada dipertahankan.

## Bukti software

- 149/149 kasus native C++ lulus, termasuk regresi reverse-feedback baru.
- 51 tes Python dashboard final lulus; 14 tes JavaScript lulus. Setelah harness W
  memakai fungsi asli, 9/9 tes kontrol JavaScript kembali lulus.
- 8 tes simulator/metrics/journal lulus; matriks produk mencakup 18 perjalanan.
- Uji host driver AS5600 dan kontrol firmware lulus setelah timeout ditambahkan.
- Validasi konfigurasi dan route fixtures lulus.
- Dijkstra: 144 pasangan start/tujuan benar terhadap oracle; 14.400 query.
- Simulasi encoder menuju susu dari seluruh 12 node: ARRIVED, error maksimum
  0,02515 m. Ini simulasi, bukan pengukuran lantai.
- Skenario UWB: 14/14 memenuhi ekspektasi state. Penilaian kualitas scenario 08
  tetap FAIL akibat position jump; scenario 11 sengaja tidak mempunyai rute.
  Tes disturbed-clearance yang lama membuktikan protective stop, bukan arrival.
- Keempat profil firmware final berhasil dibangun. Profil normal diunggah
  ke COM9, hash flash diverifikasi. Ketiga profil alternatif hanya compile-tested.

## Bukti perangkat dan batas kalibrasi

Operator mengonfirmasi node 1 menghadap node 2, jalur kosong dan pendampingan.
COM9 menjalankan feedback encoder dan watchdog, dengan NVS dinonaktifkan oleh
profil lokal. UWB belum mengirim fix valid. Uji memakai encoder odometry,
bukan klaim kalibrasi UWB. Diameter/track belum diubah dari nilai konfigurasi;
kalibrasi metrik memerlukan jarak dan sudut yang diukur secara independen.

Upload pertama diverifikasi hash. Uji manual 0,02 m/s selama dua detik per arah:
maju kiri 0,039353 m, kanan 0,040327 m; mundur kiri -0,039353 m,
kanan -0,039840 m menurut encoder. Tidak ada feedback terbalik pada delapan
sampel bergerak, fault ataupun deadline miss selama uji ini. Pose akhir
estimasi (0,9002; 1,1999; 0,00116 rad). Preflight rute berikutnya gagal sebelum
START karena gap encoder yang dijelaskan di atas; gerak rute belum terjadi
pada percobaan tersebut. E-stop dikirim dan bukti kegagalan dipertahankan.

Trace TX/RX, konfigurasi, analisis sebelum perbaikan, ringkasan uji, dan log
upload berada di `hardware_logs/calibration_20261211/`. `verify_motion.py`
adalah skrip khusus sesi pendampingan ini, bukan startup otomatis atau bukti
pengukuran eksternal. Skrip menghentikan motor pada kegagalan pemeriksaan.

## Perjalanan final setelah kedua perbaikan timing

Uji manual ulang sukses: maju kiri 0,040522 m, kanan 0,041106 m; mundur
kiri -0,042568 m, kanan -0,042957 m. Pose dipertahankan dari pengukuran
sebelumnya setelah reboot, tidak diubah paksa menjadi titik start sempurna.

Firmware boot `1212314901` merencanakan 1 → 2 → 6 → 10 sepanjang 6 m,
melewati MOVING, ROTATING dan MOVING hingga ARRIVED. Durasi executor
68,399 detik; translasi menurut telemetry 5,981 m. Pose saat tiba
(3,300; 4,773; 1,565 rad), error odometri 0,027 m, error heading 0,006 rad.
Seluruh 147 sampel wheel telemetry sehat, nol fault, nol rejected sample,
nol komunikasi encoder gagal, nol wheel deadline miss, nol position loss,
dan nol invalid position. Target/output motor terakhir semuanya nol.
Noise RPM diam kecil masih terlihat; tidak dianggap putaran nyata.

SHA256 image yang diuji:
`e95ba667fbf7bead7f59961b1540d6d5683f9bbcfa4b4693e7d18b08cbf8c426`.
`final_evidence.json`, `route_summary.json`, dan `route_trace.jsonl`
mencatat bukti. Saat dashboard dihubungkan, bug DTR/RTS menyebabkan reboot
dan hilangnya pose; ini diperbaiki seperti butir 7. Sesudah reboot juga ada
gap encoder saat diam, sehingga timeout 5 ms belum membuktikan masalah gap
hilang seluruhnya. E-stop dilatch dan output kedua motor dikonfirmasi nol.
Tidak dilakukan gerak lanjutan setelah laporan kegagalan fisik.

Belum dapat dinyatakan semua sensor terkalibrasi: UWB tidak menyediakan fix,
diameter efektif/track belum dibandingkan meteran atau sudut eksternal,
NVS profil lokal nonaktif, pengujian muatan/kecepatan tinggi belum dilakukan,
dan satu peringatan durasi planning masih ada. Hasil satu perjalanan bukan
jaminan bebas error di seluruh kondisi.


## Reset recovery after rejected encoder samples

Live telemetry showed both AS5600 raw reads succeeding while both tracker timestamps remained frozen and samples were rejected. The reset button previously required healthy trackers before it could reset the pose, preventing recovery. It now requests encoder.zero once, only with fresh telemetry, zero motor targets, near-zero reported RPM, and both raw reads succeeding; waits for a new reset counter and healthy feedback; then sets the selected start pose and waits for device confirmation. No START or E-stop release is sent. Updated the app asset version.

Validation: 14 dashboard control tests passed. The exact JavaScript reset handler was executed against the connected COM9 device via the dashboard API: navigation.stop -> encoder.zero -> odometry.set_pose. Encoder health recovered, reset counter advanced 2 -> 4, pose (0.9, 1.2, 0) became valid, navigation remained IDLE and unarmed. Evidence: hardware_logs/reset_recovery_20261211/result.json. This verifies logical reset/recovery, not physical placement or milk-route accuracy. Browser access was unavailable; the existing tab needs Ctrl+F5. The underlying intermittent sampling gap is not resolved by this change.


## Firmware PREPARE recovery correction

ARM also failed independently of encoder health: auxiliary wheel/verification packets overwrote timestamp_ms while command stamping used the navigation packet receipt time. The mismatched pair could produce a future timestamp rejected by firmware. Auxiliary packets now preserve the navigation timestamp; wheel_timestamp_ms remains separate. The interleaved-packet regression and all 52 Python tests pass. Firmware upload succeeded and dashboard restarted. Three live ESP32 ARM attempts confirmed armed=true, healthy feedback, valid pose and zero wheel targets. navigation.stop was sent afterwards. No physical route was run. Evidence: hardware_logs/prepare_baseline_20261211/arm_fixed.json.

Repeated live failure: both raw AS5600 reads succeeded with status 103 while accepted timestamps stayed frozen; 190,667+ samples were rejected. This does not establish broken sensors or wiring. The explicit odometry.set_pose request previously reset odometry against those same invalid encoder baselines. WheelControlSystem::requestOdometryReset now also resets rejected trackers when accepting an explicit new pose. Healthy trackers keep their existing counts; automatic in-motion recovery remains disabled because lost movement cannot be reconstructed. E-stop and fault latches are preserved. Dashboard distinguishes valid raw sensor reads from lost position tracking instead of calling both unhealthy hardware.

Host firmware regression reproduces an idle 60 ms gap, verifies explicit set_pose restores healthy feedback and valid pose with no motor movement, and verifies a persistent bus read failure remains invalid after reset. Manual-control host harness, AS5600 harness and 14 dashboard control tests passed. Sampling-gap origin is still unproven; this fixes the permanent PREPARE lock after a gap.
