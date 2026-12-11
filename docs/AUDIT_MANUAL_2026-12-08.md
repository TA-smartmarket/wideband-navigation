# Audit kontrol manual — 8 Desember 2026

Tindak lanjut: [analisis log PID manual](PID_ANALYSIS_2026-12-08.md) menemukan
file hardware yang sebelumnya terlewat karena diabaikan Git. Log tersebut
memuat pola feedback kanan berlawanan tanda dan integral yang meningkat;
bukti ini melengkapi batas pemeriksaan awal di bawah dan perlu diprioritaskan
sebelum tuning gain atau menyimpulkan pemicu macet pada perangkat.

Keluhan: beberapa paket maju/mundur diikuti kehilangan respons motor sampai
ESP direset. Audit ini menemukan dan memperbaiki kegagalan software yang dapat
menghasilkan gejala tersebut. Pemicu persis pada perangkat pengguna belum
terkonfirmasi karena tidak tersedia rekaman saat kejadian; dashboard lokal
port 8000 juga tidak sedang berjalan. Tidak ada upload atau perintah motor.

## Temuan berdasarkan dampak

1. **Tinggi, diperbaiki: referensi PID mendahului kemampuan aktuator.**
   `WheelControlSystem::update()` sebelumnya langsung meneruskan target paket
   ke PID/tracking monitor, sementara STEP output masih dibatasi ramp
   `max_step_accel_hz_per_s`. Target besar atau pembalikan arah dapat mempunyai
   error di atas 25 RPM selama 500 ms walaupun encoder mengikuti output motor
   dengan benar. Monitor kemudian mengunci E-stop. Harness host yang memakai
   implementasi firmware asli dan plant ideal mereproduksi latch pada siklus
   ke-50 bahkan pada akselerasi pertama. Ini bukti kegagalan software dalam
   kondisi uji, bukan bukti bahwa setiap kecepatan manual memicunya.

   Referensi roda kini memakai `nav::StepperAxis` yang sama untuk membatasi
   akselerasi dan berhenti sebelum berganti arah. Ramp STEP fisik tetap ada.
   Kalibrasi mempertahankan referensinya sendiri yang sudah diprofilkan.
   Referensi dibuang ketika fault, reset pose, perubahan geometri atau reset
   E-stop, sehingga reset tidak menjalankan sisa ramp lama.

2. **Tinggi, diperbaiki: pemulihan baseline encoder dapat ditolak permanen.**
   Pada konfigurasi 600 RPM, jeda >=50 ms ambigu untuk sensor satu putaran.
   Tracker sengaja mempertahankan baseline dan menolak sampel berikutnya;
   menghapus E-stop saja tidak memperbaikinya. `encoder.zero` sebelumnya dapat
   ditolak oleh kecepatan odometri terakhir yang sudah basi. Paket manual saat
   latch juga masih dapat mengisi target dan menghalangi zero.

   Target manual kini ditolak oleh lapisan roda selama latch. Zero encoder
   eksplisit di bawah E-stop boleh mereset baseline tanpa mempercayai kecepatan
   basi. Zero tidak membuka E-stop; reset E-stop tidak melanjutkan target lama.
   Batas gap tracker tetap dipertahankan. Pose global setelah kehilangan
   feedback tidak dapat dianggap terukur dan perlu diinisialisasi ulang untuk
   navigasi otomatis.

3. **Sedang, diperbaiki: penyebab latch tidak bertahan di telemetry.**
   Pesan lama menyatukan feedback, tracking dan deadline fault. Status PID
   juga dapat kembali nol ketika loop berikutnya menerima target nol.
   `wheel_telemetry.fault_reason` sekarang menyimpan `encoder_feedback`,
   `wheel_deadline`, `left_tracking`, `right_tracking`, `calibration_fault`
   atau `external_estop` sampai reset. Event WHEELS membawa alasan tersebut.
   Backend dashboard meneruskan field tambahan dan mencatat paket asli.

4. **Tinggi, masih perlu bukti perangkat: latensi dan arah feedback.**
   Pembacaan I2C belum menetapkan timeout transaksi khusus. Pembacaan yang lama
   atau gangguan penjadwalan dapat melampaui deadline kontrol (>40 ms), atau
   menciptakan gap encoder ambigu. Salah polaritas encoder, slip atau stall
   nyata juga tetap dapat memicu pengaman. Timeout, pin, DIP, gain dan flag
   lokal tidak diubah berdasarkan dugaan.

5. **Sedang, risiko terpisah: command mailbox antar-task.**
   Beberapa nilai/flag manual di `FirmwareContext` menggunakan `volatile`
   tanpa snapshot atomik bersama; ini bukan sinkronisasi antar-core. Mailbox
   MQTT non-E-stop juga hanya menyimpan command terbaru, sehingga burst dapat
   mengganti command sebelumnya. Tidak ada reproduksi bahwa kedua hal ini
   menyebabkan latch permanen pada keluhan ini. Perombakan protokol/concurrency
   tidak dicampurkan ke perbaikan kontrol roda ini.

## Ruang lingkup dan arsitektur

Diperiksa: AGENTS/README, architecture/data contract, map/graph/navigation
configuration, `platformio.ini`, flag lokal terpilih tanpa mengubah kredensial;
antarmuka C ABI/FSM, implementasi FSM, stepper, wheel encoder dan wheel PID;
firmware main, motor/stepper driver, wheel control, AS5600, serial protocol/output,
telemetry dan MQTT mailbox; dashboard main, serial/MQTT bridge dan handler
keyboard/heartbeat beserta tes terkait. Catatan audit encoder terdahulu dibaca
sebagai konteks, bukan sebagai bukti perangkat yang diukur ulang.

Alur tetap: paket serial/MQTT -> validasi -> task navigasi -> target roda ->
task roda 100 Hz -> PID -> profil STEP -> timer GPIO. Dijkstra/FSM/path follower
tetap berada di core C++ bersama; simulator tetap memakai C ABI. Tidak ada
perubahan schema konfigurasi, fixture rute, binding simulator atau pin.

Flag lokal saat dibaca: closed-loop=1, STEP timer=1, motor output=1,
task watchdog=0, persisted config=0, mock position=1, MQTT service/control=1.
Ini status sumber lokal, bukan pembuktian binary yang sedang terpasang di ESP.

## Bukti pengujian

- `python scripts/test_manual_control.py`: implementasi wheel/AS5600/stepper
  firmware asli dikompilasi dengan stub GPIO/timer/I2C. Dua belas pembalikan
  arah, 40 paket cepat berlawanan arah antarroda, stop/restart, stall nyata,
  encoder gagal, latch, reset tanpa resume, gap ambigu, zero eksplisit dan
  penyelesaian kalibrasi lulus. Radius roda harness .0635 m, ramp 5000 Hz/s,
  target manual .85 dari batas kecepatan roda .7 m/s. Plant mengikuti rate aktuator ideal;
  harness tidak memodelkan interrupt, Wi-Fi, latensi I2C atau mekanika.
- `pio test -e native`: 146/146 lulus.
- `python -m unittest discover -s dashboard -p 'test_*.py'`: 49/49 lulus.
- Tes Node controls, WebSocket dan route preview: 10/10 lulus.
- Validasi konfigurasi dan harness AS5600 lulus.
- Build ESP32 utama, mock dan closed-loop-check berhasil. Profil utama
  menggunakan flag lokal di atas; closed-loop-check mengabaikan local secrets
  dan mengompilasi jalur watchdog/positioning MQTT. Tidak dilakukan upload.
- Simulator headless: 14/14 memenuhi ekspektasi. Skenario destination
  unreachable memang berakhir ERROR; label kualitas metrik beberapa skenario
  fault tetap WARNING/FAIL. Ini tidak membuktikan loop roda firmware fisik.

## Pemulihan setelah firmware baru dipasang

Hentikan input manual dan pastikan roda benar-benar diam. Bila telemetry
menunjukkan baseline encoder hilang, lakukan zero encoder secara eksplisit
dengan E-stop masih terkunci, tunggu telemetry kedua encoder kembali sehat,
lalu reset E-stop dan kirim perintah manual baru. Menghapus E-stop berulang
ketika sensor masih gagal akan mengunci kembali begitu gerak diminta.
Inisialisasi ulang pose sebelum menjalankan navigasi otomatis.

Perubahan referensi mempengaruhi transien akselerasi/pengereman roda dan
memerlukan bench test, termasuk polaritas feedback dan jarak berhenti.
Kalibrasi fisik, kestabilan bus saat motor bergerak, dan kejadian macet pengguna
belum diverifikasi pada hardware selama audit ini.
