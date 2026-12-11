# Uji fisik PID, NEMA, dan encoder — 9 Desember 2026

Koreksi bukti fisik: pada tindak lanjut, operator melaporkan roda tidak
terlihat berjalan. State NAVIGATING/MOVING, counter GPIO, dan perubahan
encoder membuktikan aktivitas command/akuisisi, **bukan verifikasi independen
bahwa roda atau trolley berpindah**. Pernyataan rute dimulai di laporan ini
mengacu pada state executor dan output, bukan keberhasilan gerak di lantai.

Pembaruan lanjutan: setelah operator meminta percobaan melalui web, rute
1→2 benar-benar dimulai dan dihentikan setelah sekitar satu detik karena
feedback kanan berlawanan target. Lihat bagian pengujian web di bawah;
keputusan tidak menjalankan rute pada bagian awal adalah hasil sesi bench
sebelum permintaan lanjutan tersebut.

## Hasil

Gain kedua roda **Kp=0.10, Ki=0, Kd=0** sudah diterapkan pada JSON,
default C++, dan firmware ESP32-S3 di COM9. Read-back `config.get`
mengonfirmasi gain tersebut, encoder feedback aktif, dan watchdog aktif.
Ini gain commissioning awal, bukan hasil tuning optimal.

Kedua kanal motor menerima gerakan maju/mundur pendek. Operator menyatakan
kedua NEMA berputar lancar dan encoder langsung di poros. Pembacaan kanan
belum sesuai dengan STEP, sehingga perjalanan node ke node di lantai
**tidak dijalankan**. Kondisi akhir: `EMERGENCY_STOP`, target/output kedua
roda nol, fault `external_estop` dari perintah penghentian pengujian.

## Temuan dan koreksi

Pada sesi awal `hardware_logs/pid_bench_20261209_125344/`, gerak kanal motor
kiri mengubah encoder kanan (-232/+293 count), sedangkan gerak motor kanan
mengubah encoder kiri (+22/-24 count). Encoder yang mengikuti kanal motor
kiri mempunyai tanda terbalik. Perintah satu roda dihitung dari kinematika
diferensial: v=±0.01 m/s dan omega=±0.02/0.42 rad/s, sehingga hanya satu
roda ditargetkan ±0.02 m/s; heartbeat setiap 100 ms, durasi sekitar 1.1 s.

Koreksi dilakukan di sumber konfigurasi yang sudah ada:

- `firmware/include/pin_config.hpp`: encoder kiri memakai pasangan 8/9,
  kanan 17/18, sesuai respons kanal motor yang diisolasi.
- `config/navigation.json`: encoder kiri `invert_direction=true`.
- `firmware/include/local_secrets.hpp`: watchdog diaktifkan agar prasyarat
  keselamatan navigasi terpenuhi. NVS tetap nonaktif; gain tersimpan dalam
  firmware hasil build, bukan melalui `config.save`.
- Default gain C++ dan JSON sama; heading PID tidak diubah.

Firmware dikompilasi dan diunggah ulang, lalu empat gerakan pendek diulang.

## Pengukuran setelah koreksi

Sesi: `hardware_logs/pid_bench_20261209_125609/`. `packets.jsonl` menyimpan
TX/RX bertimestamp PC dengan fase uji; paket berada di properti `data`.
`summary.json` menyimpan perubahan count/STEP. `manifest.json` mencatat
hash konfigurasi, pin, dan binary firmware yang terakhir diunggah.

| Gerakan | STEP kanal aktif | Count terukur kanal aktif | Perkiraan count dari STEP |
| --- | ---: | ---: | ---: |
| Kiri maju | 185 | +234 | +236.80 |
| Kiri mundur | 201 | -252 | -257.28 |
| Kanan maju | 173 | +32 | +221.44 |
| Kanan mundur | 226 | -64 | -289.28 |

Perkiraan memakai 200 full-step × 16 microstep per putaran dan encoder
4096 count/putaran, rasio sensor 1:1: `count = STEP × 4096/3200`.
Counter STEP tidak bertanda; tanda tabel mengikuti perintah uji satu arah.
Ini perbandingan terhadap konfigurasi, bukan bukti bahwa semua STEP
menjadi perpindahan mekanis. DIP driver dan gerak poros belum diukur
independen dengan alat ukur.

Kiri mencapai sekitar 98–99% perkiraan. Kanan hanya sekitar 14–22%, dan
respons sudutnya tidak cukup konsisten untuk menetapkan rasio koreksi.
Tidak ada dasar untuk mengganti sensor-to-wheel ratio atau microstep
secara otomatis. Status sensor sehat berarti transaksi/sampling/magnet
lolos validasi; status tersebut tidak membuktikan akurasi gerak poros.
Tidak ada deadline miss atau tracking fault pada empat gerakan pendek ini;
itu tidak membuktikan stabilitas dalam operasi panjang atau berbeban.

Uji tambahan kanan setelah operator memastikan magnet ikut berputar dan
terpusat: sesi `hardware_logs/pid_bench_20261209_125853/`, target roda
±0.03 m/s selama sekitar dua detik per arah. Maju menghasilkan 561 STEP
dan **-239 count**, mundur 545 STEP dan **+216 count**. Saat perintah maju
tetap positif, sudut mentah turun 1348→1081 lalu naik lagi ke 1109;
saat mundur sudut turun 1109→1070 lalu naik ke 1325. Jadi masalah kanan
bukan hanya faktor skala: sudut tidak monoton mengikuti perintah satu arah.
Menetapkan inversion/rasio baru dari jumlah akhir saja tidak menyelesaikan
perilaku tersebut. Uji diakhiri E-stop; tidak ada perintah rute dikirim.

AS5600 memerlukan magnet dengan magnetisasi diametral pada sumbu rotasi,
sesuai [datasheet pabrikan](https://look.ams-osram.com/m/3ac60b27c91075b5/original/AS5600-FS000133-2-00.pdf).
Magnet terpusat dan terdeteksi belum memverifikasi jenis magnet atau akurasi
sudutnya. Jenis magnet, pengaruh medan motor, sensor, dan perpindahan poros
aktual belum diisolasi; belum ada bukti untuk menyatakan salah satunya rusak.

## Validasi dan batas

- Validasi konfigurasi lulus; native C++ 146/146 lulus.
- Harness kontrol manual lulus: pembalikan, paket cepat, latch, reset,
  pemulihan encoder, dan kalibrasi. Ini tes host dengan plant ideal.
- Harness AS5600 lulus; tes dashboard distance navigation 7/7 lulus,
  termasuk perjalanan dengan plant simulasi, bukan perjalanan fisik.
- Build/upload firmware akhir berhasil; read-back gain/watchdog diverifikasi.
- E-stop dan berhentinya target/output diverifikasi dari telemetri akhir.
- Preview melalui core bersama: node 1→2 sepanjang 2.4 m; node 1→11
  memilih 1→2→6→10→11 sepanjang 8.4 m. Ini hasil perencanaan pada host,
  bukan pelaksanaan rute di perangkat.

Sebelum melanjutkan node fisik: periksa apakah magnet encoder kanan benar
berputar bersama poros, posisi/pemusatan/jenis magnet dan koplingnya, serta
kesesuaian DIP microstep dengan konfigurasi. Ukur sudut poros dan sudut
encoder secara independen; penyebab pasti selisih belum ditetapkan.
Uji pembeda berikutnya memerlukan pemeriksaan fisik: dengan penggerak
dinonaktifkan, putar poros/magnet kanan satu putaran terukur dan bandingkan
sudut mentah/count dengan encoder kiri yang berfungsi. Ini belum dilakukan.
Setelah pengukuran benar, ulangi uji satu roda dan inisialisasi pose aktual
di node awal sebelum ARM/START. Operator sebelumnya menyatakan trolley
berada di node 1 menghadap +X; gerakan bench dapat mengubah pose tersebut.

## Percobaan rute melalui dashboard

Dashboard dijalankan di `http://localhost:8000`, mode hardware, serial COM9,
sumber encoder odometry. Operator mengonfirmasi ruangan kosong dan memberi
izin percobaan. Node 1→2 dipilih, pose diinisialisasi (0.9,1.2,0), destination
diterima. Pengawas host memakai API dashboard yang sama dengan UI, merekam
snapshot, dan membatasi gerak maksimal dua detik; ia juga menghentikan bila
feedback berlawanan target, heading menyimpang >0.12 rad, atau data basi.

Percobaan pertama tidak menggerakkan motor. Ditemukan bug pada
`firmware/src/main.cpp`: dispatch `queueExecutionCommand()` melakukan
`continue` sebelum `length=0`, sehingga baris ARM berikutnya dan bahkan
E-stop tergabung dengan baris lama. JSON reader dapat kembali memproses
perintah pertama dan mengabaikan command baru. Perbaikan minimal: kosongkan
length sebelum keluar dari dispatch tersebut. Jalur MQTT tidak memakai
buffer baris serial ini. Firmware diperbaiki, build/upload berhasil, lalu
urutan command diuji ulang pada perangkat.

Sesi ulang `hardware_logs/web_node_trial_20261209_130936/` mencatat urutan
`IDLE → NAVIGATING/ROTATING → NAVIGATING/MOVING → EMERGENCY_STOP`.
Rute fisik **dimulai, tidak diselesaikan**. Saat target roda positif:

| Roda | Target RPM | Feedback RPM | Output RPM |
| --- | ---: | ---: | ---: |
| Kiri | 9.088 | 8.430 | 9.154 |
| Kanan | 20.989 | -1.969 | 23.284 |

Pengawas mengirim E-stop karena feedback berlawanan target. Firmware menerima
E-stop setelah ARM/START, state berubah menjadi EMERGENCY_STOP, target dan
output kedua motor nol. Elapsed executor sekitar 1000 ms. Count akhir kiri
+377 dan kanan sekitar -199; odometri melaporkan x≈0.9084,y≈1.1988,
heading≈-0.134 rad. Ini **estimasi dari encoder bermasalah**, bukan pengukuran
perjalanan lantai. UI menampilkan route 2.4 m, progress sekitar 0.2%; tidak
boleh dianggap trolley sudah mencapai node berikutnya.

Perubahan `motion.configure` ke commissioning 0.03 m/s masih ditolak oleh
perangkat dengan error kosong. Parser host menerima payload yang sama;
penyebab perbedaan runtime belum terisolasi. Percobaan memakai commissioning
aktif 0.1 m/s yang dibaca dari perangkat, dengan batas waktu pengawas di
atas. Kecepatan roda individual dapat berbeda karena koreksi heading.
Tidak ada perubahan permanen limit kecepatan atau bypass prasyarat ARM.

Dashboard dibiarkan tersambung untuk melihat hasil. E-stop tetap latched;
perjalanan penuh dan akurasi lintasan fisik belum terverifikasi.

## Penjelasan START dan uji pengamatan berikutnya

Operator mencoba PREPARE dan ARM ketika E-stop masih aktif; log mencatat
`destination ignored: emergency stop is active` dan EXECUTION rejected.
START dinonaktifkan karena `navigation.armed=false`. UI sebelumnya tetap
mengizinkan ARM/PREPARE pada kondisi tersebut tanpa menjelaskan penyebab
di dekat tombol. Sekarang UI menampilkan alasan, menonaktifkan PREPARE,
ARM/RESUME selama latch aktif, dan tetap mensyaratkan ARM dari perangkat
sebelum START. Reset E-stop tidak memulai gerak. Sebelas tes JavaScript
lulus, termasuk latch, koneksi basi, ARM belum diterima, dan ARM diterima.

Sesi `hardware_logs/web_manual_observation_20261209_131446/` mengirim
manual +0.04 m/s pada kedua roda, heartbeat sekitar 100 ms, selama tiga
detik. Setelah nol dan navigation.stop, target/output kedua roda terverifikasi
nol dan state IDLE tanpa fault. Counter ISR GPIO bertambah kiri 995,
kanan 1143; count encoder berubah kiri +1272, kanan -631. Perkiraan pose
akhir (0.9316,1.1999,-0.44158) berasal dari feedback tersebut, sehingga
tidak menetapkan posisi fisik. Pengamatan langsung operator terhadap
putaran motor versus roda masih diperlukan. Firmware tidak diubah pada
uji ini; dashboard tetap terhubung. Kondisi IDLE ini menggantikan kondisi
akhir E-stop pada sesi rute sebelumnya.

Operator kemudian mengonfirmasi **kedua roda terlihat berputar** pada uji
manual tiga detik tersebut. Gerak kedua roda pada uji ini dengan demikian
terkonfirmasi secara fisik. Konfirmasi itu tidak memverifikasi akurasi
encoder kanan atau keberhasilan perjalanan node ke node.
