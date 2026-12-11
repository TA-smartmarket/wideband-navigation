# Analisis PID roda dari log manual — 8 Desember 2026

Tindak lanjut 9 Desember: gain awal sudah diterapkan dan diuji pada perangkat.
Uji satu roda membuktikan ketidaksesuaian kanal/tanda encoder; setelah koreksi,
pembacaan kanan masih tidak sesuai STEP. Lihat
[hasil bench fisik](HARDWARE_BENCH_2026-12-09.md). Pernyataan belum diterapkan
di bawah merekam keadaan saat analisis awal, sebelum pengujian ini.

## Keputusan

Log belum mendukung penentuan gain PID final. Ada ketidaksesuaian arah
feedback yang dominan dan respons kiri yang tidak konsisten dengan target.
Mengoptimalkan gain terhadap data tersebut berisiko menutupi kesalahan
polaritas, pemetaan kanal, kopling sensor, atau respons mekanis.

Setelah arah/pemetaan feedback dikonfirmasi benar, **Kp=.10, Ki=0, Kd=0**
untuk kedua roda adalah kandidat awal uji bertahap. Ini pilihan engineering
untuk membatasi koreksi, bukan gain optimal yang diidentifikasi dari log.
Tidak ada konfigurasi atau gain perangkat yang diubah oleh analisis ini.

## Data dan perhitungan

Sumber: `logs/hardware_20261208_094101.jsonl`. Ada 5.767 paket
`wheel_telemetry`, tersebar pada delapan segmen timestamp yang meningkat;
penurunan timestamp dapat menandakan reboot/pergantian sesi sehingga segmen
tidak digabung untuk perhitungan interval. Sebanyak 107 paket mempunyai
target aktif dan kalibrasi DISARMED; konteks navigasi IDLE menunjukkan
kontrol manual. Paket bukan rekaman setiap command yang dikirim operator.

| Ukuran pada sampel target aktif | Kiri | Kanan |
| --- | ---: | ---: |
| Sampel feedback berlawanan tanda dengan target | 44/107 | 104/107 |
| Median absolut error RPM | 9.565 | 19.001 |
| Rentang RPM terukur | -57.683 sampai 34.245 | -47.770 sampai 26.230 |
| Median P/error, untuk absolut error >1 RPM | .350 | .350 |

Pemeriksaan tambahan menggunakan selisih `encoder_counts`, bukan hanya
RPM yang sudah difilter. Dipilih 92 pasangan paket berturutan dengan interval
350–650 ms, target nonnol yang sama pada kedua ujung interval, dan sensor
sehat. Perubahan count berlawanan tanda dengan target pada 47/92 interval
kiri dan 91/92 interval kanan. Target di antara dua paket tidak direkam
sehingga tidak dapat dijamin benar-benar konstan sepanjang interval.

Contoh rangkaian teramati: baris 35366–35450, uptime 26.023–40.021 s,
seluruh snapshot target kedua roda +7.519 RPM. Integral kanan naik
dari .486 menjadi 26.162 RPM selama 13.998 s. Pada baris 35450:

```
target = 7.519 RPM
measurement = -17.763 RPM
error = 7.519 - (-17.763) = 25.282 RPM
P = .35 * 25.282 = 8.8487 RPM
I = 26.162 RPM
D = .234 RPM
output = target + P + I + D
       = 7.519 + 8.849 + 26.162 + .234
       = 42.764 RPM = 5.687 kali target
```

Firmware memakai feedforward RPM ditambah koreksi PID. Jadi gain nol tetap
menghasilkan perintah gerak sebesar target; gain nol bukan cara menghentikan
motor. Integral yang meningkat di sini adalah akumulasi error berkelanjutan;
field saturated=false, sehingga contoh ini tidak membuktikan kegagalan
anti-windup pada batas saturasi.

Dengan model ideal feedback yang tandanya terbalik, measurement=-g*output
untuk g>0. Maka error=target+g*output. Integral positif terus meningkat untuk
target/output positif. Menurunkan gain dapat memperlambat pertumbuhan ini,
tetapi tidak mengoreksi tanda feedback. Data aktual sangat konsisten dengan
ketidaksesuaian tanda kanan, tetapi tidak menetapkan penyebab fisiknya.

Pada window yang sama, perubahan count kiri -217 untuk 11.525 STEP,
sedangkan kanan -14.747 untuk 20.841 STEP. Angka ini tidak layak langsung
dianggap rasio transmisi atau digunakan untuk mengganti DIP/microsteps:
arah STEP tidak direkam pada counter, dan stall/slip/pemetaan sensor belum
diisolasi.

Kp .35 dapat dihitung langsung dari P/error. Konfigurasi sumber saat analisis
berisi Ki=.08 dan Kd=.01. Sebagai pemeriksaan kasar, integral trapezoid dari
error kanan pada window tersebut adalah 324.529 RPM.s; perubahan I=25.676
RPM memberi Ki tampak .0791/s, mendekati .08/s. Ini bukan identifikasi presisi
karena telemetry hanya sekitar 2 Hz, sementara PID berjalan 100 Hz. Kd tidak
dapat direkonstruksi sah dari turunan data 2 Hz karena firmware memakai
pengukuran dan filter pada 100 Hz.

## Alasan kandidat awal

- Kp .10 membatasi koreksi proporsional menjadi 10% dari error numerik RPM,
  turun sekitar 71% dari .35. Dengan contoh error 25.282 RPM, koreksi P
  menjadi 2.5282 RPM. Ini batas koreksi yang dipilih, bukan prediksi respons
  roda setelah gain diganti; trajectory pengukuran akan berubah.
- Ki=0 menghilangkan akumulasi koreksi integral selama verifikasi awal.
- Kd=0 menghilangkan kontribusi turunan selama noise/arah feedback belum
  terkarakterisasi.
- Nilai sama untuk kiri/kanan hanya titik awal. Data kiri/kanan tidak
  menunjukkan bahwa plant keduanya identik.

Kandidat ini tidak mengatasi feedback yang salah arah dan belum boleh
dipromosikan menjadi nilai final untuk operasi trolley di lantai.

## Data yang diperlukan untuk gain final

Verifikasi satu roda pada satu waktu: gerak roda dalam arah positif harus
menghasilkan kenaikan count/kecepatan positif pada kanal yang benar; lakukan
juga arah negatif. Periksa faktor sensor-to-wheel, microsteps dan kopling
secara terpisah. Jangan mengubah encoder inversion hanya berdasarkan satu
snapshot atau mengubah DIR motor untuk menyamarkan salah kanal.

Setelah itu, gunakan gerakan pendek berkecepatan rendah dan rekam target,
perintah RPM, laju STEP bertanda yang benar-benar diterapkan, RPM encoder,
P/I/D, dt dan fault setiap siklus kontrol. Gunakan buffer/log ringkas yang
tidak memblokir task; menaikkan seluruh paket telemetry menjadi 100 Hz pada
UART 115200 akan melampaui bandwidth. Data harus memuat perubahan target,
plateau, berhenti, dan kedua arah, dengan kondisi beban dicatat.

Delay, time constant, gain plant dan noise belum dapat diestimasi andal dari
log ini. Karena itu belum ada dasar numerik untuk memilih Ki/Kd final atau
menjamin settling time, overshoot dan margin stabilitas. Metode identifikasi
plant dari pasangan input/output dijelaskan di
[MathWorks: plant estimation from measured response](https://www.mathworks.com/help/control/getstart/interactively-estimate-plant-parameters-from-response-data.html).

Analisis ini menambah bukti pada audit manual sebelumnya: pola arah feedback
dan akumulasi integral merupakan kandidat masalah aktual yang lebih langsung
terlihat di log daripada reproduksi fault ramp host. Reproduksi host tetap
valid untuk kondisi ujinya, tetapi bukan penetapan pemicu tunggal pada ESP.
