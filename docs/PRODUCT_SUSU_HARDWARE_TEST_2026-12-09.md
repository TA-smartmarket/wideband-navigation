# Pengujian start ke produk susu — 9 Desember 2026

Target: perjalanan fisik node 1→2→6→10 (produk susu), 6 m, berjalan mulus
dengan PID yang sesuai. **Belum tercapai.** Konfirmasi posisi awal operator:
node 1, menghadap node 2, jalur kosong; NEMA terhubung ke roda yang menapak.

## Percobaan rute pertama

`hardware_logs/milk_route_20261209_141318/` berisi trace TX/snapshot, result
JSON dan `wheel_evidence.csv`. PID roda awal .10/0/0; heading 1.6/0/.05;
commissioning 0.1 m/s. Sumber posisi encoder odometry, bukan mock atau UWB
global. Pose diinisialisasi (0.9,1.2,0) sesuai deklarasi fisik operator.

ESP menerima ARM/START; executor masuk ROTATING lalu MOVING. Sekitar 3.6 s
kemudian berhenti dengan FAULT_STOP `navigation_error`, detail executor
`moving heading exceeded`. Odometri mengklaim progress .095 m, heading
-0.368 rad (~-21°). **Operator melaporkan trolley tidak terlihat bergerak**;
progress/pose tersebut tidak membuktikan perjalanan fisik. E-stop tidak
diaktifkan otomatis. Output dihentikan dengan STOP.

## Pembanding manual

`hardware_logs/physical_motion_check_20261209_141553/` merekam command kedua
roda +0.04 m/s selama delapan detik, heartbeat sekitar 100 ms, lalu STOP.
Operator mengonfirmasi trolley benar-benar maju. Count kiri bertambah 3290
untuk 2566 pulsa GPIO; kanan 594 untuk 2775 pulsa. Perkiraan konfigurasi
4096 count dan 3200 microstep/putaran memberikan kiri ~3284 dan kanan ~3552
count. STEP bukan bukti independen putaran roda; selisih kanan belum boleh
dianggap faktor kalibrasi tetap. RPM kanan pada target +6.015 berubah dari
negatif ke positif lalu negatif, sementara kiri mengikuti target.

Ini mengonfirmasi keluaran manual dapat menggerakkan trolley, tetapi belum
menetapkan sebab ketidaksesuaian feedback kanan. Mengubah PID untuk
memaksa ARRIVED dari odometri ini bukan pembuktian keberhasilan rute.

## Pemeriksaan pembeda berikutnya

Baseline `hardware_logs/measured_wheel_turn_20261209_141713/before.json`:
boot 3208317125, count kiri 8622, kanan 687, output motor nol. Operator
diminta mengaktifkan E-stop sendiri, lalu membuat satu putaran roda kanan
yang diketahui secara fisik tanpa dorongan motor. Hasil masih ditunggu.
Sesudah pengujian/gerak manual, posisi awal fisik harus dipastikan lagi
sebelum pose misi berikutnya diinisialisasi.

Operator kemudian melaporkan satu putaran kanan, magnet langsung pada
poros roda. `after.json` dan `window_analysis.json` pada sesi pengukuran
mencatat boot yang sama dan tidak ada STEP tambahan. Sepanjang 140 sampel
selama sekitar 69.5 s, raw kanan tetap 1194 dan count tetap 687. Kiri hanya
berfluktuasi beberapa count. State software masih IDLE, bukan E-stop.
Laporan putaran fisik belum sesuai dengan data yang terekam; ini belum
menetapkan kerusakan sensor. Pemeriksaan diulang bertahap: operator menekan
E-stop web terlebih dahulu, baru baseline dicatat dan putaran diminta,
agar urutan tindakan serta waktu rekaman dapat dicocokkan.
