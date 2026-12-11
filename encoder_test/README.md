# Tes encoder saja — ESP32-S3 + dua AS5600

Firmware terpisah dari navigasi. Tidak menghasilkan pulsa STEP atau menjalankan
kontrol motor. STEP ditahan LOW dan ENABLE dibuat tidak aktif sesuai polaritas
di `../firmware/include/pin_config.hpp`. **Matikan daya driver motor untuk tes
putar tangan dan pembenahan hardware.** USB ESP32 tetap menyala.

Pin menggunakan sumber yang sama dengan proyek: kiri SDA8/SCL9, kanan
SDA17/SCL18, dua controller I2C terpisah, alamat 0x36, 100 kHz. Tidak perlu
menyalin atau mengganti sketch navigasi. Firmware ini menggantikan image di
ESP32 hanya jika perintah upload dijalankan.

## Cara pakai

1. Disconnect COM9 di dashboard dan tutup Arduino Serial Monitor/Plotter.
2. Dari terminal di akar repository, build lalu upload:

   ```powershell
   pio run -d encoder_test -e encoder-test
   pio run -d encoder_test -e encoder-test --target upload --upload-port COM9
   ```

3. Klik dua kali **buka_monitor.bat** di folder ini. Browser lokal menampilkan kartu
   **KIRI** dan **KANAN**, berwarna hijau saat OK dan merah saat ada gangguan.
   Atau jalankan `python encoder_test/monitor.py --port COM9` dari akar repo.
   Alamat monitor: `http://127.0.0.1:8766/`. Monitor membutuhkan Python dan pyserial; environment
   PlatformIO yang dipakai proyek sudah menyediakan pyserial. Jika Python lain
   belum memilikinya: `python -m pip install pyserial`.
4. Biarkan diam 10 detik. Tekan tombol nolkan, lalu putar **kiri saja** perlahan
   satu putaran penuh. Hitungan kiri berubah; kanan seharusnya hanya mengalami
   sedikit noise. Setelah itu ulangi untuk kanan. Arah tanda masih arah mentah
   sensor, bukan definisi maju trolley; jangan ubah wiring berdasarkan tanda.
5. Saat memeriksa dudukan/airgap, amati sudut, AGC, magnitude, serta penghitung
   sampel lemah/kuat/hilang sepanjang satu putaran, bukan hanya saat diam.
6. Klik **Hentikan monitor & rekaman** atau tekan **Ctrl+C di terminal monitor** untuk mengakhiri rekaman. Menutup tab
   browser saja tidak menghentikan rekaman atau membebaskan COM9. File otomatis ada di
   `encoder_test/captures/<waktu>/encoder.csv` dan `raw_serial.log`.
   Beri tahu nama folder rekaman; saya bisa membacanya langsung dari workspace.
   Bila memakai komputer lain, kirim kedua file tersebut beserta keterangan
   roda mana yang diputar dan apakah daya driver hidup atau mati.

## Arti data

| Tampilan | Arti / pemeriksaan |
|---|---|
| OK | MD=1, ML=0, MH=0, seluruh pembacaan berhasil. |
| MAGNET LEMAH | ML=1: sensor melaporkan medan lemah; periksa centering, dudukan, airgap. |
| MAGNET KUAT | MH=1: sensor melaporkan medan kuat; periksa dudukan/airgap. |
| MAGNET TIDAK TERDETEKSI | MD=0; periksa posisi dan jenis magnet. |
| I2C ERROR | Transaksi gagal: cek suplai, GND, SDA/SCL, koneksi, pull-up. Nilai sudut/status yang ditampilkan adalah nilai lama. |
| AGC / magnitude | Penguatan otomatis / besar sinyal internal. Bandingkan sepanjang putaran; bukan pengukuran jarak magnet dalam mm. |
| Sampel lemah/kuat/hilang | Jumlah sampel bermasalah sejak boot/tombol nolkan, termasuk gangguan singkat di antara pembaruan tampilan. |
| Counts / putaran | Akumulasi hanya selama medan dinyatakan baik. Satu putaran poros sensor = 4096 counts; rasio mekanik ke roda belum dikalibrasi. |

Sampel sensor setiap 20 ms; keluaran CSV tiap 100 ms untuk kedua sisi. RPM
adalah kecepatan per sampel, tanpa filter: noise kecil saat diam bisa muncul.
RAW_ANGLE tetap ditampilkan ketika ada peringatan magnet, agar hardware bisa
diperiksa; RPM ditandai INVALID dan gerak saat peringatan tidak diintegrasikan.
Setelah gangguan, hitungan dilanjutkan dari baseline baru: **counts/putaran bisa
kehilangan sebagian gerak**. Jeda lebih dari 100 ms juga memutus integrasi.
Putar perlahan (kurang dari setengah putaran antar sampel). Tidak ada klaim
akurasi jarak roda dari alat ini dan tidak ada koefisien diameter rekaan.

Register STATUS: MD bit5, ML bit4, MH bit3; RAW_ANGLE 0x0C/0x0D;
AGC 0x1A, MAGNITUDE 0x1B/0x1C. Referensi:
[datasheet AS5600](https://www.mouser.com/pdfdocs/AMS_AS5600_Datasheet_EN.PDF).
Tidak menulis konfigurasi sensor atau OTP.

Jika memakai Serial Monitor biasa: 115200 baud. Keluaran berupa CSV, `z` untuk
reset hitungan/penghitung gangguan, `h` untuk mengulang header. Jangan buka
Serial Monitor bersamaan dengan monitor Python atau dashboard.

Untuk kembali ke firmware navigasi, tutup monitor lalu upload profil proyek:
`pio run -e esp32-s3-devkitc-1 --target upload --upload-port COM9` dari akar repo.

Pemeriksaan lokal tanpa hardware:
`python encoder_test/monitor.py --self-test` dan build PlatformIO di atas.

## Hasil pemeriksaan pembuatan

- Build `encoder-test`: lulus, RAM 19.220 byte, flash 288.597 byte.
- Self-test parser: lulus, termasuk penolakan NaN, angka salah, dan baris boot.
- Monitor HTTP/browser: dua kartu tampil, port tidak tersedia ditangani, tombol
  reset nonaktif ketika serial terputus. Tampilan warning, RPM INVALID, normal,
  dan data kedaluwarsa diperiksa memakai data sintetis di browser, bukan sensor.
- Update sesi upload: firmware tes berhasil di-upload ke COM9 dan hash flash
  terverifikasi. Monitor menerima data kedua sensor termasuk AGC/magnitude dan
  menyimpan CSV/raw log. Snapshot awal: kiri MAGNET_LEMAH, AGC128; kanan OK,
  AGC10; kegagalan I2C kedua sisi nol. Ini belum membuktikan pembacaan satu
  putaran penuh setelah hardware diperbaiki. Bukti deployment:
  `captures/upload_20261209_182942/`.
