# Data eksperimen untuk artikel jurnal

Template mengikuti jurnal tujuan. Untuk IEEE Access pilih Journals → IEEE
Access → Research Article (jika pilihan tersebut tersedia) → LaTeX atau Word.
Gunakan template khusus Access, bukan template conference. Pastikan scope,
kontribusi baru, dan biaya publikasi cocok sebelum menetapkan jurnal.
Panduan resmi: https://ieeeaccess.ieee.org/authors/submission-guidelines/

Format berikut adalah kontrak data proyek untuk reproduksibilitas, bukan
klaim bahwa IEEE menetapkan satu standar CSV. Tidak ada data hardware buatan.
Logging tidak menaikkan akurasi; ia membantu mengukur hasil dan penyebab galat.

## Rekam eksperimen

Gunakan satu sesi per percobaan/rute. Buat metadata JSON, misalnya
`experiment.json`, dengan informasi nyata (jangan biarkan placeholder):

```json
{
  "data_origin": "physical_hardware",
  "trial_id": "route_A_repeat_01",
  "operator": "nama operator",
  "route": "node awal dan tujuan",
  "firmware_build": "identitas binary yang benar-benar diunggah",
  "position_source": "real_uwb",
  "load_kg": 0,
  "floor": "jenis lantai",
  "reference_method": "alat/metode referensi independen",
  "reference_uncertainty_m": null,
  "clock_alignment": "metode sinkronisasi ke uptime ESP32",
  "calibration": "tanggal, radius roda, wheelbase, encoder, anchor UWB, TB6600 DIP",
  "runtime_config": "lokasi salinan config.get dan flag bench efektif"
}
```

`physical_hardware` adalah deklarasi operator, bukan hasil verifikasi otomatis.
Untuk mock/HIL pakai `hardware_with_mock_position`; simulasi pakai `simulation`.
Tanpa metadata asal data tercatat sebagai `unverified_serial`.

```powershell
python scripts/capture_hardware_log.py --port COM5 --label route_A_01 --experiment experiment.json
```

Port harus bebas: jangan buka perekam, dashboard serial, dan monitor PlatformIO
pada COM yang sama bersamaan. Perekam pasif secara default; tidak memulai motor.
Ctrl+C menghentikan pencatatan, **bukan** menghentikan motor. Hentikan trolley
dengan kontrol/E-stop yang tersedia sebelum mengakhiri sesi.

Sesi menyimpan byte RX mentah, paket JSON dengan UTC PC dan waktu monotonic
PC, metadata, Git commit/status, snapshot konfigurasi repository, dan SHA-256.
Snapshot repository **bukan jaminan konfigurasi yang aktif di ESP32**: arsipkan
binary/build flags, konfigurasi runtime/NVS, scene, dan kalibrasi aktual juga.
File secrets tidak disalin. Fragmen terakhir tanpa newline tetap ada di raw log.
Hash membantu mendeteksi perubahan, bukan membuktikan keaslian pengukuran.
Cadangkan folder sesi setelah selesai; folder hardware_logs diabaikan Git.

## Ekspor dan preview

```powershell
python scripts/journal_report.py hardware_logs/NAMA_SESI --output hardware_logs/NAMA_SESI/report_01
```

Buka `report_01/preview.html` di browser (tanpa server/internet). Tersedia
lintasan estimasi, 100 baris awal, metadata, CSV semua paket, dan JSON ringkasan.
Kolom CSV mengikuti nama field bertingkat, misalnya `pose.x_m`; satu baris per
paket, bukan hasil penggabungan sensor dengan waktu berbeda. Sel kosong berarti
field tidak tersedia, bukan nol. CSV menetralkan awalan formula pada string
untuk Excel; JSONL asli tetap sumber utama. Direktori output harus baru.
File JSONL dashboard juga dapat dibaca, tetapi provenance yang tidak tersedia
tidak direkonstruksi. Paket malformed/nonfinite dihitung, bukan dipakai sebagai
pengukuran. Laporan memuat seluruh sesi di memori; pecah sesi sangat panjang.

## Ground truth dan perhitungan

Ukur posisi dengan referensi independen: titik lantai tersurvei untuk uji diam,
atau kamera/tracker terkalibrasi untuk uji bergerak. Encoder odometry dan UWB
yang sedang dinilai bukan ground truth untuk dirinya sendiri. Samakan titik
referensi pada trolley (misalnya tengah axle), frame `smart_market_map`, meter,
origin kiri bawah, X kanan, Y atas. Dokumentasikan ketidakpastian alat referensi.

CSV referensi mempunyai header `timestamp_ms,x_m,y_m`. Isi hanya hasil ukur
nyata. Waktu harus diselaraskan secara independen ke uptime ESP32, bukan UTC PC.
Skrip mencocokkan timestamp **persis**, tanpa interpolasi atau nearest-neighbor.
Jika perlu resampling, lakukan sebagai tahap preprocessing terdokumentasi,
simpan referensi asli, metode, offset/drift, dan toleransi waktu. Jangan mengganti
timestamp sembarang agar match. Reset/duplikasi waktu navigasi ditolak: pisahkan
percobaan. Sampel tanpa pasangan atau pose invalid/stale dilaporkan jumlahnya.

```powershell
python scripts/journal_report.py hardware_logs/NAMA_SESI --ground-truth ground_truth.csv --output hardware_logs/NAMA_SESI/report_02
```

Galat posisi navigasi: `e_i = hypot(x_i - x_ref_i, y_i - y_ref_i)`.
RMSE: `sqrt(mean(e_i^2))`. Mean, median, maksimum, serta P95 nearest-rank
dilaporkan dalam meter. Ini galat **pose navigasi**, bukan otomatis galat UWB
mentah. Tanpa referensi, metrik tersebut `null`, bukan nol atau akurasi 100%.
Nilai cross-track dari controller adalah diagnostik internal, bukan validasi
lintasan fisik. Plot menghubungkan sampel, termasuk gap; lihat raw data untuk
menilai dropout. Telemetri 5 Hz tidak membuktikan dinamika loop motor 100 Hz.

## Protokol pengujian untuk naskah

Tetapkan sebelum eksperimen: rute, beban, kecepatan, kondisi LOS/NLOS, toleransi
sukses, timeout, jumlah pengulangan, dan alasan eksklusi. Simpan semua percobaan,
termasuk gagal/E-stop. Catat outcome fisik, waktu mulai/akhir, galat endpoint
independen, dan intervensi operator per trial. State ARRIVED saja tidak membuktikan
keberhasilan fisik. Bandingkan baseline dengan kondisi yang sama; pisahkan data
tuning dan evaluasi. Laporkan n trial, distribusi galat, success rate (sukses / semua
trial), dan interval kepercayaan antar-trial dengan metode yang dinyatakan.
Sampel berurutan dalam satu perjalanan bukan pengulangan independen.
Agregasi antar-trial dan interval kepercayaan belum dihitung oleh skrip ini.

Jangan memilih hanya hasil yang bagus atau menyebut data simulasi sebagai
eksperimen fisik. Artikel tetap membutuhkan kontribusi dan pembandingan yang
jelas; template dan log saja tidak menjamin penerimaan jurnal.

## Verifikasi tooling

```powershell
python -m unittest scripts.test_journal_logging
```

Fixtures test bersifat sintetis dan tidak boleh dimasukkan sebagai hasil hardware.
