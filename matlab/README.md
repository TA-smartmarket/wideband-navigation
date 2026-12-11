# Simulasi MATLAB Smart Trolley

Di MATLAB, jalankan:

```matlab
cd('D:\CODING\TUGAS_AKHIR\smart-trolley-navigation')
addpath('matlab')
r = smart_trolley_sim;                  % navigasi dari node pertama ke node 11
r = smart_trolley_sim('turn',90);       % putar kiri 90 derajat
r = smart_trolley_sim('turn',-90);      % putar kanan 90 derajat
r = smart_trolley_sim('turn',360);      % satu putaran penuh
r = smart_trolley_sim('straight',1);    % maju 1 meter
r = smart_trolley_sim('straight',-1);   % mundur 1 meter
```

Grafik menampilkan lintasan, animasi chassis/roda, kecepatan roda kiri/kanan,
dan heading kontinu. Panah merah menunjuk arah depan; titik referensi berada
di tengah poros roda belakang. Gambar chassis adalah skema wheelbase/track,
bukan model CAD atau pemeriksaan tabrakan footprint. Playback dipercepat.
Tutup jendela untuk menghentikan playback.

MEX otomatis dikompilasi dari `navigation_core/src` jika source berubah.
Memerlukan MATLAB dan compiler C++ MEX (di komputer ini: R2026b + Visual C++
2022). Tidak memerlukan Simulink atau toolbox tambahan. Jika compiler belum
dipilih, jalankan `mex -setup C++`.

Navigasi memakai Graph/Dijkstra/NavigationFsm asli, kalibrasi memakai
planTurn/CalibrationMotion, dan pose memakai DifferentialOdometry C++ asli.
Konfigurasi dibaca dari `config/graph.json` dan `config/navigation.json` tanpa
diubah. Plant roda ideal mengikuti command seketika; posisi dan heading
sempurna. Integrasi 100 Hz, navigasi 20 Hz. Tidak menghubungkan serial atau
menggerakkan hardware. Website utama tidak perlu dijalankan.

Pengujian tanpa animasi dan ekspor data:

```matlab
test_smart_trolley
r = smart_trolley_sim('navigation',11,false);
disp(r.status)
writetable(r.samples,'trolley_run.csv')
save('trolley_run.mat','r')
```

Status sukses: `ARRIVED` untuk navigasi, `COMPLETE` untuk kalibrasi. Batas
kalibrasi mengikuti core (maksimum jarak masing-masing roda 3 meter).
Sudut positif berlawanan arah jarum jam. Koordinat meter, +X kanan, +Y atas.
Simulasi ideal ini belum mencakup slip, kuantisasi encoder, noise UWB,
dinamika motor/caster, atau validasi perangkat keras.
