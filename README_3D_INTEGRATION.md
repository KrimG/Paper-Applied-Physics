# Integrasi visualisasi 3D konveyor

## Apa yang berubah
- `conveyor_gui_v2.py` memiliki tab **Animasi 3D** yang tertanam di notebook Tkinter.
- Tab tersebut memutar ulang lintasan rantai/sprocket berdasarkan `w_sprocket` dari hasil simulasi Python `conveyor_model.py`. Grafik dan animasi memakai hasil run yang sama.
- Paket builder Simscape Multibody dari `Simulasi_Simscape_3D_Konveyor_Rebuild.zip` ditempatkan di `Simscape/3D/`.
- `run_simscape_3d_gui.m` membangun model native Simscape Multibody dan membuka Mechanics Explorer saat dipanggil dari MATLAB.

## Instalasi
Dari folder project:
```powershell
python -m pip install numpy scipy matplotlib
python conveyor_gui_v2.py
```
Jalankan simulasi seperti biasa, lalu buka tab **Animasi 3D**. Animasi dimulai otomatis setelah hasil konfigurasi pertama selesai dihitung.

## Bangun model Simscape Multibody
Di MATLAB R2026b:
```matlab
cd('C:\path\to\PAPER_DINAMIKA_ROTASI')
addpath(genpath(pwd))
mdl = run_simscape_3d_gui(4, 'C');
```
Atau:
```matlab
addpath(fullfile(pwd,'Simscape','3D'));
addpath(fullfile(pwd,'conveyor_matlab'));
mdl = build_sim3d(4,'C',false);
```
Memerlukan Simulink, Simscape, dan Simscape Multibody.

## Batasan penting
- Tab Python 3D adalah **kinematic replay/visualisasi**, bukan solver multibody 3D dan bukan perhitungan kontak gigi/rantai 3D.
- Model Simscape Multibody native tetap tersedia di `Simscape/3D/` dan dapat dibangun/ditinjau di Mechanics Explorer. Jendela Mechanics Explorer tidak di-embed ke Tkinter.
- Visualisasi embedded saat ini menggambarkan loop rantai, flight bars, sprocket, motor, dan simbol gearbox; tidak menampilkan detail gigi planetary yang dapat diputar satu per satu.
- Model builder belum dapat diuji di lingkungan ini karena MATLAB R2026b dan toolbox Simscape tidak tersedia di sini. Perlu compile/update model di komputer pengguna.
