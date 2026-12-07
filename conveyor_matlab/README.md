# Simulasi MATLAB/Simulink - Penggerak Konveyor Rantai Pertambangan

Port 1:1 dari `conveyor_model.py` (parameter, persamaan, skenario, metrik).

## Isi
| File | Fungsi |
|---|---|
| `conveyor_prm.m` | Semua parameter (edit di sini). Setelah edit: `clear conveyor_dynamics` |
| `conveyor_dynamics.m` | Turunan 29 keadaan + 19 keluaran (motor FOC, gearbox planet 2 tingkat, torque limiter, sproket/rantai Kelvin-Voigt 6 segmen, beban material, Adaptive PID gain scheduling, Kgamma). Codegen-safe |
| `conveyor_x0.m`, `conveyor_scn.m` | Kondisi awal dan 5 skenario (Tabel 3.11) |
| `conveyor_metrics.m` | Tpeak, tegangan rantai maks, deviasi kecepatan, Kgamma, waktu pulih, energi |
| `build_conveyor_simulink.m` | Membangun `conveyor_sim.slx` |
| `run_conveyor_all.m` | Menjalankan 5 skenario x konfigurasi A/B/C, tabel metrik, plot |
| `plot_conveyor_results.m` | Plot perbandingan A/B/C |

## Cara pakai
```matlab
cd conveyor_matlab
build_conveyor_simulink            % sekali saja -> conveyor_sim.slx
R = run_conveyor_all('simulink');  % semua skenario x A/B/C
% atau tanpa Simulink (ode15s murni):
R = run_conveyor_all('ode', 4);    % hanya skenario 4
```
Konfigurasi: A = PID tetap tanpa limiter, B = PID tetap + limiter, C = Adaptive PID + limiter.

## Nilai acuan (dari conveyor_model.py, untuk verifikasi)
i_total = 25, Rp = 0.1646 m, vc = 1.014 m/s, F0 = 46.09 kN, T_out_nom = 7587 Nm, Tlim = 15593 Nm

| Skenario | Konfig | Tpeak gearbox (Nm) | F rantai maks (kN) | Dev. kec. maks (rad/s) | Kgamma maks | E_slip (kJ) |
|---|---|---|---|---|---|---|
| 4 | A | 17989 | 106.67 | 4.32 | 1.366 | 0 |
| 4 | B | 16400 | 102.00 | 3.87 | 1.366 | 0.212 |
| 4 | C | 16247 | 101.83 | 4.37 | 1.366 | 0.192 |
| 2 | A | 14283 | 88.91 | 6.01 | 3.000 | 0 |
| 2 | C | 14278 | 88.78 | 6.32 | 3.000 | 0 |
