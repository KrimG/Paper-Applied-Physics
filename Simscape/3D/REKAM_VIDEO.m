%% Rekam animasi ke video. Jalankan setelah salah satu SIMx selesai
%  dan jendela Mechanics Explorer masih terbuka.
mdl = bdroot;
smwritevideo(mdl, mdl, 'PlaybackSpeedRatio', 0.25, 'FrameRate', 30);
