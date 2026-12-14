%% Bangun 5 model .slx (tanpa menjalankan). Ubah daftar cfg bila perlu, mis. 'ABC'.
cfg = 'C';
for scn = 1:5
    for c = cfg
        build_sim3d(scn, c, false);
    end
end
