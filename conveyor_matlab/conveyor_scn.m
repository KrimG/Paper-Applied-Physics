function S = conveyor_scn(id)
%CONVEYOR_SCN  Informasi skenario pengujian (Tabel 3.11 makalah).
names = {'Operasi tanpa gangguan','Penyalaan dengan beban penuh', ...
         'Peningkatan beban bertahap','Pembebanan mendadak','Beban kejut berulang'};
T      = [10 12 14 12 14];
tdist  = [2 0 3 3 3];
S.id = id;  S.name = names{id};  S.T = T(id);
S.start_loaded = (id == 2);
S.t_dist = tdist(id);
end
