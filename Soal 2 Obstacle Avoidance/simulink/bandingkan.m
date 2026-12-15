% Jalankan model Simulink lalu bandingkan lintasannya dengan log CoppeliaSim.
folder = fileparts(mfilename('fullpath'));
logs = fullfile(folder, '..', 'logs');
if ~isfile(fullfile(folder, 'gotogoal_unicycle.slx')), buat_model(); end

f = dir(fullfile(logs, 'lintasan_2*.csv'));          % log go-to-goal tanpa rintangan
[~, i] = max([f.datenum]);
c = readtable(fullfile(logs, f(i).name));
tg = readtable(fullfile(logs, 'target.csv'));
[~, awal] = unique(c.t_s, 'first'); c = c(sort(awal), :);

mdl = 'gotogoal_unicycle';
load_system(fullfile(folder, [mdl '.slx']));
in = Simulink.SimulationInput(mdl);
in = in.setVariable('target', [tg.x_m tg.y_m]);
in = in.setVariable('x0', c.x_m(1));
in = in.setVariable('y0', c.y_m(1));
in = in.setVariable('th0', c.theta_rad(1));
out = sim(in);
t = out.tout; xs = out.s_x; ys = out.s_y;

n = min(numel(t), height(c));                          % langkah waktu sama, 0.05 s
e = hypot(xs(1:n) - c.x_m(1:n), ys(1:n) - c.y_m(1:n));
% galat bentuk lintasan: jarak tiap titik CoppeliaSim ke titik Simulink terdekat (tanpa waktu)
d = arrayfun(@(k) min(hypot(xs - c.x_m(k), ys - c.y_m(k))), 1:height(c));
pj = @(x, y) sum(hypot(diff(x), diff(y)));
hasil = table(string(f(i).name), t(end), c.t_s(end), pj(xs, ys), pj(c.x_m, c.y_m), ...
    1000*sqrt(mean(e.^2)), 1000*max(e), 1000*sqrt(mean(d.^2)), 1000*max(d), 'VariableNames', ...
    {'log_coppelia','waktu_simulink_s','waktu_coppelia_s','panjang_simulink_m', ...
     'panjang_coppelia_m','galat_rms_mm','galat_maks_mm','bentuk_rms_mm','bentuk_maks_mm'});
disp(hasil)
writetable(hasil, fullfile(logs, 'simulink_vs_coppelia.csv'));

fig = figure('Visible','off', 'Position',[0 0 1000 450], 'Color','w');
subplot(1,2,1); plot(c.x_m, c.y_m, 'b', xs, ys, 'r--'); hold on
plot(tg.x_m, tg.y_m, 'ko'); axis equal; grid on; xlabel('x (m)'); ylabel('y (m)')
legend('CoppeliaSim','Simulink','target','Location','best'); title('Lintasan')
subplot(1,2,2); plot(t(1:n), 1000*e(1:n)); grid on
xlabel('t (s)'); ylabel('selisih posisi (mm)'); title('Galat terhadap waktu')
exportgraphics(fig, fullfile(logs, 'simulink_vs_coppelia.png'), 'Resolution', 130);
close_system(mdl, 0);
