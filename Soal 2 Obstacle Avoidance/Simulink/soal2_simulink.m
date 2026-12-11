% Soal 2 butir 6: model unicycle P3DX + pengendali pose di Simulink, dibandingkan dengan CoppeliaSim
% Penulis: Ainur Rizza
% Jalankan dari folder ini: matlab -batch "soal2_simulink"
% Masukan : ../Log/langkah_goal.csv (skenario 1, go-to-goal), ../Log/geometri.json
% Keluaran: soal2_unicycle.slx, ../Log/simulink_vs_coppelia.csv, ../Laporan/gambar/simulink_*.png

% Connection (data CoppeliaSim)
here = fileparts(mfilename('fullpath'));                                  % folder skrip ini
data = readtable(fullfile(here, '..', 'Log', 'langkah_goal.csv'));        % log per langkah skenario 1
geo = jsondecode(fileread(fullfile(here, '..', 'Log', 'geometri.json'))); % jari-jari roda, jarak antar-roda dari scene
gdir = fullfile(here, '..', 'Laporan', 'gambar');                         % folder gambar laporan
if ~exist(gdir, 'dir'), mkdir(gdir); end                                  % buat bila belum ada

% Variables
mdl = 'soal2_unicycle';                                                   % nama model Simulink
data = data(data.skenario == 1, :);                                       % hanya skenario 1
t = data.t; dt = 0.05;                                                    % waktu log dan langkah CoppeliaSim
P.r = geo.r; P.L = geo.L; P.wmax = geo.wmax;                              % parameter robot dari scene
P.vmax = 0.35; P.wlim = 1.6; P.krho = 0.9; P.kalpha = 2.2; P.tol = 0.12;  % pengendali sama dengan Python (CFG)
P.targets = [1.8 -1.8; 1.8 1.8; -1.8 1.8];                               % target skenario 1
P.start = [data.x(1); data.y(1); data.theta(1)];                          % pose awal (titik tengah sumbu roda)

% Identification (motor roda orde satu dan efisiensi putar)
cmd = [data.wl_cmd data.wr_cmd]; meas = [data.wl data.wr];                % kecepatan roda perintah dan terukur
fo = @(tau) first_order(cmd, dt, tau);                                    % respons orde satu dari perintah
tau_m = fminsearch(@(z) rms(reshape(fo(exp(z)) - meas, [], 1)), log(0.1));  % cari tau terbaik
tau_m = exp(tau_m);                                                       % konstanta waktu motor (s)
w_th = P.r * (meas(:, 2) - meas(:, 1)) / P.L;                             % omega teori dari roda terukur
w_ms = [diff(unwrap(data.theta)) / dt; 0];                                % omega terukur dari sudut hadap
sel = abs(w_th) > 0.3;                                                    % hanya saat benar-benar berputar
kappa = (w_th(sel)' * w_ms(sel)) / (w_th(sel)' * w_th(sel));              % regresi kuadrat terkecil: omega_ukur = kappa * omega_teori
fprintf('tau motor = %.4f s, efisiensi putar kappa = %.3f\n', tau_m, kappa);

% Model building
build_model(mdl);                                                         % rakit dan simpan soal2_unicycle.slx

% Comparison
[q0, t0] = run_model(mdl, P, 0.01, 1.0, t(end));                          % model ideal (motor hampir seketika, tanpa slip)
[q1, t1] = run_model(mdl, P, tau_m, kappa, t(end));                       % model teridentifikasi
pc = [data.x data.y];                                                     % lintasan CoppeliaSim
e0 = path_error(q0, pc); e1 = path_error(q1, pc);                         % galat lintasan rata-rata dan maksimum
fin = @(q, tt) tt(find(vecnorm(q(:, 1:2) - P.targets(end, :), 2, 2) < P.tol, 1));  % waktu mencapai target terakhir
T = table({'Simulink ideal'; 'Simulink teridentifikasi'; 'CoppeliaSim'}, ...
          [e0(1); e1(1); 0] * 1000, [e0(2); e1(2); 0] * 1000, [fin(q0, t0); fin(q1, t1); t(end)], ...
          [0.01; tau_m; NaN], [1; kappa; NaN], ...
          'VariableNames', {'model', 'galat_rata_mm', 'galat_maks_mm', 'waktu_tempuh_s', 'tau_motor_s', 'kappa'});
writetable(T, fullfile(here, '..', 'Log', 'simulink_vs_coppelia.csv'));    % simpan tabel
disp(T);
plot_paths(pc, q0, q1, P, fullfile(gdir, 'simulink_lintasan.png'));       % grafik lintasan
plot_wheels(t, cmd, meas, fo(tau_m), fullfile(gdir, 'simulink_motor.png'));  % grafik identifikasi motor
q0 = P.start; targets = P.targets; Pc = [P.vmax P.wlim P.krho P.kalpha P.tol]; G = [P.r P.L P.wmax]; Tend = t(end) + 5;  % parameter contoh: model teridentifikasi
save(fullfile(here, 'soal2_param.mat'), 'q0', 'targets', 'Pc', 'G', 'tau_m', 'kappa', 'Tend');  % dipakai bila model dibuka lalu tombol Run ditekan
open_system(mdl); print(['-s' mdl], '-dpng', '-r150', fullfile(gdir, 'simulink_model.png'));  % diagram blok
close_system(mdl, 0);

% Functions
function y = first_order(u, dt, tau)                                      % tau*dy/dt + y = u, diskret langkah dt
    a = exp(-dt / tau); y = zeros(size(u));                               % koefisien diskret
    for k = 2:size(u, 1), y(k, :) = a * y(k - 1, :) + (1 - a) * u(k - 1, :); end  % perintah baru berlaku langkah berikutnya
end

function build_model(mdl)                                                 % merakit model Simulink lewat skrip
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    f = fullfile(fileparts(mfilename('fullpath')), [mdl '.slx']);
    if exist(f, 'file'), delete(f); end                                   % bangun ulang dari nol
    new_system(mdl); open_system(mdl);
    set_param(mdl, 'Solver', 'ode4', 'FixedStep', '0.005', 'StopTime', 'Tend');  % langkah tetap 5 ms
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Pengendali pose'], 'Position', [140 80 280 160]);
    set_code([mdl '/Pengendali pose'], sprintf(['function [v, w] = ctrl(q, targets, P)\n' ...
        '%% go-to-goal (M4) + target berurutan (M5); sama dengan pose_control() di Python\n' ...
        'persistent k\nif isempty(k), k = 1; end\n' ...
        'v = 0; w = 0;\nif k > size(targets, 1), return; end\n' ...
        'd = targets(k, :).'' - q(1:2);\nrho = norm(d);\n' ...
        'if rho < P(5), k = k + 1; return; end\n' ...
        'alpha = atan2(sin(atan2(d(2), d(1)) - q(3)), cos(atan2(d(2), d(1)) - q(3)));\n' ...
        'v = min(P(1), P(3) * rho) * max(0, cos(alpha));\n' ...
        'w = max(-P(2), min(P(2), P(4) * alpha));\n']), '0.05');  % diskret 0,05 s seperti pengendali Python
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Kinematika balik roda'], 'Position', [330 80 470 160]);
    set_code([mdl '/Kinematika balik roda'], sprintf(['function wlr = ik(v, w, G)\n' ...
        '%% omega roda = (v -/+ w L/2) / r, diskalakan bila melewati batas roda\n' ...
        'wlr = [(v - w * G(2) / 2); (v + w * G(2) / 2)] / G(1);\n' ...
        'wlr = wlr / max(1, max(abs(wlr)) / G(3));\n']));
    add_block('simulink/Math Operations/Sum', [mdl '/Galat roda'], 'Inputs', '+-', 'Position', [510 110 530 130]);
    add_block('simulink/Math Operations/Gain', [mdl '/1 per tau motor'], 'Gain', '1/tau_m', 'Position', [560 105 610 135]);
    add_block('simulink/Continuous/Integrator', [mdl '/Kecepatan roda'], 'InitialCondition', '[0; 0]', 'Position', [640 105 670 135]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Model unicycle'], 'Position', [710 80 850 160]);
    set_code([mdl '/Model unicycle'], sprintf(['function dq = uni(wlr, q, G, kappa)\n' ...
        '%% kinematika maju: v = r (wl + wr)/2, w = kappa r (wr - wl)/L; x'' = v cos th, y'' = v sin th, th'' = w\n' ...
        'v = G(1) * (wlr(1) + wlr(2)) / 2;\nw = kappa * G(1) * (wlr(2) - wlr(1)) / G(2);\n' ...
        'dq = [v * cos(q(3)); v * sin(q(3)); w];\n']));
    add_block('simulink/Continuous/Integrator', [mdl '/Pose'], 'InitialCondition', 'q0', 'Position', [890 105 920 135]);
    add_block('simulink/Sinks/To Workspace', [mdl '/q_sim'], 'VariableName', 'q_sim', 'SaveFormat', 'Structure With Time', 'Position', [960 105 1020 135]);
    add_block('simulink/Sources/Constant', [mdl '/Targets'], 'Value', 'targets', 'Position', [30 110 80 130]);
    add_block('simulink/Sources/Constant', [mdl '/Parameter kendali'], 'Value', 'Pc', 'Position', [30 145 80 165]);
    add_block('simulink/Sources/Constant', [mdl '/Geometri'], 'Value', 'G', 'Position', [260 190 310 210]);
    add_block('simulink/Sources/Constant', [mdl '/Efisiensi putar'], 'Value', 'kappa', 'Position', [640 190 690 210]);
    L = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');
    L('Pose/1', 'Pengendali pose/1'); L('Targets/1', 'Pengendali pose/2'); L('Parameter kendali/1', 'Pengendali pose/3');
    L('Pengendali pose/1', 'Kinematika balik roda/1'); L('Pengendali pose/2', 'Kinematika balik roda/2'); L('Geometri/1', 'Kinematika balik roda/3');
    L('Kinematika balik roda/1', 'Galat roda/1'); L('Galat roda/1', '1 per tau motor/1'); L('1 per tau motor/1', 'Kecepatan roda/1');
    L('Kecepatan roda/1', 'Galat roda/2'); L('Kecepatan roda/1', 'Model unicycle/1'); L('Pose/1', 'Model unicycle/2');
    L('Geometri/1', 'Model unicycle/3'); L('Efisiensi putar/1', 'Model unicycle/4');
    L('Model unicycle/1', 'Pose/1'); L('Pose/1', 'q_sim/1');
    add_block('simulink/Signal Routing/Demux', [mdl '/Pisah pose'], 'Outputs', '3', 'Position', [960 170 965 230]);  % x, y, theta
    add_block('simulink/Sinks/XY Graph', [mdl '/Lintasan XY'], 'xmin', '-2.5', 'xmax', '2.5', 'ymin', '-2.5', 'ymax', '2.5', 'Position', [1010 170 1050 210]);  % lintasan saat Run manual
    add_block('simulink/Sinks/Terminator', [mdl '/Abaikan theta'], 'Position', [1010 225 1025 240]);
    L('Pose/1', 'Pisah pose/1'); L('Pisah pose/1', 'Lintasan XY/1'); L('Pisah pose/2', 'Lintasan XY/2'); L('Pisah pose/3', 'Abaikan theta/1');
    set_param(mdl, 'PostLoadFcn', ['f = fullfile(fileparts(get_param(''' mdl ''', ''FileName'')), ''soal2_param.mat''); if exist(f, ''file''), load(f); end']);  % model dibuka manual: parameter contoh langsung ada di workspace
    save_system(mdl, f);
end

function set_code(blk, code, ts)                                          % isi kode blok MATLAB Function (ts = waktu cuplik opsional)
    ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', blk);
    ch.Script = code;
    if nargin > 2, ch.ChartUpdate = 'DISCRETE'; ch.SampleTime = ts; end  % blok diskret
end

function [q, tt] = run_model(mdl, P, tau_m, kappa, tend)                  % jalankan model dengan parameter tertentu
    si = Simulink.SimulationInput(mdl);
    si = si.setVariable('q0', P.start).setVariable('targets', P.targets).setVariable('Pc', [P.vmax P.wlim P.krho P.kalpha P.tol]);
    si = si.setVariable('G', [P.r P.L P.wmax]).setVariable('tau_m', tau_m).setVariable('kappa', kappa).setVariable('Tend', tend + 5);
    clear functions;                                                      % reset variabel persistent pengendali
    out = sim(si);
    v = squeeze(out.q_sim.signals.values);
    if size(v, 1) ~= numel(out.q_sim.time), v = v'; end
    q = v; tt = out.q_sim.time;
end

function e = path_error(q, pc)                                            % jarak tiap titik CoppeliaSim ke lintasan Simulink terdekat
    d = zeros(size(pc, 1), 1);
    for i = 1:size(pc, 1), d(i) = min(vecnorm(q(:, 1:2) - pc(i, :), 2, 2)); end
    e = [mean(d) max(d)];
end

function plot_paths(pc, q0, q1, P, file)                                  % gambar lintasan
    f = figure('Visible', 'off', 'Position', [100 100 620 560]); hold on; grid on; box on; axis equal;
    plot(pc(:, 1), pc(:, 2), '-', 'Color', [0.69 0.48 0.07], 'LineWidth', 3);
    plot(q0(:, 1), q0(:, 2), ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.6);
    plot(q1(:, 1), q1(:, 2), '--', 'Color', [0.11 0.12 0.14], 'LineWidth', 1.4);
    plot(P.targets(:, 1), P.targets(:, 2), 'o', 'MarkerSize', 12, 'MarkerFaceColor', [0.85 0.15 0.1], 'MarkerEdgeColor', 'k');
    plot(P.start(1), P.start(2), 's', 'MarkerSize', 10, 'MarkerFaceColor', [0.2 0.2 0.2]);
    xlim([-2.5 2.5]); ylim([-2.5 2.5]); xlabel('x (m)'); ylabel('y (m)');
    legend({'CoppeliaSim', 'Simulink ideal', 'Simulink teridentifikasi', 'target', 'awal'}, 'Location', 'southoutside', 'NumColumns', 3);
    title('Skenario 1: lintasan go-to-goal'); exportgraphics(f, file, 'Resolution', 150); close(f);
end

function plot_wheels(t, cmd, meas, fit, file)                             % gambar identifikasi motor roda
    f = figure('Visible', 'off', 'Position', [100 100 1100 330]);
    n = min(numel(t), 240);
    for j = 1:2
        subplot(1, 2, j); hold on; grid on; box on;
        plot(t(1:n), cmd(1:n, j), 'k:', 'LineWidth', 1.4); plot(t(1:n), meas(1:n, j), '-', 'Color', [0.69 0.48 0.07], 'LineWidth', 2.2);
        plot(t(1:n), fit(1:n, j), '--', 'Color', [0.11 0.12 0.14], 'LineWidth', 1.3);
        nama = {'kiri', 'kanan'};                                         % nama roda
        xlabel('waktu (s)'); ylabel('rad/s'); title(['Roda ' nama{j}]);
        if j == 1, legend({'perintah', 'CoppeliaSim', 'model orde satu'}, 'Location', 'best'); end
    end
    exportgraphics(f, file, 'Resolution', 150); close(f);
end
