%% ACROBOT_SWINGUP_GAIN_STUDY  Report figure: why the chosen gains work and others fail.
%   1. Gain search over 144 designs (k1, k2, k3, c_sw) from 0.05 rad off hanging,
%      then every successful design from the 40 random test starts.
%   2. Success map over (k1, k3) at k2 = 2, c_sw = 5 (40 starts each).
%   3. Saturation study: share of the swing-up phase at the torque limit.
%   Figure: (a) energy and (b) distance to the upright from 3 deg, chosen
%   (20, 2, 3) vs textbook (50, 5, 10) gains; (c) the success map.
%   Grids: vectorised RK4, 2 ms, 40 s; single runs: RK4, 1 ms.
%   SwingUp_Test_Starts_40.csv holds the 40 random test starts of the report.
%   Output: Plots/Plots_Matlab/SwingUp/SwingUp_Gain_Study.{pdf,png}
%   Runtime about 3 minutes.
%
%   The figures open on screen and are also saved. Run in MATLAB from this folder:   Acrobot_SwingUp_Gain_Study
%   or from a terminal at the repo root (opens MATLAB with the figures):
%     matlab -r "run('$PWD/MATLAB Codes/Swing-Up (Phase 4)/Acrobot_SwingUp_Gain_Study.m')"

clear; here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'Shared Helpers'));
C = Plot_Style();
[A3, B3] = Acrobot_Linearize(pi, 0);
[K3, S3] = lqr(A3, B3, eye(4), 0.03);
gains = [20 2 3]; csw = 5; Etop = 24.525;
starts = readmatrix(fullfile(here, 'SwingUp_Test_Starts_40.csv')).';     % 4 x 40

%% Gain search and robustness
[k1g, k2g, k3g, cg] = ndgrid([20 50 100], [2 5 10], [0.3 1 3 10], [0.5 1 2 5]);
G = [k1g(:) k2g(:) k3g(:) cg(:)].';
ok = Run_Batch([0.05; 0; 0; 0]*ones(1, size(G, 2)), G, K3, S3);
fprintf('gain search: %d of %d designs swung up and held\n', sum(ok), numel(ok));
idx = find(ok); n = numel(idx);
[okr, first] = Run_Batch(repmat(starts, 1, n), kron(G(:, idx), ones(1, 40)), K3, S3);
okr = reshape(okr, 40, n); first = reshape(first, 40, n);
res = zeros(n, 6);
for j = 1:n, res(j, :) = [G(:, idx(j)).', sum(okr(:, j)), median(first(okr(:, j), j))]; end
res = sortrows(res, [-5 6]);
fprintf('best designs   k1   k2   k3    c  held/40  median first catch [s]\n');
fprintf('            %5g %4g %4g %4g %6d %10.2f\n', res(1:min(8, n), :).');

%% Success map over (k1, k3)
K1s = [20 50 100]; K3s = [0.3 1 3 10];
rate = zeros(4, 3);
for a = 1:4
    P = kron([K1s; 2*ones(1, 3); K3s(a)*ones(1, 3); csw*ones(1, 3)], ones(1, 40));
    rate(a, :) = mean(reshape(Run_Batch(repmat(starts, 1, 3), P, K3, S3), 40, 3), 1);
end
fprintf('held from 40 starts [%%] (rows k3 = 0.3 1 3 10, columns k1 = 20 50 100):\n'); disp(round(100*rate));

%% Saturation study
study = [20 2 3 5; 50 2 3 5; 100 2 3 5; 20 2 0.3 5; 50 5 10 5; 50 5 10 1].';
[oks, ~, satf] = Run_Batch(repmat(starts, 1, 6), kron(study, ones(1, 40)), K3, S3);
oks = reshape(oks, 40, 6);
for s = 1:6
    fprintf('gains (%g, %g, %g), c = %g: held %2d of 40, swing-up at the torque limit %.0f%% of the time\n', ...
            study(:, s), sum(oks(:, s)), 100*satf(s));
end

%% Chosen vs textbook gains from 3 deg (RK4, 1 ms)
simulate = @(g) Simulate_Closed_Loop([deg2rad([3; 0]); 0; 0], @(x) Acrobot_Phase4_Controller(x, K3, S3, g, csw), 25, 1e-3, 2);
Lg = simulate(gains); Lo = simulate([50 5 10]);
[~, Lg.on, Lg.V] = Acrobot_Phase4_Controller_Batch(Lg.X, [gains csw], K3, S3);
[~, Lo.on, Lo.V] = Acrobot_Phase4_Controller_Batch(Lo.X, [50 5 10 csw], K3, S3);
Lg.E = Acrobot_Energy(Lg.X); Lo.E = Acrobot_Energy(Lo.X);
e = rad2deg([Wrap_Angle(Lo.X(1, end) - pi), Wrap_Angle(Lo.X(2, end))]);
fprintf('textbook (50, 5, 10) from 3 deg: first entry %.2f s, deviation at 25 s (%.1f, %.1f) deg, saturated %.1f%%\n', ...
        Lo.t(find(Lo.on, 1)), e, 100*mean(abs(Lo.tau) >= 19.999));

[fig, tl] = New_Figure(7.1, 2.5, 1, 3);
ax = nexttile(tl); hold(ax, 'on');
plot(ax, Lo.t, Lo.E, 'Color', C.crimson); plot(ax, Lg.t, Lg.E, 'Color', C.teal); yline(ax, Etop, ':k');
xlim(ax, [0 25]); xlabel(ax, 't [s]'); ylabel(ax, 'E [J]'); title(ax, '(a) energy: textbook gains overshoot');
legend(ax, {'(50, 5, 10)', '(20, 2, 3)'}, 'Location', 'southeast');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, Lo.t, Lo.V, 'Color', C.crimson, 'LineWidth', 0.9); plot(ax, Lg.t, Lg.V, 'Color', C.teal, 'LineWidth', 0.9);
yline(ax, csw, '--k'); text(ax, 0.4, csw*2.2, 'catch threshold', 'FontSize', 7);
set(ax, 'YScale', 'log'); ylim(ax, [1e-6 1e4]); xlim(ax, [0 25]);
xlabel(ax, 't [s]'); ylabel(ax, 'x^TSx'); title(ax, '(b) distance to the upright');
ax = nexttile(tl);
imagesc(ax, 1:3, 1:4, 100*rate); axis(ax, 'xy'); clim(ax, [0 100]);
colormap(ax, interp1([0 0.5 1], [C.crimson; 1 0.95 0.80; C.teal], linspace(0, 1, 256)));
for a = 1:4
    for b = 1:3
        text(ax, b, a, sprintf('%.0f%%', 100*rate(a, b)), 'HorizontalAlignment', 'center', ...
             'FontSize', 7.5, 'FontWeight', 'bold');
    end
end
set(ax, 'XTick', 1:3, 'XTickLabel', string(K1s), 'YTick', 1:4, 'YTickLabel', string(K3s), ...
        'XGrid', 'off', 'YGrid', 'off', 'Box', 'on');
xlabel(ax, 'k_1'); ylabel(ax, 'k_3'); title(ax, '(c) held from 40 starts (k_2 = 2)');
Save_Figure(fig, 'SwingUp', 'SwingUp_Gain_Study');

%% ---------------------------------------------------------------- local functions
function [ok, first, satfrac] = Run_Batch(X, P, K, S)
% 40 s of the hybrid loop for every column (RK4, 2 ms). held = within 1 deg and
% 0.05 rad/s of E3 at the end; first = time of the first catch; satfrac = share
% of the swing-up phase at the torque limit, per block of 40 columns.
    dt = 2e-3; n = round(40/dt); N = size(X, 2);
    first = nan(1, N); satn = zeros(1, N); swn = zeros(1, N);
    for i = 1:n
        [tau, on, ~, usw] = Acrobot_Phase4_Controller_Batch(X, P, K, S);
        first(isnan(first) & on) = (i - 1)*dt;
        satn = satn + (~on & abs(usw) > 20); swn = swn + ~on;
        X = Acrobot_RK4_Step(X, tau, dt);
    end
    ok = Is_Converged([pi 0], X);
    nb = floor(N/40); satfrac = zeros(1, max(nb, 1));
    for b = 1:nb
        c = (b - 1)*40 + (1:40);
        satfrac(b) = sum(satn(c))/max(sum(swn(c)), 1);
    end
end
