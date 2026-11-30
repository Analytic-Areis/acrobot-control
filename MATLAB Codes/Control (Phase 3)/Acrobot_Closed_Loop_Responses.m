%% ACROBOT_CLOSED_LOOP_RESPONSES  Time responses of every Phase 3 controller (Section 5).
%   Makes these report figures (vector PDF + PNG) in Plots/Plots_Matlab/Control/:
%     1. Upright_LQR_Response
%     2. Other_Equilibria
%   and prints every number the report quotes from them. Runtime about 30 s.
%
%   The figures open on screen and are also saved. Run in MATLAB from this folder:   Acrobot_Closed_Loop_Responses
%   or from a terminal at the repo root (opens MATLAB with the figures):
%     matlab -r "run('$PWD/MATLAB Codes/Control (Phase 3)/Acrobot_Closed_Loop_Responses.m')"

clear; here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'Shared Helpers'));
C = Plot_Style();

%% ===================== Figure 1: Upright_LQR_Response =====================
% Report figure: holding the upright E3.
%   (a, b) shoulder deviation and torque for LQR from 2 deg, pole placement
%          from 2 deg, and LQR just inside / just outside its q1 limit;
%   (c)    LQR from (-10, 25) deg, an offset along the centre-of-mass line.
%   Prints settling time and peak torque (table "How far ... still works").
%   RK4, 1 ms, |tau| <= 20 N m.
D = Acrobot_Phase3_Design();
lqr3 = D(1); place3 = D(2); qs = lqr3.qs;

% largest offset along q1 alone (1 deg grid, at rest) that the LQR still recovers
a = 0:40;
okq1 = Is_Converged(qs, Simulate_Batch(qs, lqr3.K, [qs(1) + deg2rad([a, -a]); qs(2)*ones(1, 82); zeros(2, 82)], 10));
lim1 = a(find(~(okq1(1:41) & okq1(42:82)), 1) - 1);
fprintf('E3 LQR recovers q1 offsets up to %g deg\n', lim1);

u = @(d) @(x) -d.K*[Wrap_Angle(x(1) - d.qs(1)); Wrap_Angle(x(2) - d.qs(2)); x(3); x(4)];
simulate = @(d, d0, T) Simulate_Closed_Loop([d.qs.' + deg2rad(d0(:)); 0; 0], u(d), T, 1e-3, 5);
dev = @(L) rad2deg(Wrap_Angle(L.X(1:2, :) - qs.'));
R = {simulate(lqr3, [2 0], 5), simulate(place3, [2 0], 5), simulate(lqr3, [lim1 - 0.5 0], 6), ...
     simulate(lqr3, [lim1 + 1.5 0], 6), simulate(lqr3, [-10 25], 6)};
lab = {'LQR, 2^\circ', 'pole placement, 2^\circ', sprintf('LQR, %g^\\circ (held)', lim1 - 0.5), ...
       sprintf('LQR, %g^\\circ (falls)', lim1 + 1.5), 'LQR, (-10^\circ, 25^\circ)'};
for i = 1:5
    dv = dev(R{i}); m = hypot(dv(1, :), dv(2, :));
    fprintf('%-26s settle %.2f s, peak |tau| %5.2f N m, end (%.3f, %.3f) deg\n', strrep(lab{i}, '^\circ', ' deg'), ...
            R{i}.t(find(m > 0.02*max(m), 1, 'last')), max(abs(R{i}.tau)), dv(1, end), dv(2, end));
end

[fig, tl] = New_Figure(7.0, 2.5, 1, 3);
ax1 = nexttile(tl); hold(ax1, 'on'); ax2 = nexttile(tl); hold(ax2, 'on');
sty = {'-', '-', '-', '--'}; cl = {C.navy, C.grey, C.teal, C.crimson};
for i = 1:4
    dv = dev(R{i});
    plot(ax1, R{i}.t, Break_Wraps(dv(1, :)), sty{i}, 'Color', cl{i}, 'DisplayName', lab{i});
    plot(ax2, R{i}.t, R{i}.tau, sty{i}, 'Color', cl{i}, 'LineWidth', 0.9);
end
ylim(ax1, [-40 40]); xlabel(ax1, 't [s]'); ylabel(ax1, '\deltaq_1 [deg]');
title(ax1, '(a) upright E_3: offset in q_1'); legend(ax1, 'Location', 'northeast');
yline(ax2, [-20 20], ':', 'Color', C.crimson, 'LineWidth', 1); ylim(ax2, [-22 22]);
xlabel(ax2, 't [s]'); ylabel(ax2, '\tau [N m]'); title(ax2, '(b) elbow torque (|\tau| \leq 20)');
ax3 = nexttile(tl); hold(ax3, 'on');
dv = dev(R{5});
plot(ax3, R{5}.t, dv(1, :), 'Color', C.navy); plot(ax3, R{5}.t, dv(2, :), 'Color', C.amber);
xlabel(ax3, 't [s]'); ylabel(ax3, 'deviation [deg]');
title(ax3, '(c) LQR from (-10^\circ, 25^\circ): held'); legend(ax3, {'\deltaq_1', '\deltaq_2'});
Save_Figure(fig, 'Control', 'Upright_LQR_Response');

%% ===================== Figure 2: Other_Equilibria =====================
% Report figure: control at E2, E4 and E1.
%   (a) E2 LQR from (60, 90) deg and (b) E4 LQR from (20, 30) deg with torque;
%   (c) E1 elbow PD vs open loop from (60, -60) deg; (d) the energy-shaping
%   Lyapunov function V_c along the E1 run (never increases).
%   Also prints the designed gains and closed-loop poles of every controller.
%   RK4, 1 ms, |tau| <= 20 N m.
clearvars -except here C
D = Acrobot_Phase3_Design();       % 1 E3 LQR, 2 E3 place, 3 E2 LQR, 4 E4 LQR, 5 E1 PD
for k = 1:5
    fprintf('%-18s K = [%s]  poles: %s\n', D(k).name, num2str(D(k).K, '%.2f '), ...
            num2str(sort(D(k).poles, 'ComparisonMethod', 'real').', '%.2f '));
end
[A1, B1, P1] = Acrobot_Linearize(0, 0);
M1 = [4.663 2.33; 2.33 1.33];
fprintf('E1 PD: Hessian of the shaped potential has eigenvalues %s; pure damping (Kd = 2) decays at %.4f 1/s vs %.4f 1/s\n', ...
        num2str(eig(-M1*P1 + diag([0 -5])).', '%.3f '), -max(real(eig(A1 - B1*[0 0 0 2]))), -max(real(D(5).poles)));

u = @(d) @(x) -d.K*[Wrap_Angle(x(1) - d.qs(1)); Wrap_Angle(x(2) - d.qs(2)); x(3); x(4)];
simulate = @(d, d0, T) Simulate_Closed_Loop([d.qs.' + deg2rad(d0(:)); 0; 0], u(d), T, 1e-3, 5);
dev = @(d, L) rad2deg(Wrap_Angle(L.X(1:2, :) - d.qs.'));
open1 = D(5); open1.K = zeros(1, 4);
R = {simulate(D(3), [60 90], 8), simulate(D(4), [20 30], 8), simulate(D(5), [60 -60], 25), simulate(open1, [60 -60], 25)};
for i = 1:3
    d = D(i + 2); dv = dev(d, R{i}); m = hypot(dv(1, :), dv(2, :));
    fprintf('%-18s settle %.2f s, peak |tau| %5.2f N m, end (%.4f, %.4f) deg\n', d.name, ...
            R{i}.t(find(m > 0.02*max(m), 1, 'last')), max(abs(R{i}.tau)), dv(1, end), dv(2, end));
end

[fig, tl] = New_Figure(7.2, 2.4, 1, 4);
ttl = {'(a) E_2 LQR from (60^\circ, 90^\circ)', '(b) E_4 LQR from (20^\circ, 30^\circ)'};
for i = 1:2
    L = R{i}; dv = dev(D(i + 2), L);
    ax = nexttile(tl); hold(ax, 'on');
    yyaxis(ax, 'left');
    plot(ax, L.t, Break_Wraps(dv(1, :)), '-', 'Color', C.navy);
    plot(ax, L.t, Break_Wraps(dv(2, :)), '-', 'Color', C.amber);
    ylabel(ax, 'deviation [deg]'); ax.YAxis(1).Color = 'k';
    yyaxis(ax, 'right');
    plot(ax, L.t, L.tau, '-', 'Color', [C.violet 0.6], 'LineWidth', 0.7);
    ylim(ax, [-60 22]); set(ax, 'YTick', [-20 0 20]); ax.YAxis(2).Color = C.violet;
    if i == 2, ylabel(ax, '\tau [N m]'); end
    xlim(ax, [0 L.t(end)]); xlabel(ax, 't [s]'); title(ax, ttl{i});
    if i == 1, legend(ax, {'\deltaq_1', '\deltaq_2', '\tau'}, 'Location', 'southeast'); end
end
ax = nexttile(tl); hold(ax, 'on');
plot(ax, R{4}.t, rad2deg(R{4}.X(1, :)), '-', 'Color', [0.65 0.65 0.65], 'LineWidth', 0.8);
plot(ax, R{3}.t, rad2deg(R{3}.X(1, :)), '-', 'Color', C.navy);
xlim(ax, [0 25]); xlabel(ax, 't [s]'); ylabel(ax, '\deltaq_1 [deg]');
title(ax, '(c) E_1 from (60^\circ, -60^\circ)'); legend(ax, {'open loop', 'elbow PD'}, 'Location', 'northeast');
ax = nexttile(tl);
L = R{3}; Vc = Acrobot_Energy(L.X) - (-24.525) + 0.5*(-5)*L.X(2, :).^2;   % Kp = -5
semilogy(ax, L.t, max(Vc, 1e-6), '-', 'Color', C.teal);
xlim(ax, [0 25]); xlabel(ax, 't [s]'); ylabel(ax, 'V_c [J]');
title(ax, '(d) E_1: V_c = E - E^* + K_p\deltaq_2^2/2');
fprintf('E1 PD: Vc(0) = %.2f J, never increases: %d\n', Vc(1), all(diff(Vc) <= 1e-6));
Save_Figure(fig, 'Control', 'Other_Equilibria');
