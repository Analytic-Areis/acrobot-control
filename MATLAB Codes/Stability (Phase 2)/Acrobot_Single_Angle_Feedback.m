%% ACROBOT_SINGLE_ANGLE_FEEDBACK  Can ONE measured angle hold the upright? (Section 4.7 of the report).
%   Makes these report figures (vector PDF + PNG) in Plots/Plots_Matlab/Stability/:
%     1. SingleAngle_PD
%     2. Observer_LQR
%   and prints every number the report quotes from them. Runtime about 1 minute.
%
%   The figures open on screen and are also saved. Run in MATLAB from this folder:   Acrobot_Single_Angle_Feedback
%   or from a terminal at the repo root (opens MATLAB with the figures):
%     matlab -r "run('$PWD/MATLAB Codes/Stability (Phase 2)/Acrobot_Single_Angle_Feedback.m')"

clear; here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'Shared Helpers'));
C = Plot_Style();

%% ===================== Figure 1: SingleAngle_PD =====================
% Report figure: PD feedback from ONE angle at E3.
%   (a, b) largest closed-loop real part over the (Kp, Kd) plane, measuring
%          q1 or q2: positive everywhere, so never stable;
%   (c)    nonlinear run with the best gains from 1 deg.
eqs   = [0 0; 0 pi; pi 0; pi pi];
names = {'E_1 down-down', 'E_2 down-up', 'E_3 up-up', 'E_4 up-down'};
opts  = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);

[A3, B3] = Acrobot_Linearize(pi, 0);

%% PD from one angle at E3: largest closed-loop real part over the gain plane
kp = linspace(-400, 400, 321);  kd = linspace(-150, 150, 241);
best = zeros(2, 3);
[fig, tl] = New_Figure(7.0, 2.55, 1, 3);
for j = 1:2
    Z = zeros(numel(kd), numel(kp));
    for a = 1:numel(kd)
        for b = 1:numel(kp)
            F = zeros(1, 4); F(j) = kp(b); F(j + 2) = kd(a);
            Z(a, b) = max(real(eig(A3 - B3*F)));
        end
    end
    [zmin, idx] = min(Z(:)); [ia, ib] = ind2sub(size(Z), idx);
    best(j, :) = [kp(ib), kd(ia), zmin];
    [num, ~] = ss2tf(A3, B3, [j == 1, j == 2, 0, 0], 0);
    fprintf('PD on q%d: b2 = %.4f, b0 = %.4f; min over grid of max Re = %.3f at Kp = %g, Kd = %g\n', ...
            j, num(3), num(5), zmin, kp(ib), kd(ia));
    ax = nexttile(tl); hold(ax, 'on');
    imagesc(ax, kp, kd, min(max(Z, 0.5), 30)); axis(ax, 'xy');
    set(ax, 'ColorScale', 'log'); clim(ax, [0.5 30]); colormap(ax, Heat_Colormap(C));
    contour(ax, kp, kd, Z, [1 2 3 5 10], 'k', 'LineWidth', 0.4);
    plot(ax, kp(ib), kd(ia), 'p', 'MarkerFaceColor', C.teal, 'MarkerEdgeColor', 'k', 'MarkerSize', 10);
    xlim(ax, kp([1 end])); ylim(ax, kd([1 end])); set(ax, 'Layer', 'top', 'XGrid', 'off', 'YGrid', 'off');
    xlabel(ax, 'K_p [N m/rad]'); if j == 1, ylabel(ax, 'K_d [N m s/rad]'); end
    title(ax, sprintf('(%s) PD on q_%d: min %.2f', 'a' + j - 1, j, zmin));
    if j == 2
        cb = colorbar(ax); cb.Label.String = 'max Re(pole) [1/s]'; cb.Ticks = [0.5 1 2 5 10 30];
    end
end
ax = nexttile(tl); hold(ax, 'on');
x0 = [pi + deg2rad(1); 0; 0; 0];
for j = 1:2
    g = best(j, :);
    qs3 = [pi 0];
    ctrl = @(x) -(g(1)*Wrap_Angle(x(j) - qs3(j)) + g(2)*x(j + 2));
    L = Simulate_Closed_Loop(x0, ctrl, 4, 1e-3, 5);
    m = rad2deg(hypot(Wrap_Angle(L.X(1, :) - pi), Wrap_Angle(L.X(2, :))));
    k = find(m > 170, 1); if ~isempty(k), m(k:end) = NaN; end
    fprintf('PD on q%d (best gains) from 1 deg: |dq| reaches 30 deg at %.2f s\n', j, L.t(find(m > 30, 1)));
    semilogy(ax, L.t, m, '-', 'Color', ternary(j == 1, C.navy, C.amber));
end
set(ax, 'YScale', 'log'); ylim(ax, [0.1 300]); xlim(ax, [0 4]);
xlabel(ax, 't [s]'); ylabel(ax, '|\deltaq| [deg]');
title(ax, '(c) nonlinear, \deltaq_1(0) = 1^\circ');
legend(ax, {'PD on q_1 (best)', 'PD on q_2 (best)'}, 'Location', 'southeast');
Save_Figure(fig, 'Stability', 'SingleAngle_PD');

%% ===================== Figure 2: Observer_LQR =====================
% Report figure: observer + LQR from ONE measured angle at E3.
%   (a) dq1 and (b) torque for three runs; (c) largest initial offset held
%   (bisection) measuring q1, measuring q2, and with full-state feedback.
clearvars -except here C
eqs   = [0 0; 0 pi; pi 0; pi pi];
names = {'E_1 down-down', 'E_2 down-up', 'E_3 up-up', 'E_4 up-down'};
opts  = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);

[A3, B3] = Acrobot_Linearize(pi, 0);

%% Observer + LQR from one measured angle at E3
Kobs = lqr(A3, B3, diag([10 10 1 1]), 1);           % same weights as the report
Lj = cell(1, 2);
for j = 1:2
    Cj = zeros(1, 4); Cj(j) = 1;
    Lj{j} = lqr(A3.', Cj.', eye(4), 1).';
    z = max(real(tzero(ss(A3, B3, Cj, 0))));
    pr = real(eig(A3)); pr = pr(pr > 0);
    fprintf('observer on q%d: K = [%s], L = [%s], eig(A-LC) = %s, RHP zero %.4f, |S| bound %.1f\n', j, ...
            num2str(Kobs, '%.2f '), num2str(Lj{j}.', '%.2f '), num2str(eig(A3 - Lj{j}*Cj).', '%.3f '), ...
            z, prod((z + pr)./abs(z - pr)));
end
held = @(L) all(abs(rad2deg(L.d(:))) < 90) && all(abs(rad2deg(L.d(:, end))) < 0.5);
roa = zeros(1, 3);
for c = 1:3
    lo = 0; hi = ternary(c == 3, 40, 10);
    for it = 1:12
        mid = (lo + hi)/2;
        if held(run_obs(A3, B3, Kobs, Lj, c, mid, 10)), lo = mid; else, hi = mid; end
    end
    roa(c) = lo;
end
fprintf('largest q1 offset held: observer q1 %.2f deg, observer q2 %.2f deg, full state %.2f deg\n', roa);

runs = {run_obs(A3, B3, Kobs, Lj, 1, 1.0, 8), run_obs(A3, B3, Kobs, Lj, 2, 0.1, 8), ...
        run_obs(A3, B3, Kobs, Lj, 1, 3.0, 8)};
sty = {'-', '-', '--'}; cl = {C.navy, C.amber, C.navy};
[fig, tl] = New_Figure(7.0, 2.45, 1, 3);
ax1 = nexttile(tl); hold(ax1, 'on'); ax2 = nexttile(tl); hold(ax2, 'on');
for r = 1:3
    plot(ax1, runs{r}.t, Break_Wraps(rad2deg(runs{r}.d(1, :))), sty{r}, 'Color', cl{r});
    plot(ax2, runs{r}.t, runs{r}.tau, sty{r}, 'Color', cl{r});
end
ylim(ax1, [-30 30]); xlabel(ax1, 't [s]'); ylabel(ax1, '\deltaq_1 [deg]');
title(ax1, '(a) observer + LQR, one angle');
legend(ax1, {'measure q_1, 1^\circ', 'measure q_2, 0.1^\circ', 'measure q_1, 3^\circ (falls)'}, 'Location', 'northeast');
yline(ax2, [-20 20], ':', 'Color', C.crimson, 'LineWidth', 1); ylim(ax2, [-22 22]);
xlabel(ax2, 't [s]'); ylabel(ax2, '\tau [N m]'); title(ax2, '(b) elbow torque (|\tau| \leq 20)');
ax = nexttile(tl);
b = bar(ax, roa, 0.6, 'FaceColor', 'flat'); b.CData = [C.navy; C.amber; C.grey];
set(ax, 'YScale', 'log', 'XTickLabel', {'obs. q_1', 'obs. q_2', 'full state'}); ylim(ax, [0.02 100]);
for c = 1:3
    text(ax, c, roa(c)*1.5, sprintf('%.2f^\\circ', roa(c)), 'HorizontalAlignment', 'center', 'FontSize', 7);
end
ylabel(ax, 'largest \deltaq_1(0) held [deg]'); title(ax, '(c) region held');
Save_Figure(fig, 'Stability', 'Observer_LQR');

%% ---------------------------------------------------------------- local functions
function out = ternary(c, a, b)
    if c, out = a; else, out = b; end
end

function L = run_obs(A, B, K, Lj, mode, d1deg, T)
% mode 1/2: observer driven by q_mode; mode 3: full-state LQR with the same K.
% Fixed-step RK4 (1 ms) on [plant; observer], torque held over each step.
    dt = 1e-3; n = round(T/dt); every = 5;
    x  = [pi + deg2rad(d1deg); 0; 0; 0];
    xh = zeros(4, 1);
    if mode < 3, xh(mode) = deg2rad(d1deg)*(mode == 1); end
    nl = floor(n/every) + 1; L.t = zeros(1, nl); L.d = zeros(2, nl); L.tau = zeros(1, nl);
    jl = 0;
    for i = 0:n
        e = [Wrap_Angle(x(1) - pi); Wrap_Angle(x(2)); x(3); x(4)];
        if mode == 3, tau = -K*e; else, tau = -K*xh; end
        tau = max(min(tau, 20), -20);
        if mod(i, every) == 0, jl = jl + 1; L.t(jl) = i*dt; L.d(:, jl) = e(1:2); L.tau(jl) = tau; end
        if abs(rad2deg(e(1))) > 170 || abs(rad2deg(e(2))) > 170
            L.t = L.t(1:jl); L.d = L.d(:, 1:jl); L.tau = L.tau(1:jl);
            L.d(:, end) = pi; return;                 % fallen: mark as not held
        end
        if i == n, break; end
        if mode < 3
            y = e(mode);
            fo = @(xh) A*xh + B*tau + Lj{mode}*(y - xh(mode));
            k1 = fo(xh); k2 = fo(xh + dt/2*k1); k3 = fo(xh + dt/2*k2); k4 = fo(xh + dt*k3);
            xh = xh + dt/6*(k1 + 2*k2 + 2*k3 + k4);
        end
        x = Acrobot_RK4_Step(x, tau, dt);
    end
end
