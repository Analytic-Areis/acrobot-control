%% ACROBOT_SWINGUP_SIMULATIONS  Swing-up runs: from 3 deg, knocked off and re-caught, awkward start (Section 6).
%   Makes these report figures (vector PDF + PNG) in Plots/Plots_Matlab/SwingUp/:
%     1. SwingUp_Response
%     2. SwingUp_Recovery
%   and prints every number the report quotes from them. Runtime about 30 s.
%
%   The figures open on screen and are also saved. Run in MATLAB from this folder:   Acrobot_SwingUp_Simulations
%   or from a terminal at the repo root (opens MATLAB with the figures):
%     matlab -r "run('$PWD/MATLAB Codes/Swing-Up (Phase 4)/Acrobot_SwingUp_Simulations.m')"

clear; here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'Shared Helpers'));
C = Plot_Style();

%% ===================== Figure 1: SwingUp_Response =====================
% Report figure: swing-up from 3 deg off hanging.
%   (a) joint angles, (b) energy pumped up to E_top, (c) elbow torque;
%   shaded where the upright LQR is active. Gains k = (20, 2, 3), c_sw = 5.
%   RK4, 1 ms, |tau| <= 20 N m.
[A3, B3] = Acrobot_Linearize(pi, 0);
[K3, S3] = lqr(A3, B3, eye(4), 0.03);
gains = [20 2 3]; csw = 5; Etop = 24.525;

L = Simulate_Closed_Loop([deg2rad([3; 0]); 0; 0], @(x) Acrobot_Phase4_Controller(x, K3, S3, gains, csw), 12, 1e-3, 2);
[~, L.on] = Acrobot_Phase4_Controller_Batch(L.X, [gains csw], K3, S3);
L.E = Acrobot_Energy(L.X);
e = rad2deg([Wrap_Angle(L.X(1, end) - pi), Wrap_Angle(L.X(2, end))]);
sat = 100*mean(abs(L.tau) >= 19.999);
fprintf('swing-up from (3, 0) deg: first catch %.2f s, final deviation (%.4f, %.4f) deg, saturated %.1f%%, peak E %.2f J\n', ...
        L.t(find(L.on, 1)), e, sat, max(L.E));

[fig, tl] = New_Figure(7.1, 2.45, 1, 3);
ax = nexttile(tl); hold(ax, 'on');
plot(ax, L.t, rad2deg(L.X(1, :)), 'Color', C.navy); plot(ax, L.t, rad2deg(L.X(2, :)), 'Color', C.amber);
yline(ax, 180, ':k'); xlim(ax, [0 L.t(end)]); Shade_LQR(ax, L, C);
xlabel(ax, 't [s]'); ylabel(ax, 'angle [deg]');
title(ax, '(a) joint angles (shaded: LQR on)'); legend(ax, {'q_1', 'q_2'}, 'Location', 'southeast');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, L.t, L.E, 'Color', C.violet); yline(ax, Etop, ':k'); xlim(ax, [0 L.t(end)]);
text(ax, L.t(end), Etop + 4, 'E_{top} = 24.5 J', 'HorizontalAlignment', 'right'); Shade_LQR(ax, L, C);
xlabel(ax, 't [s]'); ylabel(ax, 'E [J]'); title(ax, '(b) energy pumped to E_{top}');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, L.t, L.tau, 'Color', C.crimson, 'LineWidth', 0.9); yline(ax, [-20 20], ':', 'Color', C.grey);
ylim(ax, [-23 23]); xlim(ax, [0 L.t(end)]); Shade_LQR(ax, L, C);
xlabel(ax, 't [s]'); ylabel(ax, '\tau [N m]');
title(ax, sprintf('(c) elbow torque (%.0f%% saturated)', sat));
Save_Figure(fig, 'SwingUp', 'SwingUp_Response');

%% ===================== Figure 2: SwingUp_Recovery =====================
% Report figure: the swing-up recovers by itself.
%   (a) caught at the top, knocked off by a 0.8 rad/s shoulder kick at 8 s,
%       swung up again and re-caught;
%   (b) phase portrait of the shoulder from an awkward start (-10, 20) deg.
%   Gains k = (20, 2, 3), c_sw = 5. RK4, 1 ms, |tau| <= 20 N m.
clearvars -except here C
[A3, B3] = Acrobot_Linearize(pi, 0);
[K3, S3] = lqr(A3, B3, eye(4), 0.03);
gains = [20 2 3]; csw = 5;
ctrl = @(x) Acrobot_Phase4_Controller(x, K3, S3, gains, csw);

Lk = Simulate_Closed_Loop([deg2rad([3; 0]); 0; 0], ctrl, 22, 1e-3, 2, [8 0.8]);
La = Simulate_Closed_Loop([deg2rad([-10; 20]); 0; 0], ctrl, 30, 1e-3, 2);
[~, Lk.on] = Acrobot_Phase4_Controller_Batch(Lk.X, [gains csw], K3, S3);
[~, La.on] = Acrobot_Phase4_Controller_Batch(La.X, [gains csw], K3, S3);
runs = {Lk, La}; nm = {'kick 0.8 rad/s at 8 s', 'from (-10, 20) deg'};
for i = 1:2
    L = runs{i}; e = rad2deg([Wrap_Angle(L.X(1, end) - pi), Wrap_Angle(L.X(2, end))]);
    fprintf('%-22s first catch %.2f s, final deviation (%.4f, %.4f) deg, saturated %.1f%%\n', nm{i}, ...
            L.t(find(L.on, 1)), e, 100*mean(abs(L.tau) >= 19.999));
end
fprintf('kick: re-caught at %.2f s\n', Lk.t(find(Lk.on & Lk.t > 8.05, 1)));

[fig, tl] = New_Figure(7.1, 2.5, 1, 2);
ax = nexttile(tl); hold(ax, 'on');
plot(ax, Lk.t, Break_Wraps(rad2deg(Wrap_Angle(Lk.X(1, :) - pi))), 'Color', C.navy);
plot(ax, Lk.t, Break_Wraps(rad2deg(Wrap_Angle(Lk.X(2, :)))), 'Color', C.amber);
ylim(ax, [-185 185]); xlim(ax, [0 Lk.t(end)]); xline(ax, 8, '--k');
text(ax, 8.3, 150, 'kick 0.8 rad/s', 'FontSize', 7);
yl = ylim(ax); on = [0, double(Lk.on), 0]; ed = find(diff(on));
for k = 1:2:numel(ed) - 1
    a = Lk.t(ed(k)); b = Lk.t(min(ed(k + 1), numel(Lk.t)));
    h = patch(ax, [a b b a], [yl(1) yl(1) yl(2) yl(2)], C.lqr, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    uistack(h, 'bottom');
end
set(ax, 'Layer', 'top');
xlabel(ax, 't [s]'); ylabel(ax, 'deviation from upright [deg]');
title(ax, '(a) knocked off, swings up again, re-caught'); legend(ax, {'q_1 - \pi', 'q_2'}, 'Location', 'southeast');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, Break_Wraps(rad2deg(Wrap_Angle(La.X(1, :) - pi))), La.X(3, :), '-', 'Color', [C.navy 0.55], 'LineWidth', 0.6);
plot(ax, rad2deg(Wrap_Angle(La.X(1, La.on) - pi)), La.X(3, La.on), '.', 'Color', C.teal, 'MarkerSize', 4);
xlim(ax, [-180 180]); xlabel(ax, 'q_1 - \pi [deg]'); ylabel(ax, 'dq_1/dt [rad/s]');
title(ax, '(b) phase portrait from (-10^\circ, 20^\circ) (teal: LQR)');
Save_Figure(fig, 'SwingUp', 'SwingUp_Recovery');

%% ---------------------------------------------------------------- local functions
function Shade_LQR(ax, L, C)
% Shade the intervals where the LQR is active (call after plotting).
    yl = ylim(ax); on = [0, double(L.on), 0]; ed = find(diff(on));
    for k = 1:2:numel(ed) - 1
        a = L.t(ed(k)); b = L.t(min(ed(k + 1), numel(L.t)));
        h = patch(ax, [a b b a], [yl(1) yl(1) yl(2) yl(2)], C.lqr, 'EdgeColor', 'none', 'HandleVisibility', 'off');
        uistack(h, 'bottom');
    end
    ylim(ax, yl); set(ax, 'Layer', 'top');
end
