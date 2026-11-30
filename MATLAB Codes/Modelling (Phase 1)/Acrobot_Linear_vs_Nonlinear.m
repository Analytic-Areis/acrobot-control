%% ACROBOT_LINEAR_VS_NONLINEAR  Report figure: how good is the linear model?
%   (a, b) free response (tau = 0) near E1 and E3, nonlinear model (ode45)
%          vs linear model (expm);
%   (c)    error of the linear model near E1 against the size of the offset.
%   Also prints the energy-conservation check of Section 3.
%   Output: Plots/Plots_Matlab/Modelling/Linear_vs_Nonlinear.{pdf,png}
%   Runtime about 10 s.
%
%   The figures open on screen and are also saved. Run in MATLAB from this folder:   Acrobot_Linear_vs_Nonlinear
%   or from a terminal at the repo root (opens MATLAB with the figures):
%     matlab -r "run('$PWD/MATLAB Codes/Modelling (Phase 1)/Acrobot_Linear_vs_Nonlinear.m')"

clear; here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'Shared Helpers'));
C = Plot_Style();
opts = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);
f0 = @(t, x) Acrobot_Dynamics_Batch(x, 0);

%% (a, b) Nonlinear vs linear free response near E1 and E3
cases = struct('qs', {[0 0], [pi 0]}, 'dx0', {[0.1; -0.1; 0; 0], [1e-3; 0; 0; 0]}, ...
               'T', {8, 1.2}, 'name', {'E1', 'E3'}, ...
               'ttl', {'(a) E_1, \deltaq(0) = (0.1, -0.1) rad', '(b) E_3, \deltaq_1(0) = 10^{-3} rad'});
[fig, tl] = New_Figure(7.0, 2.45, 1, 3);
for k = 1:2
    c  = cases(k);
    xs = [c.qs.'; 0; 0];
    A  = Acrobot_Linearize(c.qs(1), c.qs(2));
    t  = linspace(0, c.T, 1201);
    [~, xn] = ode45(f0, t, xs + c.dx0, opts);
    dxn = xn.' - xs;
    dxl = zeros(4, numel(t));
    for i = 1:numel(t), dxl(:, i) = expm(A*t(i))*c.dx0; end
    err = rad2deg(max(abs(dxn(1:2, :) - dxl(1:2, :)), [], 2));
    fprintf('linear vs nonlinear near %s: max error %.2f deg (q1), %.2f deg (q2) over %.1f s\n', ...
            c.name, err(1), err(2), c.T);
    ax = nexttile(tl); hold(ax, 'on');
    plot(ax, t, rad2deg(dxn(1, :)), '-', 'Color', C.navy, 'LineWidth', 1.6);
    plot(ax, t, rad2deg(dxn(2, :)), '-', 'Color', C.amber, 'LineWidth', 1.6);
    plot(ax, t, rad2deg(dxl(1, :)), '--', 'Color', 'k', 'LineWidth', 0.7);
    plot(ax, t, rad2deg(dxl(2, :)), '--', 'Color', 'k', 'LineWidth', 0.7);
    xlim(ax, [0 c.T]); xlabel(ax, 't [s]');
    if k == 1, ylabel(ax, 'deviation [deg]'); else, ylim(ax, [-15 15]); end
    title(ax, c.ttl);
    if k == 1
        lg = legend(ax, {'\deltaq_1 nonlinear', '\deltaq_2 nonlinear', 'linear model'}, 'NumColumns', 3);
        lg.Layout.Tile = 'north';
    end
end

%% (c) Validity of the linear model near E1: error vs size of the offset
amp = [1 2 5 10 15 20 25 30 40 50 60];
rel = zeros(2, numel(amp));
A1 = Acrobot_Linearize(0, 0); t = linspace(0, 8, 801);
for a = 1:numel(amp)
    dx0 = [deg2rad(amp(a)); 0; 0; 0];
    [~, xn] = ode45(f0, t, dx0, opts);
    dxl = zeros(4, numel(t));
    for i = 1:numel(t), dxl(:, i) = expm(A1*t(i))*dx0; end
    e = max(abs(xn(:, 1:2).' - dxl(1:2, :)), [], 2);
    rel(:, a) = 100*e/max(abs(xn(:, 1)));
end
fprintf('E1 validity sweep (start (a, 0), 8 s): relative error q1 [%%] = %s\n', num2str(rel(1, :), '%.1f '));
ax = nexttile(tl); hold(ax, 'on');
fill(ax, [0 20 20 0], [0.05 0.05 300 300], C.lqr, 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(ax, amp, rel(1, :), 'o-', 'Color', C.navy, 'MarkerFaceColor', C.navy, 'MarkerSize', 3.5);
plot(ax, amp, rel(2, :), 's-', 'Color', C.amber, 'MarkerFaceColor', C.amber, 'MarkerSize', 3.5);
set(ax, 'YScale', 'log'); ylim(ax, [0.05 300]); xlim(ax, [0 60]);
text(ax, 1.5, 120, 'linear model usable', 'Color', C.teal, 'FontSize', 7);
xlabel(ax, '\deltaq_1(0) [deg]  (E_1, 8 s)'); ylabel(ax, 'max error / amplitude [%]');
title(ax, '(c) error of the linear model');
legend(ax, {'q_1', 'q_2'}, 'Location', 'southeast');
Save_Figure(fig, 'Modelling', 'Linear_vs_Nonlinear');

%% Energy conservation with tau = 0 (ode45, 60 s, from (10, -10) deg near E1)
[~, xe] = ode45(f0, linspace(0, 60, 6001), [deg2rad(10); deg2rad(-10); 0; 0], opts);
E = Acrobot_Energy(xe.');
fprintf('energy drift (ode45, tau = 0, 60 s): %.1e J\n', max(abs(E - E(1))));
