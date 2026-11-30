%% ACROBOT_STABILITY_ANALYSIS  Stability of the four equilibria (Section 4 of the report).
%   Makes these report figures (vector PDF + PNG) in Plots/Plots_Matlab/Stability/:
%     1. Stability_Chart
%     2. OpenLoop_Trajectories
%     3. Growth_and_Spectrum
%   and prints every number the report quotes from them. Runtime about 30 s.
%
%   The figures open on screen and are also saved. Run in MATLAB from this folder:   Acrobot_Stability_Analysis
%   or from a terminal at the repo root (opens MATLAB with the figures):
%     matlab -r "run('$PWD/MATLAB Codes/Stability (Phase 2)/Acrobot_Stability_Analysis.m')"

clear; here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'Shared Helpers'));
C = Plot_Style();

%% ===================== Figure 1: Stability_Chart =====================
% Report figure: why each equilibrium is (un)stable.
%   (a) the four equilibria in the (tr P, det P) plane, where the signs of
%       lambda = s^2 = eig(P) decide the poles;
%   (b) eigenvalues of the Hessian of U: each downhill direction = one RHP pole.
eqs   = [0 0; 0 pi; pi 0; pi pi];
names = {'E_1 down-down', 'E_2 down-up', 'E_3 up-up', 'E_4 up-down'};
opts  = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);

%% Stability chart: (tr P, det P) plane and the Hessian of U
[fig, tl] = New_Figure(7.0, 2.75, 1, 2);
ax = nexttile(tl); hold(ax, 'on');
tr = linspace(-60, 60, 400);
fill(ax, [-60 60 60 -60], [-300 -300 0 0], C.rhp, 'EdgeColor', 'none');                 % det P < 0
fill(ax, [0 60 60 0], [0 0 300 300], [0.98 0.84 0.84], 'EdgeColor', 'none');             % tr P > 0
trn = tr(tr <= 0); pb = min(trn.^2/4, 300);
fill(ax, [trn, 0], [pb, 300], [0.98 0.84 0.84], 'EdgeColor', 'none');                    % complex lambda
fill(ax, [trn, fliplr(trn)], [zeros(size(trn)), fliplr(pb)], C.ok, 'EdgeColor', 'none'); % all on jw-axis
plot(ax, tr, min(tr.^2/4, 300), '--', 'Color', C.grey, 'LineWidth', 0.8);
xline(ax, 0, '-', 'Color', [0.3 0.3 0.3], 'LineWidth', 0.6); yline(ax, 0, '-', 'Color', [0.3 0.3 0.3], 'LineWidth', 0.6);
text(ax, -57, 60, {'all poles on j\omega:', 'marginal'}, 'Color', C.teal, 'FontSize', 7);
text(ax, 14, 250, {'2 RHP poles'}, 'Color', C.crimson, 'FontSize', 7);
text(ax, -18, -250, '1 RHP pole + 1 j\omega pair', 'Color', C.crimson, 'FontSize', 7);
text(ax, -36, 285, 'det P = (tr P)^2/4', 'Color', C.grey, 'FontSize', 6.5);
mk = {'o', 'd', '^', 's'};
for k = 1:4
    [~, ~, P] = Acrobot_Linearize(eqs(k, 1), eqs(k, 2));
    plot(ax, trace(P), det(P), mk{k}, 'MarkerSize', 7, 'MarkerFaceColor', C.navy, 'MarkerEdgeColor', 'w');
    text(ax, trace(P) + 3, det(P) + ternary(det(P) > 0, -22, 22), strtok(names{k}), 'FontSize', 7.5, 'FontWeight', 'bold');
    p = eig(Acrobot_Linearize(eqs(k, 1), eqs(k, 2)));
    fprintf('%s: tr P = %.2f, det P = %.2f, eig(A) = %s\n', names{k}, trace(P), det(P), num2str(p.', '%8.4f '));
end
axis(ax, [-60 60 -300 300]); set(ax, 'Layer', 'top');
xlabel(ax, 'tr P'); ylabel(ax, 'det P');
title(ax, '(a) where each equilibrium sits (\lambda = s^2 = eig P)');

ax = nexttile(tl); hold(ax, 'on');
H = zeros(4, 2);
for k = 1:4
    [~, ~, P] = Acrobot_Linearize(eqs(k, 1), eqs(k, 2));
    c2 = cos(eqs(k, 2)); M = [2.663 + 2*c2, 1.33 + c2; 1.33 + c2, 1.33];
    H(k, :) = sort(eig(-M*P)).';                    % Hessian of U = -K = -M P
end
bh = bar(ax, H, 0.8, 'FaceColor', 'flat', 'EdgeColor', 'none');
for s = 1:2
    bh(s).CData = repmat(C.teal, 4, 1);
    bh(s).CData(H(:, s) < 0, :) = repmat(C.crimson, sum(H(:, s) < 0), 1);
end
for k = 1:4
    text(ax, k, 36, sprintf('%d RHP', sum(H(k, :) < 0)), 'HorizontalAlignment', 'center', ...
         'FontWeight', 'bold', 'FontSize', 7.5, 'Color', ternary(any(H(k, :) < 0), C.crimson, C.teal));
end
yline(ax, 0, 'k-', 'LineWidth', 0.6);
set(ax, 'XTick', 1:4, 'XTickLabel', {'E_1', 'E_2', 'E_3', 'E_4'}); ylim(ax, [-35 42]);
ylabel(ax, 'eigenvalues of \nabla^2U(q^*) [N m/rad]');
title(ax, '(b) downhill directions of U = RHP poles');
fprintf('Hessian eigenvalues of U: %s\n', mat2str(round(H, 2)));
Save_Figure(fig, 'Stability', 'Stability_Chart');

%% ===================== Figure 2: OpenLoop_Trajectories =====================
% Report figure: free response (tau = 0) near
%   each equilibrium in the configuration plane (dq1, dq2), nonlinear (ode45)
%   vs linear model, with the unstable eigenvector of P at E2, E3, E4.
clearvars -except here C
eqs   = [0 0; 0 pi; pi 0; pi pi];
names = {'E_1 down-down', 'E_2 down-up', 'E_3 up-up', 'E_4 up-down'};
opts  = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);

%% Free response in the configuration plane (tau = 0): nonlinear vs linear
d0 = [10 -10; 2 0; 1 0; 2 0];         % initial offsets [deg]
Tk = [8 2.5 1.2 2.0];
verdict = {'bounded', 'escapes', 'escapes', 'escapes'};
[fig, tl] = New_Figure(7.0, 2.35, 1, 4);
for k = 1:4
    qs = eqs(k, :); xs = [qs.'; 0; 0];
    dx0 = [deg2rad(d0(k, :)).'; 0; 0];
    [A, ~, P] = Acrobot_Linearize(qs(1), qs(2));
    t = linspace(0, Tk(k), 2001);
    [~, xn] = ode45(@(t, x) Acrobot_Dynamics_Batch(x, 0), t, xs + dx0, opts);
    dn = rad2deg(Wrap_Angle(xn(:, 1:2).' - qs.'));
    dl = zeros(2, numel(t));
    for i = 1:numel(t), v = expm(A*t(i))*dx0; dl(:, i) = rad2deg(v(1:2)); end
    lim = 15; if k > 1, lim = 60; end
    cut = find(max(abs(dn)) > lim, 1); if isempty(cut), cut = numel(t); end
    cutl = find(max(abs(dl)) > lim, 1); if isempty(cutl), cutl = numel(t); end
    ax = nexttile(tl); hold(ax, 'on');
    if k > 1
        [V, Dg] = eig(P); [~, iu] = max(real(diag(Dg))); v = real(V(:, iu)); v = v/norm(v);
        plot(ax, 2*lim*[-v(1) v(1)], 2*lim*[-v(2) v(2)], '-', 'Color', [C.crimson 0.35], 'LineWidth', 5);
        fprintf('%s: unstable direction dq2/dq1 = %.3f\n', names{k}, v(2)/v(1));
    end
    plot(ax, dl(1, 1:cutl), dl(2, 1:cutl), '--', 'Color', 'k', 'LineWidth', 0.8);
    plot(ax, dn(1, 1:cut), dn(2, 1:cut), '-', 'Color', C.navy, 'LineWidth', 1.3);
    plot(ax, d0(k, 1), d0(k, 2), 'o', 'MarkerFaceColor', C.amber, 'MarkerEdgeColor', 'k', 'MarkerSize', 5);
    axis(ax, 'equal'); axis(ax, lim*[-1 1 -1 1]);
    xlabel(ax, '\deltaq_1 [deg]'); if k == 1, ylabel(ax, '\deltaq_2 [deg]'); end
    title(ax, sprintf('(%s) %s: %s', 'a' + k - 1, strtok(names{k}), verdict{k}));
    if k == 1
        plot(ax, nan, nan, '-', 'Color', [C.crimson 0.35], 'LineWidth', 5);
        lg = legend(ax, {'linear model', 'nonlinear', 'start', 'unstable eigen-direction'}, 'NumColumns', 4);
        lg.Layout.Tile = 'north';
    end
end
Save_Figure(fig, 'Stability', 'OpenLoop_Trajectories');

%% ===================== Figure 3: Growth_and_Spectrum =====================
% Report figure: simulation evidence for the poles.
%   (a) growth of a tiny offset at E2, E3, E4 vs the largest RHP pole;
%   (b) spectrum of a 60 s swing at E1 vs the poles +-j2.24, +-j6.10.
%   Prints the numbers of the table "Linear predictions vs nonlinear simulation".
clearvars -except here C
eqs   = [0 0; 0 pi; pi 0; pi pi];
names = {'E_1 down-down', 'E_2 down-up', 'E_3 up-up', 'E_4 up-down'};
opts  = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);

%% Growth rate of a tiny offset (E2, E3, E4) and the E1 spectrum
start = [0 0; 0.05 0; 0.01 0; 0.05 0];    % [deg]
Tg    = [0 4 2.5 4];
cols  = {[], C.teal, C.crimson, C.violet};
[fig, tl] = New_Figure(7.0, 2.5, 1, 2);
ax = nexttile(tl); hold(ax, 'on');
leg = {};
for k = 2:4
    qs = eqs(k, :); xs = [qs.'; 0; 0];
    A = Acrobot_Linearize(qs(1), qs(2)); pmax = max(real(eig(A)));
    t = 0:0.005:Tg(k);
    [~, xn] = ode45(@(t, x) Acrobot_Dynamics_Batch(x, 0), t, xs + [deg2rad(start(k, :)).'; 0; 0], opts);
    d = rad2deg(Wrap_Angle(xn(:, 1:2).' - qs.'));
    m = hypot(d(1, :), d(2, :));
    i0 = find(m > 0.2, 1); i1 = find(m > 15, 1);
    c = polyfit(t(i0:i1-1), log(m(i0:i1-1)), 1);
    t30 = t(find(m > 30, 1));
    fprintf('%s: growth fit %.3f 1/s vs pole %.4f (error %.2f%%), from %.2f deg to 30 deg in %.2f s\n', ...
            names{k}, c(1), pmax, 100*abs(c(1) - pmax)/pmax, start(k, 1), t30);
    semilogy(ax, t, m, '-', 'Color', cols{k});
    leg{end+1} = sprintf('%s: fit %.2f vs pole %.2f 1/s', strtok(names{k}), c(1), pmax); %#ok<SAGROW>
    tt = linspace(t(i0), t(i0) + log(150/0.2)/pmax, 20);
    semilogy(ax, tt, 0.2*exp(pmax*(tt - tt(1))), ':', 'Color', 'k', 'LineWidth', 0.9, 'HandleVisibility', 'off');
end
set(ax, 'YScale', 'log'); ylim(ax, [5e-3 300]); xlim(ax, [0 4]);
xlabel(ax, 't [s]'); ylabel(ax, '|\deltaq| [deg]');
title(ax, '(a) growth of a tiny offset (dotted: e^{p_{max}t})');
legend(ax, leg, 'Location', 'southeast');

% E1: 60 s swing from (10, -10) deg, spectrum of q1
t = 0:0.005:60;
[~, xn] = ode45(@(t, x) Acrobot_Dynamics_Batch(x, 0), t, [deg2rad([10; -10]); 0; 0], opts);
y = rad2deg(xn(:, 1)); y = y - mean(y);
nfft = 2^18;
Y = abs(fft(y .* hann(numel(y)), nfft)); Y = Y(1:nfft/2 + 1);
w = 2*pi*(0:nfft/2)/(nfft*0.005);
pk = zeros(1, 2); band = [1.5 4; 4.5 8];
for b = 1:2
    s = w > band(b, 1) & w < band(b, 2);
    ws = w(s); [~, im] = max(Y(s)); pk(b) = ws(im);
end
E = Acrobot_Energy(xn.');
fprintf('E1: spectrum peaks %.3f, %.3f rad/s (poles 2.2400, 6.1011); max |q1| %.2f deg; energy drift %.1e J over 60 s\n', ...
        pk, max(abs(rad2deg(xn(:, 1)))), max(abs(E - E(1))));
ax = nexttile(tl); hold(ax, 'on');
plot(ax, w, Y/max(Y), '-', 'Color', C.navy);
xline(ax, 2.2400, ':k', 'LineWidth', 1); xline(ax, 6.1011, ':k', 'LineWidth', 1);
xlim(ax, [0 9]); xlabel(ax, '\omega [rad/s]'); ylabel(ax, '|F\{\deltaq_1\}| (normalised)');
title(ax, '(b) E_1, 60 s: spectrum peaks at the poles \pmj2.24, \pmj6.10');
Save_Figure(fig, 'Stability', 'Growth_and_Spectrum');

%% ---------------------------------------------------------------- local functions
function out = ternary(c, a, b)
    if c, out = a; else, out = b; end
end
