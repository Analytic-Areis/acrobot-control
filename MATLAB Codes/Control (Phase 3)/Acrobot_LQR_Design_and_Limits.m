%% ACROBOT_LQR_DESIGN_AND_LIMITS  LQR weight choice and how far each controller still works (Section 5).
%   Makes these report figures (vector PDF + PNG) in Plots/Plots_Matlab/Control/:
%     1. LQR_Weight_Selection
%     2. Region_of_Attraction
%   and prints every number the report quotes from them. Runtime about 3 minutes.
%
%   The figures open on screen and are also saved. Run in MATLAB from this folder:   Acrobot_LQR_Design_and_Limits
%   or from a terminal at the repo root (opens MATLAB with the figures):
%     matlab -r "run('$PWD/MATLAB Codes/Control (Phase 3)/Acrobot_LQR_Design_and_Limits.m')"

clear; here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'Shared Helpers'));
C = Plot_Style();

%% ===================== Figure 1: LQR_Weight_Selection =====================
% Report figure: choosing the LQR weight R (Q = I).
%   For 13 values of R at E2, E3 and E4: (a) share of a grid of initial offsets
%   (at rest) that the saturated nonlinear loop recovers, (b) speed of the
%   fastest closed-loop pole. Stars mark the chosen R (0.03 at E3, 0.1 at E2/E4).
%   Grids: vectorised RK4, 2 ms, 41 x 41 offsets, 10 s.
eqs = [0 0; 0 pi; pi 0; pi pi];
Rchosen = [NaN 0.1 0.03 0.1];
lim = [NaN 180 60 180];
Rs = logspace(-3, 0, 13);

area = zeros(4, numel(Rs)); fast = zeros(4, numel(Rs));
for eq = [3 2 4]
    [A, B] = Acrobot_Linearize(eqs(eq, 1), eqs(eq, 2));
    for r = 1:numel(Rs)
        K = lqr(A, B, eye(4), Rs(r));
        ok = ROA_Map(eqs(eq, :), K, lim(eq), 41, 10);
        area(eq, r) = mean(ok(:));
        fast(eq, r) = -min(real(eig(A - B*K)));
    end
    fprintf('E%d: recovered %% = %s\n    fastest pole = %s\n', eq, ...
            num2str(100*area(eq, :), '%.1f '), num2str(fast(eq, :), '%.1f '));
end

cl = {[], C.teal, C.crimson, C.violet};
[fig, tl] = New_Figure(7.0, 2.5, 1, 2);
ax1 = nexttile(tl); hold(ax1, 'on'); ax2 = nexttile(tl); hold(ax2, 'on');
for eq = [3 2 4]
    [~, ic] = min(abs(Rs - Rchosen(eq)));
    plot(ax1, Rs, 100*area(eq, :), '-o', 'Color', cl{eq}, 'MarkerFaceColor', cl{eq}, 'MarkerSize', 3, ...
         'DisplayName', sprintf('E_%d (\\pm%d^\\circ grid)', eq, lim(eq)));
    plot(ax1, Rs(ic), 100*area(eq, ic), 'p', 'MarkerSize', 11, 'MarkerFaceColor', 'w', ...
         'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
    plot(ax2, Rs, fast(eq, :), '-o', 'Color', cl{eq}, 'MarkerFaceColor', cl{eq}, 'MarkerSize', 3, ...
         'DisplayName', sprintf('E_%d', eq));
    plot(ax2, Rs(ic), fast(eq, ic), 'p', 'MarkerSize', 11, 'MarkerFaceColor', 'w', ...
         'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
end
set(ax1, 'XScale', 'log'); set(ax2, 'XScale', 'log', 'YScale', 'log');
ylim(ax1, [0 105]);
xlabel(ax1, 'R  (Q = I)'); ylabel(ax1, 'starts recovered [% of grid]');
title(ax1, '(a) region of attraction vs R (stars: chosen)'); legend(ax1, 'Location', 'west');
xlabel(ax2, 'R  (Q = I)'); ylabel(ax2, 'fastest pole |min Re \lambda| [1/s]');
title(ax2, '(b) price: speed of the fastest pole'); legend(ax2, 'Location', 'northeast');
Save_Figure(fig, 'Control', 'LQR_Weight_Selection');

%% ===================== Figure 2: Region_of_Attraction =====================
% Report figure: which starts each controller recovers.
%   Region-of-attraction maps (offsets at rest) for the E3 LQR, E3 pole
%   placement, E2 LQR and E4 LQR, with the guaranteed (never-saturating)
%   ellipse and the centre-of-mass line. Prints every number of the table
%   "How far from the equilibrium each controller still works" (also E1 PD).
%   Grids: vectorised RK4, 2 ms; 10 s (30 s for E1).
clearvars -except here C
D = Acrobot_Phase3_Design();       % 1 E3 LQR, 2 E3 place, 3 E2 LQR, 4 E4 LQR, 5 E1 PD
lim = [40 40 180 180 180];  n = [81 81 73 73 73];  T = [10 10 10 10 30];

maps = cell(1, 5);
for k = 1:5
    d = D(k);
    [ok, g] = ROA_Map(d.qs, d.K, lim(k), n(k), T(k));
    maps{k} = struct('ok', ok, 'g', g);
    c0 = ceil(n(k)/2);
    fprintf('%-18s recovered %.1f%% of +-%d deg; alone q1 %.0f deg, q2 %.0f deg; along CoM line %.1f deg\n', ...
            d.name, 100*mean(ok(:)), lim(k), reach(ok(c0, :), g), reach(ok(:, c0).', g), com_reach(d.eq, ok, g));
    if ~isempty(d.S)
        fprintf('                   guaranteed ellipse c = %.4f -> %.2f deg (q1), %.2f deg (q2)\n', d.c, ...
                rad2deg(sqrt(d.c/d.S(1, 1))), rad2deg(sqrt(d.c/d.S(2, 2))));
    end
    w = linspace(-8, 8, 321);                         % shoulder-rate kick from rest at q*
    X0 = [repmat(d.qs.', 1, 321); w; zeros(1, 321)];
    okw = Is_Converged(d.qs, Simulate_Batch(d.qs, d.K, X0, T(k)));
    fprintf('                   largest shoulder kick recovered: %.2f rad/s\n', reach(okw, w));
end

% Look of this figure: green = recovered, pink = lost, blue = guaranteed ellipse,
% black dashed = centre of mass over the pivot; serif (LaTeX) text, boxed axes.
green = [0.733 0.969 0.816]; pink = [0.996 0.886 0.886]; blue = [0.114 0.306 0.847];
ttl = {'(a) $E_3$, LQR', '(b) $E_3$, pole placement', '(c) $E_2$, LQR', '(d) $E_4$, LQR'};
[fig, tl] = New_Figure(7.2, 2.25, 1, 4);
for k = 1:4
    d = D(k); g = maps{k}.g; ok = maps{k}.ok;
    ax = nexttile(tl); hold(ax, 'on');
    Draw_Map(ax, g, ok, pink, green);
    xs = linspace(-g(end), g(end), 50);
    hc = plot(ax, xs, com_line(d.eq, xs), 'k--', 'LineWidth', 0.7);
    if ~isempty(d.S)
        [aa, bb] = meshgrid(deg2rad(g), deg2rad(g));
        V = d.S(1, 1)*aa.^2 + 2*d.S(1, 2)*aa.*bb + d.S(2, 2)*bb.^2;
        contour(ax, g, g, V, [d.c d.c], 'Color', blue, 'LineWidth', 1.2);
    end
    axis(ax, 'square'); xlim(ax, g([1 end])); ylim(ax, g([1 end]));
    if g(end) > 100, tk = [-100 0 100]; else, tk = -40:20:40; end
    set(ax, 'XTick', tk, 'YTick', tk, 'Layer', 'top', 'XGrid', 'off', 'YGrid', 'off', 'Box', 'on', ...
            'TickDir', 'in', 'TickLabelInterpreter', 'latex', 'FontSize', 8.5, 'LineWidth', 0.8, ...
            'XTickLabelRotation', 0);
    pct = round(100*mean(ok(:)), 1); r = round(pct);          % whole percent, ties to even (20.5 -> 20)
    if abs(pct - floor(pct) - 0.5) < 1e-9 && mod(floor(pct), 2) == 0, r = floor(pct); end
    title(ax, sprintf('%s: %d\\%%', ttl{k}, r), 'Interpreter', 'latex', 'FontSize', 9.5);
    xlabel(ax, '$\tilde q_1(0)$ [deg]', 'Interpreter', 'latex');
    if k == 1
        ylabel(ax, '$\tilde q_2(0)$ [deg]', 'Interpreter', 'latex');
        legend(ax, hc, {'CoM over pivot'}, 'Interpreter', 'latex', 'Location', 'northeast', ...
               'Box', 'on', 'FontSize', 6.5);
    end
end
Save_Figure(fig, 'Control', 'Region_of_Attraction');

%% ---------------------------------------------------------------- local functions
function r = reach(v, g)
% Largest symmetric offset from the centre of g that is recovered on both sides.
    c = ceil(numel(g)/2); r = 0; l = 0;
    for k = c:numel(v), if ~v(k), break; end, r = g(k); end
    for k = c:-1:1,     if ~v(k), break; end, l = -g(k); end
    r = min(r, l);
end

function y = com_line(eq, x)
% Offsets that keep the total centre of mass over (or under) the pivot (linearised).
    if eq == 1 || eq == 3, y = -2.5*x; else, y = 0.5*x; end
end

function best = com_reach(eq, ok, g)
% How far along the centre-of-mass line starts are still recovered.
    best = 0;
    for s = linspace(0, g(end), 400)
        a = s; b = com_line(eq, s);
        if abs(b) > g(end), break; end
        [~, ia] = min(abs(g - a)); [~, ib] = min(abs(g - b));
        [~, ja] = min(abs(g + a)); [~, jb] = min(abs(g + b));
        if ok(ib, ia) && ok(jb, ja), best = hypot(a, b); else, break; end
    end
end

function Draw_Map(ax, g, ok, bg, fg)
% Recovered cells as one vector patch (fg) on a bg background. Each cell is
% drawn 2% oversize so neighbouring cells overlap and no hairline seams show.
    h = (g(2) - g(1))/2*1.02;
    [J, I] = meshgrid(g, g);
    x = J(ok); y = I(ok); n = numel(x);
    V = [x - h, y - h; x + h, y - h; x + h, y + h; x - h, y + h];
    F = (1:n).' + [0 n 2*n 3*n];
    patch(ax, [g(1) g(end) g(end) g(1)] + [-h h h -h], [g(1) g(1) g(end) g(end)] + [-h -h h h], bg, ...
          'EdgeColor', 'none', 'HandleVisibility', 'off');
    patch(ax, 'Faces', F, 'Vertices', V, 'FaceColor', fg, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
