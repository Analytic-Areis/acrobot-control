function [fig, tl] = New_Figure(w, h, rows, cols)
%NEW_FIGURE  New figure window of w x h inches (the size used in the report)
%   with a compact tiled layout. The window is shown on screen; successive
%   figures are cascaded so they do not hide each other.
    n = numel(findall(groot, 'Type', 'figure'));
    fig = figure('Units', 'inches', 'Position', [0.5 + 0.4*n, 0.5 + 0.3*n, w, h], 'Color', 'w');
    tl  = tiledlayout(fig, rows, cols, 'TileSpacing', 'compact', 'Padding', 'compact');
end
