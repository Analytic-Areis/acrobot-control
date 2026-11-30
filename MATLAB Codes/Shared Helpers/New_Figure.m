function [fig, tl] = New_Figure(w, h, rows, cols)
%NEW_FIGURE  New invisible figure of w x h inches with a compact tiled layout.
    fig = figure('Units', 'inches', 'Position', [1 1 w h], 'Visible', 'off', 'Color', 'w');
    tl  = tiledlayout(fig, rows, cols, 'TileSpacing', 'compact', 'Padding', 'compact');
end
