function Save_Figure(fig, group, name)
%SAVE_FIGURE  Write a report figure as vector PDF (for LaTeX) and PNG (preview)
%   into <repo>/Plots/Plots_Matlab/<group>/<name>.{pdf,png}.
%   group: 'Modelling', 'Stability', 'Control' or 'SwingUp'.
    here = fileparts(mfilename('fullpath'));
    out  = fullfile(here, '..', '..', 'Plots', 'Plots_Matlab', group);
    if ~exist(out, 'dir'), mkdir(out); end
    set(findall(fig, 'Type', 'axes'), 'XMinorGrid', 'off', 'YMinorGrid', 'off');
    exportgraphics(fig, fullfile(out, [name '.pdf']), 'ContentType', 'vector');
    exportgraphics(fig, fullfile(out, [name '.png']), 'Resolution', 200);
    close(fig);
    fprintf('  saved Plots/Plots_Matlab/%s/%s\n', group, name);
end
