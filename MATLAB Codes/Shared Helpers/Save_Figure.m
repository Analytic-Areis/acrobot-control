function Save_Figure(fig, group, name)
%SAVE_FIGURE  Show a report figure on screen and also write it as vector PDF
%   (for LaTeX) and PNG into <repo>/Plots/Plots_Matlab/<group>/<name>.{pdf,png}.
%   The figure window stays open.
%   group: 'Modelling', 'Stability', 'Control' or 'SwingUp'.
    here = fileparts(mfilename('fullpath'));
    out  = fullfile(here, '..', '..', 'Plots', 'Plots_Matlab', group);
    if ~exist(out, 'dir'), mkdir(out); end
    set(findall(fig, 'Type', 'axes'), 'XMinorGrid', 'off', 'YMinorGrid', 'off');
    exportgraphics(fig, fullfile(out, [name '.pdf']), 'ContentType', 'vector');
    exportgraphics(fig, fullfile(out, [name '.png']), 'Resolution', 200);
    drawnow;
    fprintf('  saved Plots/Plots_Matlab/%s/%s\n', group, name);
end
