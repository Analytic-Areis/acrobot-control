function cm = Heat_Colormap(C, n)
%HEAT_COLORMAP  Sequential colour map: pale cream -> amber -> crimson -> deep wine.
    if nargin < 2, n = 256; end
    k = [1.00 0.98 0.90; C.amber; C.crimson; 0.30 0.04 0.14];
    cm = interp1(linspace(0, 1, size(k, 1)), k, linspace(0, 1, n));
end
