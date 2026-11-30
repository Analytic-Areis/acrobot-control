function y = Break_Wraps(y)
%BREAK_WRAPS  Put NaN where a wrapped angle (deg) jumps by more than 180 deg,
%   so a plotted line is not drawn across the +-180 deg seam.
    y = y(:).';
    y([false, abs(diff(y)) > 180]) = NaN;
end
