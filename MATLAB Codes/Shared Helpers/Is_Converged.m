function ok = Is_Converged(qs, X)
%IS_CONVERGED  True for each column of X that ends within 1 deg and
%   0.05 rad/s of the equilibrium qs (the "recovered" test of the report).
    e = [Wrap_Angle(X(1, :) - qs(1)); Wrap_Angle(X(2, :) - qs(2))];
    ok = max(abs(e), [], 1) < deg2rad(1) & max(abs(X(3:4, :)), [], 1) < 0.05;
end
