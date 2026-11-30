function [ok, g] = ROA_Map(qs, K, lim, n, T)
%ROA_MAP  Region of attraction of tau = sat(-K x~) about qs: which initial
%   offsets (dq1, dq2) in [-lim, lim]^2 deg (n x n grid, at rest) are recovered
%   after T seconds. ok(i, j) refers to dq2 = g(i), dq1 = g(j).
    g = linspace(-lim, lim, n);
    [G1, G2] = meshgrid(deg2rad(g), deg2rad(g));
    X0 = [qs(1) + G1(:).'; qs(2) + G2(:).'; zeros(2, numel(G1))];
    ok = reshape(Is_Converged(qs, Simulate_Batch(qs, K, X0, T)), n, n);
end
