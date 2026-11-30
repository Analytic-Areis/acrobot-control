function [tau, isLQR, V, u_swing] = Acrobot_Phase4_Controller_Batch(X, P, K, S)
%ACROBOT_PHASE4_CONTROLLER_BATCH  Hybrid swing-up -> LQR for many states at once.
%   Same law as Acrobot_Phase4_Controller, evaluated for every column of X.
%   X        4 x N states [q1; q2; dq1; dq2] (absolute angles, q1 from straight down)
%   P        [k1; k2; k3; c_switch], 4 x 1 (same for all) or 4 x N (one per column)
%   K, S     LQR gain and Riccati matrix at the upright E3
%   tau      saturated torque (1 x N); isLQR: catch active; V = x~' S x~;
%   u_swing  unsaturated swing-up torque (used for the saturation study)
    if size(P, 1) == 1, P = P.'; end
    q1 = X(1, :); q2 = X(2, :); d1 = X(3, :); d2 = X(4, :);
    c2 = cos(q2); s2 = sin(q2);
    m11 = 2.663 + 2*c2;  m12 = 1.33 + c2;  m22 = 1.33;
    E  = 0.5*(m11.*d1.^2 + 2*m12.*d1.*d2 + m22.*d2.^2) - 14.715*cos(q1) - 9.81*cos(q1 + q2);
    h1 = -s2.*(2*d1.*d2 + d2.^2) + 9.81*(1.5*sin(q1) + sin(q1 + q2));
    h2 = s2.*d1.^2 + 9.81*sin(q1 + q2);
    wr = @(a) mod(a + pi, 2*pi) - pi;
    v  = -P(1, :).*wr(q2) - P(2, :).*d2 + P(3, :).*d1.*(E - 24.525);
    u_swing = (m22 - m12.^2./m11).*v + h2 - m12.*h1./m11;
    e  = [wr(q1 - pi); wr(q2); d1; d2];
    V  = sum(e.*(S*e), 1);
    isLQR = V < P(4, :);
    tau = u_swing;
    tau(isLQR) = -K*e(:, isLQR);
    tau = max(min(tau, 20), -20);
end
