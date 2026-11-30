function dX = Acrobot_Dynamics_Batch(X, tau)
%ACROBOT_DYNAMICS_BATCH  Nonlinear acrobot dynamics for many states at once.
%   X   : 4 x N states [q1; q2; dq1; dq2] (q1 from straight down, q2 relative)
%   tau : 1 x N (or scalar) elbow torque, already saturated by the caller
%   M(q) ddq + C(q,dq) dq = tau_g(q) + [0; 1] tau   (handout model)
    q1 = X(1, :); q2 = X(2, :); d1 = X(3, :); d2 = X(4, :);
    c2 = cos(q2); s2 = sin(q2);
    m11 = 2.663 + 2*c2;  m12 = 1.33 + c2;  m22 = 1.33;
    s1 = sin(q1); s12 = sin(q1 + q2);
    % right-hand side tau_g + B tau - C dq
    r1 = -9.81*(1.5*s1 + s12) + s2.*(2*d1.*d2 + d2.^2);
    r2 = -9.81*s12 + tau - s2.*d1.^2;
    dt = m11*m22 - m12.^2;
    a1 = ( m22.*r1 - m12.*r2) ./ dt;
    a2 = (-m12.*r1 + m11.*r2) ./ dt;
    dX = [d1; d2; a1; a2];
end
