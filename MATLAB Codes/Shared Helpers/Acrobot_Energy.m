function E = Acrobot_Energy(X)
%ACROBOT_ENERGY  Total energy T + U of the acrobot for states X (4 x N) [J].
    q1 = X(1, :); q2 = X(2, :); d1 = X(3, :); d2 = X(4, :);
    c2 = cos(q2);
    m11 = 2.663 + 2*c2;  m12 = 1.33 + c2;  m22 = 1.33;
    E = 0.5*(m11.*d1.^2 + 2*m12.*d1.*d2 + m22.*d2.^2) ...
        - 14.715*cos(q1) - 9.81*cos(q1 + q2);
end
