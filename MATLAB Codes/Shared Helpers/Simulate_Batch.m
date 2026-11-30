function X = Simulate_Batch(qs, K, X, T)
%SIMULATE_BATCH  Closed loop tau = sat(-K x~) about the equilibrium qs for many
%   initial states at once (columns of X), fixed-step RK4 (2 ms, torque held
%   over each step). Returns the states after T seconds.
    dt = 2e-3;
    for i = 1:round(T/dt)
        e = [Wrap_Angle(X(1, :) - qs(1)); Wrap_Angle(X(2, :) - qs(2)); X(3, :); X(4, :)];
        tau = max(min(-K*e, 20), -20);
        X = Acrobot_RK4_Step(X, tau, dt);
    end
end
