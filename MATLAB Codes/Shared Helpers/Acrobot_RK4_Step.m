function X = Acrobot_RK4_Step(X, tau, h)
%ACROBOT_RK4_STEP  One fixed-step RK4 step of the acrobot for many states,
%   torque held constant over the step (zero-order hold).
    k1 = Acrobot_Dynamics_Batch(X, tau);
    k2 = Acrobot_Dynamics_Batch(X + h/2*k1, tau);
    k3 = Acrobot_Dynamics_Batch(X + h/2*k2, tau);
    k4 = Acrobot_Dynamics_Batch(X + h*k3, tau);
    X = X + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
