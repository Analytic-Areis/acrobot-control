function L = Simulate_Closed_Loop(x0, ctrl, T, dt, every, kick)
%SIMULATE_CLOSED_LOOP  Closed-loop run of the nonlinear acrobot, fixed-step RK4.
%   x0    : initial state (4 x 1, absolute angles)
%   ctrl  : @(x) -> commanded torque (saturated to 20 N m here)
%   T, dt : duration and step [s]
%   every : log every this many steps
%   kick  : optional [t_kick, dw1] adds dw1 [rad/s] to the shoulder rate at t_kick
%   L     : struct with t, X (4 x n), tau (1 x n), logged before each step
    if nargin < 5 || isempty(every), every = 5; end
    if nargin < 6, kick = []; end
    n  = round(T/dt);
    nl = floor(n/every) + 1;
    L.t = zeros(1, nl); L.X = zeros(4, nl); L.tau = zeros(1, nl);
    x = x0(:); j = 0;
    for i = 0:n
        if ~isempty(kick) && abs(i*dt - kick(1)) < dt/2
            x(3) = x(3) + kick(2);
        end
        tau = max(min(ctrl(x), 20), -20);
        if mod(i, every) == 0 && j < nl
            j = j + 1;
            L.t(j) = i*dt; L.X(:, j) = x; L.tau(j) = tau;
        end
        if i < n
            x = Acrobot_RK4_Step(x, tau, dt);
        end
    end
end
