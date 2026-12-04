%% Closed-Loop 6-DOF Quadrotor Simulation
clear; clc; close all;

% Add project source folders
rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(rootDir, 'src')));

params = quadrotor_params();

% Simulation settings
dt = 0.005;
T_end = 10.0;
t = 0:dt:T_end;
N = numel(t);

% Initial state: [x; y; z; vx; vy; vz; phi; theta; psi; p; q; r]
x = zeros(12, 1);
X_hist = zeros(12, N);
U_hist = zeros(4, N);

for k = 1:N
    tk = t(k);

    % Circular reference trajectory
    ref.pos = [1.5*cos(0.5*tk); 1.5*sin(0.5*tk); 2.0];
    ref.vel = [-0.75*sin(0.5*tk); 0.75*cos(0.5*tk); 0.0];
    ref.acc = [-0.375*cos(0.5*tk); -0.375*sin(0.5*tk); 0.0];
    ref.psi = 0.0;

    u = pid_baseline(x, ref, params);

    % Simple step wind disturbance at t >= 4s
    d_ext = zeros(6, 1);
    if tk >= 4.0
        d_ext(1:3) = [0.3; -0.2; 0.1];
    end

    X_hist(:, k) = x;
    U_hist(:, k) = u;

    % RK4 integration
    k1 = quadrotor_dynamics(x, u, d_ext, params);
    k2 = quadrotor_dynamics(x + 0.5*dt*k1, u, d_ext, params);
    k3 = quadrotor_dynamics(x + 0.5*dt*k2, u, d_ext, params);
    k4 = quadrotor_dynamics(x + dt*k3, u, d_ext, params);
    x = x + (dt/6) * (k1 + 2*k2 + 2*k3 + k4);
end

% Plot position tracking
figure('Name', 'Quadrotor 3D Tracking', 'Color', 'w');
subplot(3,1,1); plot(t, X_hist(1,:), 'LineWidth', 1.4); ylabel('x (m)'); grid on;
title('Closed-Loop Quadrotor Position Tracking');
subplot(3,1,2); plot(t, X_hist(2,:), 'LineWidth', 1.4); ylabel('y (m)'); grid on;
subplot(3,1,3); plot(t, X_hist(3,:), 'LineWidth', 1.4); ylabel('z (m)'); xlabel('Time (s)'); grid on;
