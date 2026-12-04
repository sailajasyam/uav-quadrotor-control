%% Compare Quadrotor Controllers: PID vs SMC vs FTCSMC + NLESO
clear; clc; close all;

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(rootDir, 'src')));

params = quadrotor_params();
dt = 0.005;
t  = 0:dt:10.0;
N  = numel(t);

modes = {'PID', 'SMC', 'FTCSMC'};
colors = {'b', 'r', 'g'};

figure('Name', 'Controller Comparison', 'Color', 'w');
hold on; grid on;

for m = 1:numel(modes)
    x = zeros(12, 1);
    X_hist = zeros(12, N);
    z_obs  = zeros(3, 3); % [x; y; z] NLESO states

    for k = 1:N
        tk = t(k);
        ref.pos = [1.5*cos(0.5*tk); 1.5*sin(0.5*tk); 2.0];
        ref.vel = [-0.75*sin(0.5*tk); 0.75*cos(0.5*tk); 0.0];
        ref.acc = [-0.375*cos(0.5*tk); -0.375*sin(0.5*tk); 0.0];
        ref.psi = 0.0;

        d_hat = [z_obs(3, :)'; 0; 0; 0] * params.m;

        switch modes{m}
            case 'PID'
                u = pid_baseline(x, ref, params);
            case 'SMC'
                u = smc_controller(x, ref, params, d_hat);
            case 'FTCSMC'
                u = ftcsmc_controller(x, ref, params, d_hat);
        end

        % Step wind disturbance at t >= 4s
        d_ext = zeros(6, 1);
        if tk >= 4.0
            d_ext(1:3) = [0.4; -0.3; 0.2];
        end

        X_hist(:, k) = x;

        % Update 3-axis position NLESO
        for ax = 1:3
            [zd, ~] = nleso_tanh(z_obs(:, ax), x(ax), ref.acc(ax), 1.0, 12.0);
            z_obs(:, ax) = z_obs(:, ax) + dt * zd;
        end

        % RK4 plant step
        k1 = quadrotor_dynamics(x, u, d_ext, params);
        k2 = quadrotor_dynamics(x + 0.5*dt*k1, u, d_ext, params);
        k3 = quadrotor_dynamics(x + 0.5*dt*k2, u, d_ext, params);
        k4 = quadrotor_dynamics(x + dt*k3, u, d_ext, params);
        x = x + (dt/6) * (k1 + 2*k2 + 2*k3 + k4);
    end

    err_norm = vecnorm(X_hist(1:3, :) - [1.5*cos(0.5*t); 1.5*sin(0.5*t); 2.0*ones(size(t))]);
    plot(t, err_norm, colors{m}, 'LineWidth', 1.5, 'DisplayName', modes{m});
end

xlabel('Time (s)');
ylabel('Position Tracking Error Norm (m)');
title('Quadrotor Position Tracking Error under Wind Disturbance (t \ge 4s)');
legend('Location', 'best');
