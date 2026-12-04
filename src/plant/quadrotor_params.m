function params = quadrotor_params()
% QUADROTOR_PARAMS Returns physical parameters for a standard quadrotor UAV.

    params.m   = 1.2;        % Mass (kg)
    params.g   = 9.81;       % Gravity (m/s^2)
    params.L   = 0.225;      % Arm length (m)

    % Principal moments of inertia (kg*m^2)
    params.Ixx = 0.0114;
    params.Iyy = 0.0114;
    params.Izz = 0.0225;
    params.J   = diag([params.Ixx, params.Iyy, params.Izz]);

    % Aerodynamic / actuator limits
    params.T_max   = 2.5 * params.m * params.g; % Max total thrust (N)
    params.tau_max = [1.5; 1.5; 0.8];           % Max body torques (N*m)
end
