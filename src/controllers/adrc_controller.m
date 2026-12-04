function u = adrc_controller(x, ref, params, d_hat)
% ADRC_CONTROLLER Active Disturbance Rejection Control (ADRC) for quadrotor.
%
% Combines PD tracking law with active lumped-disturbance cancellation
% provided by an Extended State Observer (LESO, NLESO, or FTESO).
%
% Inputs:
%   x      - 12x1 state [x; y; z; vx; vy; vz; phi; theta; psi; p; q; r]
%   ref    - struct with fields pos (3x1), vel (3x1), acc (3x1), psi (scalar)
%   params - struct from quadrotor_params()
%   d_hat  - 6x1 estimated lumped disturbance [Fx; Fy; Fz; Mx; My; Mz]
%
% Output:
%   u      - 4x1 control [T; tau_phi; tau_theta; tau_psi]

    if nargin < 4 || isempty(d_hat)
        d_hat = zeros(6, 1);
    end

    pos   = x(1:3);
    vel   = x(4:6);
    eul   = x(7:9);
    omega = x(10:12);

    % Outer-loop ADRC (bandwidth-tuned PD + disturbance cancellation)
    omega_c_pos = [2.0; 2.0; 2.5];
    kp_pos = omega_c_pos.^2;
    kd_pos = 2.0 * omega_c_pos;

    e_pos = ref.pos - pos;
    e_vel = ref.vel - vel;
    a_des = ref.acc + kp_pos .* e_pos + kd_pos .* e_vel ...
            + [0; 0; params.g] - d_hat(1:3) / params.m;

    T = params.m * norm(a_des);

    % Desired roll and pitch
    psi_d = ref.psi;
    ux = a_des(1); uy = a_des(2); uz = max(a_des(3), 0.1);
    phi_d   = atan2(ux*sin(psi_d) - uy*cos(psi_d), uz);
    theta_d = atan2(ux*cos(psi_d) + uy*sin(psi_d), uz);

    % Inner-loop ADRC
    omega_c_att = [6.0; 6.0; 4.5];
    kp_att = omega_c_att.^2;
    kd_att = 2.0 * omega_c_att;

    e_att = [phi_d; theta_d; psi_d] - eul;
    e_att(3) = atan2(sin(e_att(3)), cos(e_att(3)));

    tau = params.J * (kp_att .* e_att - kd_att .* omega) - d_hat(4:6);

    u = [T; tau];
end
