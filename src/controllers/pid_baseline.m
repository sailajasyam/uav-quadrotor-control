function u = pid_baseline(x, ref, params)
% PID_BASELINE Cascaded PD position and attitude controller for a quadrotor.
%
% Inputs:
%   x      - 12x1 state [x; y; z; vx; vy; vz; phi; theta; psi; p; q; r]
%   ref    - struct with fields pos (3x1), vel (3x1), acc (3x1), psi (scalar)
%   params - struct from quadrotor_params()
%
% Output:
%   u      - 4x1 control [T; tau_phi; tau_theta; tau_psi]

    pos   = x(1:3);
    vel   = x(4:6);
    eul   = x(7:9);
    omega = x(10:12);

    % Outer-loop position gains
    Kp_pos = [2.5; 2.5; 4.0];
    Kd_pos = [2.0; 2.0; 3.0];

    e_pos = ref.pos - pos;
    e_vel = ref.vel - vel;
    a_des = ref.acc + Kp_pos .* e_pos + Kd_pos .* e_vel + [0; 0; params.g];

    % Desired thrust
    T = params.m * norm(a_des);

    % Desired roll & pitch from desired acceleration and yaw
    psi_d = ref.psi;
    ux = a_des(1); uy = a_des(2); uz = max(a_des(3), 0.1);
    phi_d   = atan2(ux*sin(psi_d) - uy*cos(psi_d), uz);
    theta_d = atan2(ux*cos(psi_d) + uy*sin(psi_d), uz);

    % Inner-loop attitude gains
    Kp_att = [0.6; 0.6; 0.4];
    Kd_att = [0.15; 0.15; 0.12];

    e_att = [phi_d; theta_d; psi_d] - eul;
    e_att(3) = atan2(sin(e_att(3)), cos(e_att(3))); % Wrap yaw error

    tau = Kp_att .* e_att - Kd_att .* omega;
    u = [T; tau];
end
