function u = smc_controller(x, ref, params, d_hat)
% SMC_CONTROLLER Sliding Mode Controller with smooth tanh boundary layer.
%
% Inputs:
%   x      - 12x1 state [x; y; z; vx; vy; vz; phi; theta; psi; p; q; r]
%   ref    - struct with fields pos (3x1), vel (3x1), acc (3x1), psi (scalar)
%   params - struct from quadrotor_params()
%   d_hat  - optional 6x1 estimated disturbance [Fx; Fy; Fz; Mx; My; Mz]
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

    % Outer-loop sliding surface: s_pos = e_vel + c_pos * e_pos
    c_pos = [2.2; 2.2; 3.0];
    k_pos = [3.0; 3.0; 4.5];
    eps_p = 0.25;

    e_pos = ref.pos - pos;
    e_vel = ref.vel - vel;
    s_pos = e_vel + c_pos .* e_pos;

    a_des = ref.acc + c_pos .* e_vel + k_pos .* tanh(s_pos / eps_p) ...
            + [0; 0; params.g] - d_hat(1:3) / params.m;

    T = params.m * norm(a_des);

    % Desired roll and pitch
    psi_d = ref.psi;
    ux = a_des(1); uy = a_des(2); uz = max(a_des(3), 0.1);
    phi_d   = atan2(ux*sin(psi_d) - uy*cos(psi_d), uz);
    theta_d = atan2(ux*cos(psi_d) + uy*sin(psi_d), uz);

    % Inner-loop attitude sliding surface
    c_att = [6.0; 6.0; 4.0];
    k_att = [0.8; 0.8; 0.5];
    eps_a = 0.15;

    e_att = [phi_d; theta_d; psi_d] - eul;
    e_att(3) = atan2(sin(e_att(3)), cos(e_att(3)));
    s_att = -omega + c_att .* e_att;

    tau = params.J * (c_att .* (-omega) + k_att .* tanh(s_att / eps_a)) ...
          + cross(omega, params.J * omega) - d_hat(4:6);

    u = [T; tau];
end
