function u = ftcsmc_controller(x, ref, params, d_hat)
% FTCSMC_CONTROLLER Fixed-Time Terminal Sliding Mode Controller (FTCSMC).
%
% Uses nonsingular bi-power reaching law for fixed-time convergence and
% feedforward disturbance compensation from an ESO/FTESO.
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

    % Fixed-time parameters (0 < alpha < 1, beta > 1)
    alpha = 0.7;
    beta  = 1.3;
    sig_pow = @(v, p) abs(v).^p .* tanh(v / 0.05);

    % Outer-loop position FTCSMC
    c1_p = [2.0; 2.0; 2.8];
    k1_p = [2.5; 2.5; 3.5];
    k2_p = [1.2; 1.2; 1.8];

    e_pos = ref.pos - pos;
    e_vel = ref.vel - vel;
    s_pos = e_vel + c1_p .* (sig_pow(e_pos, alpha) + sig_pow(e_pos, beta));

    a_des = ref.acc + c1_p .* e_vel ...
            + k1_p .* sig_pow(s_pos, alpha) + k2_p .* sig_pow(s_pos, beta) ...
            + [0; 0; params.g] - d_hat(1:3) / params.m;

    T = params.m * norm(a_des);

    % Desired roll and pitch
    psi_d = ref.psi;
    ux = a_des(1); uy = a_des(2); uz = max(a_des(3), 0.1);
    phi_d   = atan2(ux*sin(psi_d) - uy*cos(psi_d), uz);
    theta_d = atan2(ux*cos(psi_d) + uy*sin(psi_d), uz);

    % Inner-loop attitude FTCSMC
    c1_a = [5.5; 5.5; 3.8];
    k1_a = [0.7; 0.7; 0.45];
    k2_a = [0.3; 0.3; 0.2];

    e_att = [phi_d; theta_d; psi_d] - eul;
    e_att(3) = atan2(sin(e_att(3)), cos(e_att(3)));
    s_att = -omega + c1_a .* (sig_pow(e_att, alpha) + sig_pow(e_att, beta));

    tau = params.J * (c1_a .* (-omega) ...
            + k1_a .* sig_pow(s_att, alpha) + k2_a .* sig_pow(s_att, beta)) ...
          + cross(omega, params.J * omega) - d_hat(4:6);

    u = [T; tau];
end
