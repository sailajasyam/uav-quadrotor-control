function x_dot = quadrotor_dynamics(x, u, d_ext, params)
% QUADROTOR_DYNAMICS 6-DOF nonlinear quadrotor equations of motion.
%
% Inputs:
%   x      - 12x1 state vector [x; y; z; vx; vy; vz; phi; theta; psi; p; q; r]
%   u      - 4x1 control input [T; tau_phi; tau_theta; tau_psi]
%   d_ext  - 6x1 external disturbance [Fx; Fy; Fz; Mx; My; Mz]
%   params - struct from quadrotor_params()
%
% Output:
%   x_dot  - 12x1 state derivative

    if nargin < 3 || isempty(d_ext)
        d_ext = zeros(6, 1);
    end

    % Unpack states
    vel   = x(4:6);
    phi   = x(7);
    theta = x(8);
    psi   = x(9);
    omega = x(10:12);

    % Saturate control inputs
    T   = min(max(u(1), 0), params.T_max);
    tau = min(max(u(2:4), -params.tau_max), params.tau_max);

    % Rotation matrix (Body -> Inertial, Z-Y-X Euler)
    cph = cos(phi); sph = sin(phi);
    cth = cos(theta); sth = sin(theta);
    cps = cos(psi); sps = sin(psi);

    R = [cth*cps,  sph*sth*cps - cph*sps,  cph*sth*cps + sph*sps;
         cth*sps,  sph*sth*sps + cph*cps,  cph*sth*sps - sph*cps;
         -sth,     sph*cth,                cph*cth];

    % Translational dynamics (NED/ENU: +z upward)
    pos_dot = vel;
    thrust_inertial = R * [0; 0; T];
    vel_dot = (thrust_inertial + d_ext(1:3)) / params.m - [0; 0; params.g];

    % Euler angle kinematics
    W = [1, sph*tan(theta), cph*tan(theta);
         0, cph,           -sph;
         0, sph/cth,        cph/cth];
    eul_dot = W * omega;

    % Rotational dynamics
    omega_dot = params.J \ (tau + d_ext(4:6) - cross(omega, params.J * omega));

    x_dot = [pos_dot; vel_dot; eul_dot; omega_dot];
end
