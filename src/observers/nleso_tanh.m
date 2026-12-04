function [z_hat_dot, d_hat] = nleso_tanh(z_hat, y, u_channel, b0, omega_o, gamma)
% NLESO_TANH Smooth tanh-based Nonlinear Extended State Observer (NLESO).
%
% Replaces discontinuous/high-gain fal() with smooth hyperbolic tangent
% nonlinear error feedback to suppress peaking and chattering.
%
% Inputs:
%   z_hat     - 3x1 observer state [x1_hat; x2_hat; d_hat]
%   y         - measured output x1
%   u_channel - control input for this channel
%   b0        - nominal control gain
%   omega_o   - observer bandwidth (rad/s)
%   gamma     - optional tanh scaling factor (default: 5.0)
%
% Outputs:
%   z_hat_dot - 3x1 observer state derivative
%   d_hat     - estimated lumped disturbance

    if nargin < 6 || isempty(gamma)
        gamma = 5.0;
    end

    beta1 = 3 * omega_o;
    beta2 = 3 * omega_o^2;
    beta3 = omega_o^3;

    e = y - z_hat(1);
    phi_e = e + 0.5 * tanh(gamma * e);

    z_hat_dot = [
        z_hat(2) + beta1 * e;
        z_hat(3) + b0 * u_channel + beta2 * phi_e;
        beta3 * phi_e
    ];
    d_hat = z_hat(3);
end
