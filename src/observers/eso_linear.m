function [z_hat_dot, d_hat] = eso_linear(z_hat, y, u_channel, b0, omega_o)
% ESO_LINEAR Second-order Linear Extended State Observer (LESO) template.
%
% Estimates [x1; x2; d] for a second-order channel: x1_dot = x2, x2_dot = b0*u + d
%
% Inputs:
%   z_hat     - 3x1 observer state [x1_hat; x2_hat; d_hat]
%   y         - measured output x1
%   u_channel - control input for this channel
%   b0        - nominal control gain
%   omega_o   - observer bandwidth (rad/s)
%
% Outputs:
%   z_hat_dot - 3x1 observer state derivative
%   d_hat     - estimated lumped disturbance

    beta1 = 3 * omega_o;
    beta2 = 3 * omega_o^2;
    beta3 = omega_o^3;

    e = y - z_hat(1);
    z_hat_dot = [
        z_hat(2) + beta1 * e;
        z_hat(3) + b0 * u_channel + beta2 * e;
        beta3 * e
    ];
    d_hat = z_hat(3);
end
