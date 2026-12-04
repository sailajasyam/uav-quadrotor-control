function [z_hat_dot, d_hat] = fteso_observer(z_hat, y, u_channel, b0, k1, k2, k3)
% FTESO_OBSERVER Fixed-Time Extended State Observer (FTESO).
%
% Estimates [x1; x2; d] with bi-power error injection so convergence time
% is bounded independently of initial estimation error.
%
% Inputs:
%   z_hat     - 3x1 observer state [x1_hat; x2_hat; d_hat]
%   y         - measured output x1
%   u_channel - control input for this channel
%   b0        - nominal control gain
%   k1,k2,k3  - observer gains
%
% Outputs:
%   z_hat_dot - 3x1 observer state derivative
%   d_hat     - estimated lumped disturbance

    if nargin < 5 || isempty(k1), k1 = 12; end
    if nargin < 6 || isempty(k2), k2 = 48; end
    if nargin < 7 || isempty(k3), k3 = 64; end

    alpha1 = 0.7; alpha2 = 2*alpha1 - 1; alpha3 = 3*alpha1 - 2;
    beta1  = 1.3; beta2  = 2*beta1 - 1;  beta3  = 3*beta1 - 2;

    e = y - z_hat(1);
    sig = @(v, p) abs(v).^p .* tanh(v / 0.02);

    z_hat_dot = [
        z_hat(2) + k1 * (sig(e, alpha1) + sig(e, beta1));
        z_hat(3) + b0 * u_channel + k2 * (sig(e, alpha2) + sig(e, beta2));
        k3 * (sig(e, alpha3) + sig(e, beta3))
    ];
    d_hat = z_hat(3);
end
