function [q, qd, qdd, t] = PolynomialTrajectory(q0, qf, t0, tf, vmax, amax, order)
%PolynomialTrajectory  Generate cubic or quintic polynomial trajectory
%
%   [q, qd, qdd, t] = PolynomialTrajectory(q0, qf, t0, tf, vmax, amax, order)
%
%   Inputs:
%       q0    - initial position
%       qf    - final position
%       t0    - start time
%       tf    - end time
%       vmax  - maximum velocity (scalar or per-joint)
%       amax  - maximum acceleration (scalar or per-joint)
%       order - 3 for cubic, 5 for quintic (default: 5)
%
%   Outputs:
%       q     - position trajectory (time x ndof)
%       qd    - velocity trajectory (time x ndof)
%       qdd   - acceleration trajectory (time x ndof)
%       t     - time vector

    if nargin < 7 || isempty(order)
        order = 5; % quintic by default
    end

    q0 = q0(:)';
    qf = qf(:)';
    ndof = numel(q0);
    Duration = tf - t0;

    % Generate time vector
    nsamples = max(100, ceil(Duration * 100));
    t = linspace(t0, tf, nsamples);
    tau = (t - t0) / Duration; % normalized time [0, 1]

    if order == 3
        % Cubic: q(tau) = q0 + (3(qf-q0) - 2*v0*T)*tau^2 + (2(q0-qf) + (v0+vf)*T)*tau^3
        % With zero initial/final velocity
        a0 = q0;
        a2 = 3 * (qf - q0) / Duration^2;
        a3 = -2 * (qf - q0) / Duration^3;

        q = repmat(a0, numel(tau), 1) + (tau(:).^2) * Duration^2 * a2 + (tau(:).^3) * Duration^3 * a3;
        qd = tau(:) * (2 * a2 * Duration) + (tau(:).^2) * (3 * a3 * Duration^2);
        qdd = repmat(2 * a2 * Duration^2, numel(tau), 1) + tau(:) * (6 * a3 * Duration^3);

    elseif order == 5
        % Quintic: fits q0, qf, v0=0, vf=0, a0=0, af=0
        a0 = q0;
        a3 = 10 * (qf - q0) / Duration^3;
        a4 = -15 * (qf - q0) / Duration^4;
        a5 = 6 * (qf - q0) / Duration^5;

        q = repmat(a0, numel(tau), 1) + (tau(:).^3) * Duration^3 * a3 + (tau(:).^4) * Duration^4 * a4 + (tau(:).^5) * Duration^5 * a5;
        qd = (tau(:).^2) * (3 * a3 * Duration^2) + (tau(:).^3) * (4 * a4 * Duration^3) + (tau(:).^4) * (5 * a5 * Duration^4);
        qdd = tau(:) * (6 * a3 * Duration^2) + (tau(:).^2) * (12 * a4 * Duration^3) + (tau(:).^3) * (20 * a5 * Duration^4);

    else
        error('Order must be 3 (cubic) or 5 (quintic)');
    end
end
