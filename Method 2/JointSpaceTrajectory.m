function [q_traj, qd_traj, qdd_traj, t_traj] = JointSpaceTrajectory(waypoints, timepoints, order)
%JointSpaceTrajectory  Plan smooth trajectory through joint-space waypoints
%
%   [q_traj, qd_traj, qdd_traj, t_traj] = JointSpaceTrajectory(waypoints, timepoints, order)
%
%   Inputs:
%       waypoints  - N x ndof matrix of joint configurations (N waypoints)
%       timepoints - 1 x N time vector for each waypoint (e.g., [0 1 2 3])
%       order      - 3 for cubic, 5 for quintic (default: 5)
%
%   Outputs:
%       q_traj     - dense position trajectory
%       qd_traj    - velocity trajectory
%       qdd_traj   - acceleration trajectory
%       t_traj     - time vector

    if nargin < 3 || isempty(order)
        order = 5;
    end

    waypoints = waypoints(:, :);
    timepoints = timepoints(:)';
    nwaypoints = size(waypoints, 1);
    ndof = size(waypoints, 2);

    if numel(timepoints) ~= nwaypoints
        error('Number of timepoints must match number of waypoints');
    end

    q_traj = [];
    qd_traj = [];
    qdd_traj = [];
    t_traj = [];

    % Plan trajectory between each pair of waypoints
    for i = 1:nwaypoints-1
        q0 = waypoints(i, :);
        qf = waypoints(i+1, :);
        t0 = timepoints(i);
        tf = timepoints(i+1);

        [q_seg, qd_seg, qdd_seg, t_seg] = PolynomialTrajectory(q0, qf, t0, tf, [], [], order);

        % Avoid duplicate endpoints
        if i > 1
            q_seg(1, :) = [];
            qd_seg(1, :) = [];
            qdd_seg(1, :) = [];
            t_seg(1) = [];
        end

        q_traj = [q_traj; q_seg];
        qd_traj = [qd_traj; qd_seg];
        qdd_traj = [qdd_traj; qdd_seg];
        t_traj = [t_traj, t_seg];
    end

    t_traj = t_traj(:);
end
