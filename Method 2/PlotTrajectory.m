function PlotTrajectory(t, q, qd, qdd, joint_names)
%PlotTrajectory  Visualize joint trajectory (position, velocity, acceleration)
%
%   PlotTrajectory(t, q, qd, qdd)
%   PlotTrajectory(t, q, qd, qdd, joint_names)
%
%   Inputs:
%       t           - time vector
%       q           - position trajectory
%       qd          - velocity trajectory
%       qdd         - acceleration trajectory
%       joint_names - optional cell array of joint names

    if nargin < 5 || isempty(joint_names)
        ndof = size(q, 2);
        joint_names = {};
        for i = 1:ndof
            joint_names{i} = sprintf('Joint %d', i);
        end
    end

    ndof = size(q, 2);
    figure('Name', 'Joint Trajectory', 'NumberTitle', 'off');

    for i = 1:ndof
        % Position
        subplot(3, ndof, i);
        plot(t, q(:, i), 'b-', 'LineWidth', 1.5);
        grid on;
        xlabel('Time (s)');
        ylabel('Position (rad)');
        title(sprintf('%s - Position', joint_names{i}));

        % Velocity
        subplot(3, ndof, ndof + i);
        plot(t, qd(:, i), 'g-', 'LineWidth', 1.5);
        grid on;
        xlabel('Time (s)');
        ylabel('Velocity (rad/s)');
        title(sprintf('%s - Velocity', joint_names{i}));

        % Acceleration
        subplot(3, ndof, 2*ndof + i);
        plot(t, qdd(:, i), 'r-', 'LineWidth', 1.5);
        grid on;
        xlabel('Time (s)');
        ylabel('Acceleration (rad/s²)');
        title(sprintf('%s - Acceleration', joint_names{i}));
    end
end
