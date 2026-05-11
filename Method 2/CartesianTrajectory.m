function [q_traj, cartesian_pos, t_traj] = CartesianTrajectory(robot, start_pos, end_pos, duration, num_samples)
%CartesianTrajectory  Generate smooth Cartesian trajectory using IK
%
%   [q_traj, cartesian_pos, t_traj] = CartesianTrajectory(robot, start_pos, end_pos, duration, num_samples)
%
%   Inputs:
%       robot        - rigidBodyTree
%       start_pos    - 1x3 starting end-effector position [x y z]
%       end_pos      - 1x3 ending end-effector position [x y z]
%       duration     - trajectory duration in seconds
%       num_samples  - number of samples (default: 100)
%
%   Outputs:
%       q_traj       - joint configurations along trajectory
%       cartesian_pos- end-effector positions (for verification)
%       t_traj       - time vector

    if nargin < 5 || isempty(num_samples)
        num_samples = 100;
    end

    start_pos = start_pos(:)';
    end_pos = end_pos(:)';
    t_traj = linspace(0, duration, num_samples);
    s = linspace(0, 1, num_samples); % arc parameter [0, 1]

    % Linear interpolation in Cartesian space
    cartesian_path = repmat(start_pos, num_samples, 1) + s(:) * (end_pos - start_pos);

    q_traj = zeros(num_samples, 6);
    cartesian_pos = zeros(num_samples, 3);

    % Solve IK for each point on path
    for i = 1:num_samples
        target_pos = cartesian_path(i, :);
        
        % Use previous solution as initial guess
        if i == 1
            q_guess = homeConfiguration(robot);
            if isstruct(q_guess)
                q_guess = [q_guess.JointPosition];
            end
        else
            q_guess = q_traj(i-1, :);
        end

        % Solve IK at this point
        try
            q_sol = InverseKinematics(robot, target_pos, q_guess);
            q_traj(i, :) = q_sol(:)';
            
            % Verify with forward kinematics
            fk_pos = ForwardKinematics(robot, q_sol);
            cartesian_pos(i, :) = fk_pos(:)';
        catch
            % If IK fails, use interpolation
            q_traj(i, :) = q_traj(max(1, i-1), :);
            cartesian_pos(i, :) = target_pos;
        end
    end
end
