%% Simple ABB IRB 120 Cartesian Trajectory Test 
% --- 1. INITIALIZATION ---
% Load the ABB IRB 120. We use default DataFormat ('struct') to remain 
% perfectly compatible with your custom InverseKinematics function.
robot = loadrobot('abbIrb120'); 

% Define simple start and end Cartesian positions (Task Space)
start_pos = [0.3, -0.01, 0.4];
end_pos   = [0.4, -0.2, 0.5];
duration  = 5; % seconds
num_samples = 100;

% Select Trajectory Type: 'cubic' or 'quintic'
traj_type = 'quintic'; 

% --- 2. TRAJECTORY GENERATION ---
% Call the updated trajectory function
[q_traj, cart_pos, t_traj] = CartesianTrajectory(robot, start_pos, end_pos, duration, num_samples, traj_type);

% --- 3. POST-PROCESSING (Velocities & Accelerations) ---
% Compute joint velocities and accelerations to verify constraints
dt = t_traj(2) - t_traj(1);
qd_traj = [zeros(1, 6); diff(q_traj) / dt];
qdd_traj = [zeros(1, 6); diff(qd_traj) / dt];

% --- 4. PLOTTING ---
% Define legend labels for the 6 joints
joint_labels = {'Joint 1', 'Joint 2', 'Joint 3', 'Joint 4', 'Joint 5', 'Joint 6'};

figure('Name', sprintf('Cartesian Trajectory - %s', upper(traj_type)));

subplot(3, 1, 1);
plot(t_traj, q_traj, 'LineWidth', 1.5); grid on;
title('Joint Positions'); ylabel('rad');
legend(joint_labels, 'Location', 'best'); % Added Legend

subplot(3, 1, 2);
plot(t_traj, qd_traj, 'LineWidth', 1.5); grid on;
title(sprintf('Joint Velocities (%s)', traj_type)); ylabel('rad/s');
legend(joint_labels, 'Location', 'best'); % Added Legend

subplot(3, 1, 3);
plot(t_traj, qdd_traj, 'LineWidth', 1.5); grid on;
title(sprintf('Joint Accelerations (%s)', traj_type)); ylabel('rad/s^2'); xlabel('Time (s)');
legend(joint_labels, 'Location', 'best'); % Added Legend

sgtitle(sprintf('RST Cartesian-Space Trajectory: %s Polynomial', upper(traj_type)));

% --- 5. ROBOT ANIMATION ---
figure('Name', 'Robot Animation');

% Create a configuration struct for plotting
plotConfig = homeConfiguration(robot);

% Plot initial state
for j = 1:6
    plotConfig(j).JointPosition = q_traj(1, j);
end
show(robot, plotConfig, 'PreservePlot', false);
hold on;

% Plot the generated Cartesian path as a dashed line
plot3(cart_pos(:,1), cart_pos(:,2), cart_pos(:,3), 'k--', 'LineWidth', 2);
title(sprintf('ABB IRB 120 Execution (%s)', traj_type));
view(45, 30);

% Animate the motion
for i = 1:2:num_samples
    % Pack numeric array back into struct for the show() command
    for j = 1:6
        plotConfig(j).JointPosition = q_traj(i, j);
    end
    show(robot, plotConfig, 'PreservePlot', false, 'FastUpdate', true);
    drawnow;
end

%% --- FUNCTION SECTION ---
function [q_traj, cartesian_pos, t_traj] = CartesianTrajectory(robot, start_pos, end_pos, duration, num_samples, traj_type)
%CartesianTrajectory Generate smooth Cartesian trajectory using IK
    if nargin < 5 || isempty(num_samples)
        num_samples = 100;
    end
    if nargin < 6 || isempty(traj_type)
        traj_type = 'quintic'; % Default to quintic
    end
    
    t_traj = linspace(0, duration, num_samples);
    start_pos = start_pos(:)';
    end_pos = end_pos(:)';
    
    % Select interpolation polynomial for path scaling 's' [0 to 1]
    if strcmpi(traj_type, 'cubic')
        % Cubic ensures Vel=0 at boundaries, but Accel will jump
        [s, ~, ~] = cubicpolytraj([0 1], [0 duration], t_traj);
    else
        % Quintic ensures both Vel=0 and Accel=0 at boundaries
        [s, ~, ~] = quinticpolytraj([0 1], [0 duration], t_traj);
    end
    
    % Interpolate Cartesian path
    cartesian_path = repmat(start_pos, num_samples, 1) + s(:) * (end_pos - start_pos);
    
    nJoints = numel(homeConfiguration(robot));
    q_traj = zeros(num_samples, nJoints);
    cartesian_pos = zeros(num_samples, 3);
    eeName = robot.BodyNames{end};
    
    % Solve IK for each point on path
    for i = 1:num_samples
        target_pos = cartesian_path(i, :);
        
        % Use previous solution as initial guess
        if i == 1
            q_guess = [homeConfiguration(robot).JointPosition];
        else
            q_guess = q_traj(i-1, :);
        end
        
        % Solve IK at this point using custom function
        try
            [q_sol, configSol, ~] = InverseKinematics(robot, target_pos, q_guess);
            q_traj(i, :) = q_sol(:)';
            
            % Verify with forward kinematics using the returned configSol
            T_fk = getTransform(robot, configSol, eeName);
            cartesian_pos(i, :) = T_fk(1:3, 4)';
        catch
            % If IK fails, use interpolation
            q_traj(i, :) = q_traj(max(1, i-1), :);
            cartesian_pos(i, :) = target_pos;
        end
    end
end

function [jointAngles, configSol, solInfo] = InverseKinematics(robot, targetPosition, initialGuess)
    % InverseKinematics - Solves for joint angles that reach a desired tool position
    %
    % Syntax:
    %   jointAngles = InverseKinematics(robot, targetPosition)
    %   [jointAngles, configSol, solInfo] = InverseKinematics(robot, targetPosition, initialGuess)
    %
    % Input:
    %   robot          - rigidBodyTree object
    %   targetPosition - 1x3 or 3x1 desired end-effector position [x y z]
    %   initialGuess   - optional starting configuration (vector or configuration struct)
    %
    % Output:
    %   jointAngles    - Nx1 vector of joint angles in radians
    %   configSol      - configuration structure returned by inverseKinematics
    %   solInfo        - solver information structure
    targetPosition = targetPosition(:)';
    % Use end-effector as the last body in the tree
    endEffectorName = robot.BodyNames{end};
    % Preserve the home orientation to make the solution more stable
    homeConfig = homeConfiguration(robot);
    homeT = getTransform(robot, homeConfig, endEffectorName);
    targetPose = eye(4);
    targetPose(1:3, 1:3) = homeT(1:3, 1:3);
    targetPose(1:3, 4) = targetPosition(:);
    % Create inverse kinematics solver
    ik = inverseKinematics('RigidBodyTree', robot);
    weights = [1 1 1 0.1 0.1 0.1];
    % Build a list of initial guesses to avoid returning the home pose when
    % the solver gets stuck in a local minimum.
    guessList = {};
    if nargin >= 3 && ~isempty(initialGuess)
        if isnumeric(initialGuess)
            q0 = homeConfig;
            if numel(initialGuess) ~= numel(q0)
                error('Initial guess must have %d joint values.', numel(q0));
            end
            for i = 1:numel(q0)
                q0(i).JointPosition = initialGuess(i);
            end
            guessList{end+1} = q0;
        else
            guessList{end+1} = initialGuess;
        end
    end
    guessList{end+1} = homeConfig;
    % Add a few perturbed guesses for robustness
    nJoints = numel(homeConfig);
    for k = 1:3
        qk = homeConfig;
        perturb = 0.15 * randn(1, nJoints);
        for i = 1:nJoints
            qk(i).JointPosition = perturb(i);
        end
        guessList{end+1} = qk;
    end
    bestError = inf;
    configSol = homeConfig;
    solInfo = struct('Status', 'failed');
    for k = 1:numel(guessList)
        [candidateSol, candidateInfo] = ik(endEffectorName, targetPose, weights, guessList{k});
        candidateT = getTransform(robot, candidateSol, endEffectorName);
        candidateError = norm(candidateT(1:3, 4) - targetPosition(:));
        if candidateError < bestError
            bestError = candidateError;
            configSol = candidateSol;
            solInfo = candidateInfo;
        end
    end
    % Return joint angles as a vector
    jointAngles = [configSol.JointPosition]';
end