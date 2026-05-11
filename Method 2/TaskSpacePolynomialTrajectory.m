function [q_traj, pos_traj, orient_traj, t] = TaskSpacePolynomialTrajectory(robot, waypoints3D, times, varargin)
%TaskSpacePolynomialTrajectory  Generate smooth task-space trajectory using MATLAB's polynomialTrajectory
%
%   [q_traj, pos_traj, orient_traj, t] = TaskSpacePolynomialTrajectory(robot, waypoints3D, times)
%   [q_traj, pos_traj, orient_traj, t] = TaskSpacePolynomialTrajectory(robot, waypoints3D, times, Name=Value)
%
%   This function uses MATLAB's built-in polynomialTrajectory (R2023a+) to generate
%   smooth piecewise-polynomial trajectories in 3D Cartesian space, then converts to
%   joint angles via inverse kinematics.
%
%   Inputs:
%       robot         - rigidBodyTree object
%       waypoints3D   - M-by-3 matrix of 3D Cartesian waypoints [x y z] in meters
%       times         - M-element vector of times at each waypoint (seconds)
%
%   Name-Value Arguments:
%       'ReferenceFrame' - 'ENU' (default) or 'NED'
%       'AutoPitch'      - Align pitch with direction of motion (default: false)
%       'AutoBank'       - Align roll with centripetal force (default: false)
%       'SampleRate'     - Output sample rate in Hz (default: 100)
%       'Velocities'     - M-by-3 velocity constraints at waypoints (m/s)
%       'Course'         - M-element course angles (degrees)
%       'GroundSpeed'    - M-element ground speeds (m/s)
%       'ClimbRate'      - M-element climb rates (m/s)
%
%   Outputs:
%       q_traj       - N-by-6 joint angle trajectory (via IK)
%       pos_traj     - N-by-3 Cartesian position trajectory (should match waypoint path)
%       orient_traj  - N-by-4 quaternion orientation trajectory
%       t            - N-element time vector
%
%   Description:
%       This function provides a high-level interface to MATLAB's polynomialTrajectory
%       object, which creates smooth piecewise-polynomial paths through 3D waypoints
%       with optional velocity and orientation constraints.
%
%       After generating the task-space trajectory, each point is converted to joint
%       angles using IK. This enables robot execution on actual hardware.
%
%   Example:
%       robot = initrobot();
%       waypoints = [0.4 0.2 0.5; 0.5 0.3 0.5; 0.4 0.5 0.5];  % Three 3D points
%       times = [0, 2, 4];  % seconds
%       [q_traj, pos_traj, orient_traj, t] = TaskSpacePolynomialTrajectory(robot, waypoints, times);
%       
%       % Verify Cartesian path
%       figure; plot3(pos_traj(:,1), pos_traj(:,2), pos_traj(:,3), 'b-', 'LineWidth', 2);
%       hold on; plot3(waypoints(:,1), waypoints(:,2), waypoints(:,3), 'ro', 'MarkerSize', 8);
%       xlabel('X'); ylabel('Y'); zlabel('Z'); legend('Trajectory', 'Waypoints');
%
%   See also: CartesianTrajectory, PolynomialTrajectory, polynomialTrajectory

    p = inputParser;
    addParameter(p, 'ReferenceFrame', 'ENU', @ischar);
    addParameter(p, 'AutoPitch', false, @islogical);
    addParameter(p, 'AutoBank', false, @islogical);
    addParameter(p, 'SampleRate', 100, @isnumeric);
    addParameter(p, 'Velocities', [], @isnumeric);
    addParameter(p, 'Course', [], @isnumeric);
    addParameter(p, 'GroundSpeed', [], @isnumeric);
    addParameter(p, 'ClimbRate', [], @isnumeric);
    parse(p, varargin{:});
    
    refFrame = p.Results.ReferenceFrame;
    autoPitch = p.Results.AutoPitch;
    autoBank = p.Results.AutoBank;
    sampleRate = p.Results.SampleRate;
    velocities = p.Results.Velocities;
    course = p.Results.Course;
    groundSpeed = p.Results.GroundSpeed;
    climbRate = p.Results.ClimbRate;
    
    % Validate inputs
    waypoints3D = waypoints3D(:, :);
    [nWaypoints, nDims] = size(waypoints3D);
    if nDims ~= 3
        error('Waypoints must be N-by-3 matrix [x y z]');
    end
    times = times(:);
    if numel(times) ~= nWaypoints
        error('Number of times must match number of waypoints');
    end
    
    % Check if polynomialTrajectory is available (R2023a+)
    try
        % Try to create a dummy polynomialTrajectory to check availability
        pp_struct = struct('breaks', times', 'coefs', ones(nWaypoints-1, 4), 'pieces', nWaypoints-1, 'order', 4, 'dim', 3);
        traj_obj = polynomialTrajectory(pp_struct);
        clear traj_obj;
    catch
        error('polynomialTrajectory requires MATLAB R2023a or later with Robotics System Toolbox');
    end
    
    % Create piecewise polynomial trajectory
    % For simplicity, use cubic spline interpolation through waypoints
    pp = spline(times, waypoints3D');  % MATLAB's spline returns pp structure
    
    % Create polynomialTrajectory object
    try
        traj_obj = polynomialTrajectory(pp, ...
            'ReferenceFrame', refFrame, ...
            'AutoPitch', autoPitch, ...
            'AutoBank', autoBank, ...
            'SampleRate', sampleRate);
    catch
        % Fallback: simpler construction
        traj_obj = polynomialTrajectory(pp, 'SampleRate', sampleRate);
    end
    
    % Set optional velocity constraints
    if ~isempty(velocities)
        traj_obj.Velocities = velocities;
    end
    if ~isempty(course)
        traj_obj.Course = course;
    end
    if ~isempty(groundSpeed)
        traj_obj.GroundSpeed = groundSpeed;
    end
    if ~isempty(climbRate)
        traj_obj.ClimbRate = climbRate;
    end
    
    % Generate trajectory
    [pos_traj, orient_traj, vel_traj, acc_traj, angvel_traj] = traj_obj();
    
    % Get time vector from trajectory
    nSamples = size(pos_traj, 1);
    t = linspace(times(1), times(end), nSamples)';
    
    % Convert each trajectory point to joint angles via IK
    q_traj = zeros(nSamples, 6);
    endEffectorName = robot.BodyNames{end};
    
    fprintf('Converting %d Cartesian points to joint space via IK...\n', nSamples);
    for i = 1:nSamples
        if mod(i, max(1, floor(nSamples/10))) == 0
            fprintf('  [%3d%%]\n', round(100*i/nSamples));
        end
        
        try
            % Use current joint angles as initial guess for smoothness
            if i == 1
                q_init = homeConfiguration(robot);
            else
                q_init = q_traj(i-1, :);
            end
            
            % Solve IK for this position
            ik_solver = inverseKinematics('RigidBodyTree', robot, 'EndEffectorName', endEffectorName);
            ik_weights = [0 0 0 1 1 1];  % Position only (no orientation)
            
            targetTform = trvec2tform(pos_traj(i, :));
            q_sol = ik_solver(targetTform, ik_weights, q_init);
            q_traj(i, :) = q_sol;
        catch
            warning('IK failed at sample %d, using previous solution', i);
            if i > 1
                q_traj(i, :) = q_traj(i-1, :);
            end
        end
    end
    
    fprintf('  [100%%] Complete\n');
end
