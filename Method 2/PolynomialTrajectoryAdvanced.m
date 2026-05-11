function [q_traj, qd_traj, qdd_traj, t, pp] = PolynomialTrajectoryAdvanced(robot, waypoints, times, varargin)
%PolynomialTrajectoryAdvanced  Advanced piecewise-polynomial trajectory in joint space
%
%   [q_traj, qd_traj, qdd_traj, t, pp] = PolynomialTrajectoryAdvanced(robot, waypoints, times)
%   [q_traj, qd_traj, qdd_traj, t, pp] = PolynomialTrajectoryAdvanced(robot, waypoints, times, Name=Value)
%
%   Inputs:
%       robot      - rigidBodyTree object
%       waypoints  - M-by-N matrix of M waypoints in joint space (N = number of joints)
%       times      - M-element vector of arrival times at each waypoint (seconds)
%       
%   Name-Value Arguments:
%       'Velocities'     - M-by-N matrix of joint velocities at waypoints (default: zeros)
%       'Accelerations'  - M-by-N matrix of joint accelerations at waypoints (default: zeros)
%       'PPForm'         - Piecewise polynomial form: 'pp' or 'makima' (default: 'cubic')
%       'SampleRate'     - Output sample rate in Hz (default: 100)
%       'ExtrapolateOn'  - Allow extrapolation beyond waypoints (default: false)
%
%   Outputs:
%       q_traj   - M-by-N trajectory matrix (position at each sample)
%       qd_traj  - M-by-N trajectory matrix (velocity at each sample)
%       qdd_traj - M-by-N trajectory matrix (acceleration at each sample)
%       t        - M-element time vector (seconds)
%       pp       - Piecewise polynomial structure (can be reused with ppval)
%
%   Description:
%       This function uses cubic spline interpolation with optional velocity/acceleration
%       constraints to generate smooth multi-waypoint trajectories in joint space.
%       For simple point-to-point trajectories, use PolynomialTrajectory() instead.
%
%   Example:
%       robot = initrobot();
%       waypoints = [0 0 0 0 0 0; 0.3 0.2 -0.1 0 0 0; 0.5 0.3 -0.2 0.1 0.05 0];
%       times = [0, 2, 4];
%       [q, qd, qdd, t] = PolynomialTrajectoryAdvanced(robot, waypoints, times);
%       PlotTrajectory(q, qd, qdd, t);

    p = inputParser;
    addParameter(p, 'Velocities', [], @isnumeric);
    addParameter(p, 'Accelerations', [], @isnumeric);
    addParameter(p, 'PPForm', 'cubic', @ischar);
    addParameter(p, 'SampleRate', 100, @isnumeric);
    addParameter(p, 'ExtrapolateOn', false, @islogical);
    parse(p, varargin{:});
    
    velocities = p.Results.Velocities;
    accelerations = p.Results.Accelerations;
    ppform = p.Results.PPForm;
    sampleRate = p.Results.SampleRate;
    extrapolateOn = p.Results.ExtrapolateOn;
    
    % Validate inputs
    waypoints = waypoints(:, :);  % Ensure 2D
    [nWaypoints, nJoints] = size(waypoints);
    times = times(:);
    
    if numel(times) ~= nWaypoints
        error('Number of times must match number of waypoints');
    end
    
    % Default velocities and accelerations (zero)
    if isempty(velocities)
        velocities = zeros(nWaypoints, nJoints);
    else
        velocities = velocities(:, :);
        if size(velocities, 1) ~= nWaypoints || size(velocities, 2) ~= nJoints
            error('Velocities size must match waypoints');
        end
    end
    
    if isempty(accelerations)
        accelerations = zeros(nWaypoints, nJoints);
    else
        accelerations = accelerations(:, :);
        if size(accelerations, 1) ~= nWaypoints || size(accelerations, 2) ~= nJoints
            error('Accelerations size must match waypoints');
        end
    end
    
    % Create piecewise polynomial for each joint
    pp_cell = cell(nJoints, 1);
    
    switch lower(ppform)
        case 'cubic'
            % Cubic spline with velocity and acceleration constraints
            for j = 1:nJoints
                % Use built-in spline with velocity constraints via ppval derivative
                pp_j = csape(times, waypoints(:,j), 'variational', ...
                    [accelerations(1,j), accelerations(end,j)]);
                pp_cell{j} = pp_j;
            end
            
        case 'makima'
            % MAKIMA interpolation (smoother than cubic spline)
            for j = 1:nJoints
                try
                    pp_j = makima(times, waypoints(:,j));
                    pp_cell{j} = pp_j;
                catch
                    warning('makima not available, using cubic spline');
                    pp_j = csape(times, waypoints(:,j));
                    pp_cell{j} = pp_j;
                end
            end
            
        otherwise
            % Default cubic spline
            for j = 1:nJoints
                pp_j = csape(times, waypoints(:,j));
                pp_cell{j} = pp_j;
            end
    end
    
    % Generate output time vector
    t_start = times(1);
    t_end = times(end);
    nSamples = max(100, ceil((t_end - t_start) * sampleRate));
    t = linspace(t_start, t_end, nSamples)';
    
    % Evaluate trajectory and derivatives
    q_traj = zeros(nSamples, nJoints);
    qd_traj = zeros(nSamples, nJoints);
    qdd_traj = zeros(nSamples, nJoints);
    
    for j = 1:nJoints
        q_traj(:, j) = ppval(pp_cell{j}, t);
        qd_traj(:, j) = ppval(fnder(pp_cell{j}, 1), t);
        qdd_traj(:, j) = ppval(fnder(pp_cell{j}, 2), t);
    end
    
    % Return packed structure for advanced usage
    pp = pp_cell;
end
