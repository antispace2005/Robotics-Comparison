function [q, qd, qdd, pp, t] = QuinticPolynomialTrajectory(wayPoints, timePoints, sampleRate, varargin)
    % QuinticPolynomialTrajectory - Professional wrapper with Name-Value support
    %
    % Syntax:
    %   [q, qd, qdd, pp, t] = QuinticPolynomialTrajectory(wayPoints, timePoints, sampleRate, ...
    %                         'VelocityBoundaryCondition', V_matrix, ...
    %                         'AccelerationBoundaryCondition', A_matrix)

    % --- Input Validation & Timing ---
    if nargin < 3, error('At least 3 inputs required.'); end
    if size(timePoints, 1) > 1, timePoints = timePoints'; end
    
    if sampleRate < 2
        nSamples = round(sampleRate);
    else
        totalTime = timePoints(end) - timePoints(1);
        nSamples = max(2, round(totalTime * sampleRate) + 1);
    end
    t = linspace(timePoints(1), timePoints(end), nSamples)';
    
    % --- The Core Engine Call ---
    % Using varargin{:} allows you to pass both Vel and Accel BCs dynamically
    try
        [q, qd, qdd, pp] = quinticpolytraj(wayPoints, timePoints, t, varargin{:});
    catch ME
        rethrow(ME);
    end
    
    % --- Output Formatting ---
    if size(q, 1) < size(q, 2)
        q = q'; qd = qd'; qdd = qdd';
    end
end