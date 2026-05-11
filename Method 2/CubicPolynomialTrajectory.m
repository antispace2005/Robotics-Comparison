function [q, qd, qdd, pp, t] = CubicPolynomialTrajectory(wayPoints, timePoints, sampleRate, varargin)
    % CubicPolynomialTrajectory - Professional wrapper with Name-Value support
    %
    % Syntax:
    %   [q, qd, qdd, pp, t] = CubicPolynomialTrajectory(wayPoints, timePoints, sampleRate, ...
    %                         'VelocityBoundaryCondition', V_matrix)
    
    % --- Input Validation & Setup ---
    if nargin < 3
        error('CubicPolynomialTrajectory:InsufficientInputs', 'At least 3 inputs required.');
    end
    
    if size(timePoints, 1) > 1, timePoints = timePoints'; end
    
    % --- Timing Logic ---
    if sampleRate < 2
        nSamples = round(sampleRate);
    else
        totalTime = timePoints(end) - timePoints(1);
        nSamples = max(2, round(totalTime * sampleRate) + 1);
    end
    t = linspace(timePoints(1), timePoints(end), nSamples)';
    
    % --- The Core Engine Call ---
    % 'varargin{:}' catches any extra arguments and passes them to cubicpolytraj
    try
        [q, qd, qdd, pp] = cubicpolytraj(wayPoints, timePoints, t, varargin{:});
    catch ME
        rethrow(ME);
    end
    
    % --- Output Formatting ---
    % Transpose to m x n (Samples x DOF) to make plotting standard
    if size(q, 1) < size(q, 2)
        q = q'; qd = qd'; qdd = qdd';
    end
end