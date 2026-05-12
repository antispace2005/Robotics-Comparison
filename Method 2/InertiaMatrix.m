function M = InertiaMatrix(robot, q)
%InertiaMatrix  Compute the robot inertia matrix.
%
%   M = InertiaMatrix(robot, q)
%
%   Inputs:
%       robot - rigidBodyTree object
%       q     - joint configuration (numeric vector or configuration struct)
%
%   Output:
%       M - inertia matrix

    qVec = getJointVector(robot, q);
    
    % Dynamics functions require DataFormat to be 'column' or 'row', not 'struct'
    origDataFormat = robot.DataFormat;
    if strcmp(origDataFormat, 'struct')
        robot.DataFormat = 'column';
    end
    
    % massMatrix expects row vector (1xN), so transpose if column vector
    if size(qVec, 1) > size(qVec, 2)
        qVec = qVec';  % Convert column to row vector
    end
    
    M = massMatrix(robot, qVec);
    
    % Restore original DataFormat
    robot.DataFormat = origDataFormat;
end

function qVec = getJointVector(robot, q)
    homeCfg = homeConfiguration(robot);
    if isstruct(homeCfg)
        if isnumeric(q)
            q = q(:).';
            if numel(q) ~= numel(homeCfg)
                error('Expected %d joint values, got %d.', numel(homeCfg), numel(q));
            end
            qVec = q(:);
        else
            qVec = [q.JointPosition]';
        end
    else
        qVec = q(:);
    end
end
