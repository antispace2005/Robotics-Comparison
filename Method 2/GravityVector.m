function G = GravityVector(robot, q)
%GravityVector  Compute the gravity torque vector.
%
%   G = GravityVector(robot, q)
%
%   Inputs:
%       robot - rigidBodyTree object
%       q     - joint configuration (numeric vector or configuration struct)
%
%   Output:
%       G - gravity vector

    qVec = getJointVector(robot, q);
    
    % Ensure qVec is row vector for gravityTorque
    if size(qVec, 1) > size(qVec, 2)
        qVec = qVec';  % Convert column to row
    end
    
    % Dynamics functions require DataFormat to be 'column' or 'row', not 'struct'
    origDataFormat = robot.DataFormat;
    if strcmp(origDataFormat, 'struct')
        robot.DataFormat = 'column';
    end
    
    G = gravityTorque(robot, qVec);
    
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
