function C = CoriolisCentrifugal(robot, q, qdot)
%CoriolisCentrifugal  Compute Coriolis and centrifugal terms.
%
%   C = CoriolisCentrifugal(robot, q, qdot)
%
%   Inputs:
%       robot - rigidBodyTree object
%       q     - joint configuration (numeric vector or configuration struct)
%       qdot  - joint velocity vector
%
%   Output:
%       C - Coriolis and centrifugal vector

    qVec = getJointVector(robot, q);
    qdot = qdot(:);
    
    % Dynamics functions require DataFormat to be 'column' or 'row', not 'struct'
    origDataFormat = robot.DataFormat;
    if strcmp(origDataFormat, 'struct')
        robot.DataFormat = 'column';
    end
    
    C = velocityProduct(robot, qVec, qdot);
    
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
