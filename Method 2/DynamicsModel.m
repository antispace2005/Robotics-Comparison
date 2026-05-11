function [M, C, G, tau, bias] = DynamicsModel(robot, q, qdot, qddot)
%DynamicsModel  Compute robot dynamics terms and joint torques.
%
%   [M, C, G, tau, bias] = DynamicsModel(robot, q, qdot, qddot)
%
%   Inputs:
%       robot - rigidBodyTree object
%       q     - joint configuration (numeric vector or configuration struct)
%       qdot  - optional joint velocity vector
%       qddot - optional joint acceleration vector
%
%   Outputs:
%       M    - inertia matrix
%       C    - Coriolis and centrifugal vector
%       G    - gravity vector
%       tau  - total joint torque: M*qddot + C + G
%       bias - bias force vector: C + G

    if nargin < 3 || isempty(qdot)
        qdot = zeros(size(getJointVector(robot, q)));
    end
    if nargin < 4 || isempty(qddot)
        qddot = zeros(size(getJointVector(robot, q)));
    end

    qVec = getJointVector(robot, q);
    qdot = qdot(:);
    qddot = qddot(:);

    % Dynamics functions require DataFormat to be 'column' or 'row', not 'struct'
    origDataFormat = robot.DataFormat;
    if strcmp(origDataFormat, 'struct')
        robot.DataFormat = 'column';
    end

    M = massMatrix(robot, qVec);
    C = velocityProduct(robot, qVec, qdot);
    G = gravityTorque(robot, qVec);
    
    % Restore original DataFormat
    robot.DataFormat = origDataFormat;
    
    bias = C + G;
    tau = M * qddot + bias;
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
