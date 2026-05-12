function [tau, e, edot, M, C, G] = ComputedTorqueController(robot, q, qdot, qd, qdotd, qddotd, Kp, Kd)
%ComputedTorqueController  Computed-torque / inverse dynamics controller.
%
%   tau = ComputedTorqueController(robot, q, qdot, qd, qdotd, qddotd, Kp, Kd)
%
%   Implements:
%       tau = M(q) * (qddot_d + Kd*edot + Kp*e) + C(q,qdot)*qdot + g(q)
%
%   where:
%       e    = qd - q
%       edot = qdotd - qdot
%
%   Inputs:
%       robot   - rigidBodyTree object
%       q       - current joint position (numeric vector or config struct)
%       qdot    - current joint velocity (numeric vector)
%       qd      - desired joint position
%       qdotd   - desired joint velocity
%       qddotd  - desired joint acceleration
%       Kp      - proportional gain (scalar, vector, or matrix)
%       Kd      - derivative gain (scalar, vector, or matrix)
%
%   Outputs:
%       tau   - control torque
%       e     - position tracking error
%       edot  - velocity tracking error
%       M     - inertia matrix
%       C     - Coriolis/centrifugal vector
%       G     - gravity vector

    q = getJointVector(robot, q);
    % Keep q as row vector for dynamics functions
    if size(q, 1) > size(q, 2)
        q = q';  % Convert column to row
    end
    
    qdot = qdot(:);
    % Keep qdot as row vector for dynamics functions
    if size(qdot, 1) > size(qdot, 2)
        qdot = qdot';  % Convert column to row
    end
    
    qd = qd(:);
    qdotd = qdotd(:);
    qddotd = qddotd(:);

    % For error calculation and control law, convert to column vectors (needed for matrix math with gains)
    q_col = q(:);
    qdot_col = qdot(:);
    qd_col = qd(:);
    qdotd_col = qdotd(:);
    qddotd_col = qddotd(:);
    
    e = qd_col - q_col;
    edot = qdotd_col - qdot_col;

    n = numel(q);
    Kp = normalizeGain(Kp, n);
    Kd = normalizeGain(Kd, n);

    M = InertiaMatrix(robot, q);  % q is row vector (1x6)
    C = CoriolisCentrifugal(robot, q, qdot);  % q, qdot are row vectors
    G = GravityVector(robot, q);  % q is row vector

    tau = M * (qddotd_col + Kd * edot + Kp * e) + C(:) + G(:);
    
    % Ensure tau is returned as row vector (1x6) for forwardDynamics
    tau = reshape(tau, 1, 6);
end

function G = normalizeGain(G, n)
    if isscalar(G)
        G = G * eye(n);
    elseif isvector(G)
        G = diag(G(:));
    elseif ~isequal(size(G), [n n])
        error('Gain must be scalar, vector, or %dx%d matrix.', n, n);
    end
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
