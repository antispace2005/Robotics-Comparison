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
    qdot = qdot(:);
    qd = qd(:);
    qdotd = qdotd(:);
    qddotd = qddotd(:);

    e = qd - q;
    edot = qdotd - qdot;

    n = numel(q);
    Kp = normalizeGain(Kp, n);
    Kd = normalizeGain(Kd, n);

    M = InertiaMatrix(robot, q);
    C = CoriolisCentrifugal(robot, q, qdot);
    G = GravityVector(robot, q);

    tau = M * (qddotd + Kd * edot + Kp * e) + C + G;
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
