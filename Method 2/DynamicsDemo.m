function DynamicsDemo(robot, q, qdot, qddot)
%DynamicsDemo  Example usage of the dynamics functions.
%
%   DynamicsDemo(robot, q)
%   DynamicsDemo(robot, q, qdot, qddot)
%
%   If qdot or qddot are omitted, they default to zero vectors.

    if nargin < 2
        error('Provide robot and a joint configuration q.');
    end
    if nargin < 3 || isempty(qdot)
        qdot = zeros(size(q(:)));
    end
    if nargin < 4 || isempty(qddot)
        qddot = zeros(size(q(:)));
    end

    [M, C, G, tau, bias] = DynamicsModel(robot, q, qdot, qddot);

    fprintf('\n=== Dynamics Results ===\n');
    disp('Inertia matrix M:');
    disp(M);
    disp('Coriolis/Centrifugal vector C:');
    disp(C);
    disp('Gravity vector G:');
    disp(G);
    disp('Bias vector (C + G):');
    disp(bias);
    disp('Total torque tau = M*qddot + C + G:');
    disp(tau);
end
