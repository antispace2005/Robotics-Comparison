function [jointAngles, configSol, solInfo] = InverseKinematics(robot, targetPosition, initialGuess)
    % InverseKinematics - Solves for joint angles that reach a desired tool position
    %
    % Syntax:
    %   jointAngles = InverseKinematics(robot, targetPosition)
    %   [jointAngles, configSol, solInfo] = InverseKinematics(robot, targetPosition, initialGuess)
    %
    % Input:
    %   robot          - rigidBodyTree object
    %   targetPosition - 1x3 or 3x1 desired end-effector position [x y z]
    %   initialGuess   - optional starting configuration (vector or configuration struct)
    %
    % Output:
    %   jointAngles    - Nx1 vector of joint angles in radians
    %   configSol      - configuration structure returned by inverseKinematics
    %   solInfo        - solver information structure

    targetPosition = targetPosition(:)';

    % Use end-effector as the last body in the tree
    endEffectorName = robot.BodyNames{end};

    % Preserve the home orientation to make the solution more stable
    homeConfig = homeConfiguration(robot);
    homeT = getTransform(robot, homeConfig, endEffectorName);
    targetPose = eye(4);
    targetPose(1:3, 1:3) = homeT(1:3, 1:3);
    targetPose(1:3, 4) = targetPosition(:);

    % Create inverse kinematics solver
    ik = inverseKinematics('RigidBodyTree', robot);
    weights = [1 1 1 0.1 0.1 0.1];

    % Build a list of initial guesses to avoid returning the home pose when
    % the solver gets stuck in a local minimum.
    guessList = {};
    if nargin >= 3 && ~isempty(initialGuess)
        if isnumeric(initialGuess)
            q0 = homeConfig;
            if numel(initialGuess) ~= numel(q0)
                error('Initial guess must have %d joint values.', numel(q0));
            end
            for i = 1:numel(q0)
                q0(i).JointPosition = initialGuess(i);
            end
            guessList{end+1} = q0;
        else
            guessList{end+1} = initialGuess;
        end
    end

    guessList{end+1} = homeConfig;

    % Add a few perturbed guesses for robustness
    nJoints = numel(homeConfig);
    for k = 1:3
        qk = homeConfig;
        perturb = 0.15 * randn(1, nJoints);
        for i = 1:nJoints
            qk(i).JointPosition = perturb(i);
        end
        guessList{end+1} = qk;
    end

    bestError = inf;
    configSol = homeConfig;
    solInfo = struct('Status', 'failed');

    for k = 1:numel(guessList)
        [candidateSol, candidateInfo] = ik(endEffectorName, targetPose, weights, guessList{k});
        candidateT = getTransform(robot, candidateSol, endEffectorName);
        candidateError = norm(candidateT(1:3, 4) - targetPosition(:));

        if candidateError < bestError
            bestError = candidateError;
            configSol = candidateSol;
            solInfo = candidateInfo;
        end
    end

    % Return joint angles as a vector
    jointAngles = [configSol.JointPosition]';
end
