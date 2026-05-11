function [solutions, solutionConfigs, solutionInfo] = InverseKinematicsMultiple(robot, targetPosition, initialGuesses, tolerance)
    % InverseKinematicsMultiple - Finds multiple IK solutions using different seeds
    %
    % Syntax:
    %   solutions = InverseKinematicsMultiple(robot, targetPosition)
    %   [solutions, solutionConfigs, solutionInfo] = InverseKinematicsMultiple(...)
    %
    % Input:
    %   robot          - rigidBodyTree object
    %   targetPosition - 1x3 or 3x1 desired end-effector position [x y z]
    %   initialGuesses - optional cell array of configuration vectors/structs
    %   tolerance      - optional uniqueness tolerance in radians (default: 1e-3)
    %
    % Output:
    %   solutions       - NxM matrix of unique joint-angle solutions
    %   solutionConfigs - 1xN cell array of configuration structs
    %   solutionInfo    - 1xN cell array of solver info structs

    targetPosition = targetPosition(:)';
    if nargin < 4 || isempty(tolerance)
        tolerance = 1e-3;
    end

    endEffectorName = robot.BodyNames{end};
    homeConfig = homeConfiguration(robot);
    nJoints = numel(homeConfig);
    homeIsStruct = isstruct(homeConfig);

    % Collect only movable bodies/joints in tree order (skip fixed base/tool).
    movableBodies = {};
    for b = 1:numel(robot.Bodies)
        if ~strcmp(robot.Bodies{b}.Joint.Type, 'fixed')
            movableBodies{end+1} = robot.Bodies{b}; %#ok<AGROW>
        end
    end

    % Position-only IK usually exposes more than one valid configuration
    % for the same tool location.
    targetPose = eye(4);
    targetPose(1:3,4) = targetPosition(:);

    % Solve using the real robot limits; returned solutions must stay within
    % the physical joint bounds.
    ik = inverseKinematics('RigidBodyTree', robot);
    weights = [0 0 0 1 1 1];

    if nargin < 3 || isempty(initialGuesses)
        initialGuesses = {};
    end

    if ~iscell(initialGuesses)
        initialGuesses = {initialGuesses};
    end

    % Generate a wider seed set to discover elbow-up / elbow-down / wrist-flip branches.
    initialGuesses{end+1} = homeConfig;

    % Use joint limits if available; otherwise fall back to +/- pi.
    qMin = -pi * ones(1, nJoints);
    qMax =  pi * ones(1, nJoints);
    for i = 1:nJoints
        limits = movableBodies{i}.Joint.PositionLimits;
        if ~isempty(limits)
            qMin(i) = limits(1);
            qMax(i) = limits(2);
        end
    end

    seedMatrix = [
        qMin;
        qMax;
        zeros(1, nJoints);
        0.5 * qMin + 0.5 * qMax;
        [qMin(1), qMax(2:end)];
        [qMax(1), qMin(2:end)];
        [qMin(1), qMin(2), qMax(3:end)];
        [qMax(1), qMax(2), qMin(3:end)]
    ];

    for r = 1:size(seedMatrix, 1)
        qk = homeConfig;
        for i = 1:nJoints
            qk(i).JointPosition = seedMatrix(r, i);
        end
        initialGuesses{end+1} = qk; %#ok<AGROW>
    end

    for k = 1:20
        qk = homeConfig;
        randSeed = qMin + (qMax - qMin) .* rand(1, nJoints);
        for i = 1:nJoints
            qk(i).JointPosition = randSeed(i);
        end
        initialGuesses{end+1} = qk; %#ok<AGROW>
    end

    solutions = [];
    solutionConfigs = {};
    solutionInfo = {};

    for k = 1:numel(initialGuesses)
        seed = initialGuesses{k};
        if isnumeric(seed)
            if numel(seed) ~= nJoints
                error('Each numeric initial guess must have %d joint values.', nJoints);
            end
            seed = seed(:)';
            seed = min(max(seed, qMin), qMax);
            if homeIsStruct
                q0 = homeConfig;
                for i = 1:numel(q0)
                    q0(i).JointPosition = seed(i);
                end
                seed = q0;
            else
                seed = seed(:);
            end
        else
            if homeIsStruct
                for i = 1:numel(seed)
                    seed(i).JointPosition = min(max(seed(i).JointPosition, qMin(i)), qMax(i));
                end
            else
                seed = min(max(seed(:).', qMin), qMax);
                seed = seed(:);
            end
        end

        [candidateSol, candidateInfo] = ik(endEffectorName, targetPose, weights, seed);
        if homeIsStruct
            candidateVec = [candidateSol.JointPosition];
        else
            candidateVec = candidateSol(:).';
        end
        candidateVec = candidateVec(:).';

        % Keep only solutions that actually hit the target position closely.
        candidateT = getTransform(robot, candidateSol, endEffectorName);
        positionError = norm(candidateT(1:3,4) - targetPosition(:));
        if positionError > 1e-3
            continue;
        end

        % Reject solutions outside the real joint limits.
        if any(candidateVec(:).' < qMin - tolerance) || any(candidateVec(:).' > qMax + tolerance)
            continue;
        end

        if isempty(solutions)
            isNew = true;
        else
            diffs = abs(solutions - candidateVec);
            isNew = all(max(diffs, [], 2) > tolerance);
        end

        if isNew
            solutions = [solutions; candidateVec]; %#ok<AGROW>
            solutionConfigs{end+1} = candidateSol; %#ok<AGROW>
            solutionInfo{end+1} = candidateInfo; %#ok<AGROW>
        end
    end

end
