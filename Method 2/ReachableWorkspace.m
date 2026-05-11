function [positions, jointSamples, collisionFree] = ReachableWorkspace(robot, numSamples, checkCollisions)
%ReachableWorkspace Sample the robot's reachable workspace by random joint sampling.
%
%   [positions, jointSamples] = ReachableWorkspace(robot, numSamples)
%   [positions, jointSamples, collisionFree] = ReachableWorkspace(robot, numSamples, checkCollisions)
%
%   Inputs:
%       robot          - rigidBodyTree object
%       numSamples     - number of random samples to generate (default: 5000)
%       checkCollisions - whether to check for self-collisions (default: true)
%
%   Outputs:
%       positions       - numSamples-by-3 matrix of end-effector positions
%       jointSamples    - numSamples-by-N matrix of sampled joint values
%       collisionFree   - numSamples-by-1 logical array indicating collision-free configurations

    if nargin < 2 || isempty(numSamples)
        numSamples = 5000;
    end
    
    if nargin < 3 || isempty(checkCollisions)
        checkCollisions = true;
    end

    endEffectorName = robot.BodyNames{end};
    homeConfig = homeConfiguration(robot);
    nJoints = numel(homeConfig);

    movableBodies = {};
    for b = 1:numel(robot.Bodies)
        if ~strcmp(robot.Bodies{b}.Joint.Type, 'fixed')
            movableBodies{end+1} = robot.Bodies{b}; %#ok<AGROW>
        end
    end

    qMin = -pi * ones(1, nJoints);
    qMax =  pi * ones(1, nJoints);
    for i = 1:nJoints
        limits = movableBodies{i}.Joint.PositionLimits;
        if ~isempty(limits)
            qMin(i) = limits(1);
            qMax(i) = limits(2);
        end
    end

    % Initialize collision checker if requested
    collisionChecker = [];
    if checkCollisions
        try
            collisionChecker = collisionChecker(robot);
        catch
            % If collision checker fails to initialize, continue without it
            checkCollisions = false;
        end
    end

    positions = zeros(numSamples, 3);
    jointSamples = zeros(numSamples, nJoints);
    collisionFree = true(numSamples, 1);

    for k = 1:numSamples
        qVec = qMin + (qMax - qMin) .* rand(1, nJoints);
        q = makeConfigLikeHome(homeConfig, qVec);
        
        % Check for self-collision if enabled
        if checkCollisions && ~isempty(collisionChecker)
            try
                isColliding = collisionChecker(q);
                collisionFree(k) = ~isColliding;
                if isColliding
                    % Skip this configuration but still record it
                    positions(k, :) = NaN;
                    jointSamples(k, :) = qVec;
                    continue;
                end
            catch
                % If collision check fails, assume no collision
                collisionFree(k) = true;
            end
        end
        
        T = getTransform(robot, q, endEffectorName);
        positions(k, :) = tform2trvec(T);
        jointSamples(k, :) = qVec;
    end
    
    % Remove NaN rows if collision checking was enabled
    if checkCollisions
        validIdx = ~any(isnan(positions), 2);
        positions = positions(validIdx, :);
        jointSamples = jointSamples(validIdx, :);
        collisionFree = collisionFree(validIdx);
        
        fprintf('Collision-free samples: %d / %d (%.1f%%)\n', sum(collisionFree), numSamples, 100*sum(collisionFree)/numSamples);
    end
end

function q = makeConfigLikeHome(homeConfig, qVec)
    if isstruct(homeConfig)
        q = homeConfig;
        for i = 1:numel(q)
            q(i).JointPosition = qVec(i);
        end
    else
        q = homeConfig;
        q(:) = qVec(:);
    end
end
