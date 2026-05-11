function [dexterousPositions, dexterousJointSamples, manipulabilityValues, dexterousMask, allPositions, allJointSamples] = DexterousWorkspace(robot, numSamples, manipulabilityThreshold)
%DexterousWorkspace Sample the dexterous workspace using manipulability.
%
%   [dexterousPositions, dexterousJointSamples, manipulabilityValues, ...
%       dexterousMask, allPositions, allJointSamples] = DexterousWorkspace(...)
%
%   Inputs:
%       robot                  - rigidBodyTree object
%       numSamples             - number of random samples (default: 5000)
%       manipulabilityThreshold - minimum manipulability to be considered dexterous
%                                (default: 1e-3)
%
%   Outputs:
%       dexterousPositions     - positions that satisfy the threshold
%       dexterousJointSamples  - corresponding joint samples
%       manipulabilityValues   - manipulability for every sample
%       dexterousMask          - logical mask for dexterous samples
%       allPositions           - all sampled positions
%       allJointSamples        - all sampled joint samples

    if nargin < 2 || isempty(numSamples)
        numSamples = 5000;
    end
    if nargin < 3 || isempty(manipulabilityThreshold)
        manipulabilityThreshold = 1e-3;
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

    allPositions = zeros(numSamples, 3);
    allJointSamples = zeros(numSamples, nJoints);
    manipulabilityValues = zeros(numSamples, 1);
    dexterousMask = false(numSamples, 1);

    for k = 1:numSamples
        qVec = qMin + (qMax - qMin) .* rand(1, nJoints);
        q = makeConfigLikeHome(homeConfig, qVec);

        T = getTransform(robot, q, endEffectorName);
        allPositions(k, :) = tform2trvec(T);
        allJointSamples(k, :) = qVec;

        J = geometricJacobian(robot, q, endEffectorName);
        if size(J,1) == size(J,2)
            manip = abs(det(J));
        else
            manip = sqrt(det(J * J'));
        end

        manipulabilityValues(k) = manip;
        dexterousMask(k) = manip >= manipulabilityThreshold;
    end

    dexterousPositions = allPositions(dexterousMask, :);
    dexterousJointSamples = allJointSamples(dexterousMask, :);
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
