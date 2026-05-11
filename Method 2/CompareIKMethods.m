function CompareIKMethods(robot, targetPosition)
%CompareIKMethods  Compare analytical vs numerical IK solutions
%
%   CompareIKMethods(robot, targetPosition)
%
%   Inputs:
%       robot          - rigidBodyTree
%       targetPosition - 1x3 desired end-effector position

    targetPosition = targetPosition(:).';
    eeName = robot.BodyNames{end};
    
    % Convert position to homogeneous transform
    homeConfig = homeConfiguration(robot);
    homeT = getTransform(robot, homeConfig, eeName);
    targetPose = eye(4);
    targetPose(1:3,1:3) = homeT(1:3,1:3);
    targetPose(1:3,4) = targetPosition(:);

    fprintf('\n========== IK METHOD COMPARISON ==========\n');
    fprintf('Target Position: [%.4f %.4f %.4f]\n\n', targetPosition);

    % Method 1: Numerical IK
    fprintf('--- NUMERICAL IK (InverseKinematics) ---\n');
    try
        tic;
        [numSolutions, ~, ~] = InverseKinematicsMultiple(robot, targetPosition);
        numTime = toc;
        
        if ~isempty(numSolutions)
            fprintf('Found %d solution(s) in %.4f seconds\n\n', size(numSolutions,1), numTime);
            for i = 1:size(numSolutions,1)
                fkCheck = ForwardKinematics(robot, numSolutions(i,:));
                posError = norm(fkCheck(:)' - targetPosition);
                fprintf('  Solution %d: error = %.6f\n', i, posError);
            end
        else
            fprintf('No solutions found.\n');
        end
    catch ME
        fprintf('Error: %s\n', ME.message);
    end

    % Method 2: Analytical IK
    fprintf('\n--- ANALYTICAL IK (analyticalInverseKinematics) ---\n');
    try
        tic;
        [analyticSolutions, ~, ~] = AnalyticalInverseKinematics(robot, targetPose);
        analyticTime = toc;
        
        if ~isempty(analyticSolutions)
            fprintf('Found %d solution(s) in %.4f seconds\n\n', size(analyticSolutions,1), analyticTime);
            for i = 1:size(analyticSolutions,1)
                fkCheck = ForwardKinematics(robot, analyticSolutions(i,:));
                posError = norm(fkCheck(:)' - targetPosition);
                fprintf('  Solution %d: error = %.6f\n', i, posError);
            end
        else
            fprintf('No solutions found or method not supported for this robot.\n');
        end
    catch ME
        fprintf('Not available: %s\n', ME.message);
    end

    fprintf('\n========================================\n\n');
end
