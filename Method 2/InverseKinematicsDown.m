function [jointAngles, configSol, solInfo] = InverseKinematicsDown(robot, targetPosition, initialGuess)
    % Modified to point the tool0 Z-axis straight down
    targetPosition = targetPosition(:)';
    endEffectorName = robot.BodyNames{end};
    
    % --- ORIENTATION LOGIC: POINTING DOWN ---
    % Standard "Down" orientation: 
    % X_tool = X_world, Y_tool = -Y_world, Z_tool = -Z_world (pointing down)
    % This rotation matrix represents looking at the floor:
% ---------------------------------------------------------
% NEW ORIENTATION: X-Axis points Down
% ---------------------------------------------------------
% Column 1 (Local X) -> World -Z (Pointing Down)
% Column 2 (Local Y) -> World +Y (Pointing Left)
% Column 3 (Local Z) -> World +X (Pointing Forward)
% ---------------------------------------------------------
downRotation = [ 0,  0,  1; 
                  0,  1,  0; 
                 -1,  0,  0];
    
    targetPose = eye(4);
    targetPose(1:3, 1:3) = downRotation;
    targetPose(1:3, 4) = targetPosition(:);
    % ----------------------------------------

    ik = inverseKinematics('RigidBodyTree', robot);
    % IMPORTANT: Increase weights for orientation (first 3) to 1 to force it down
    weights = [1 1 1 1 1 1]; 

    homeConfig = homeConfiguration(robot);
    guessList = {};
    if nargin >= 3 && ~isempty(initialGuess)
        if isnumeric(initialGuess)
            q0 = homeConfig;
            for i = 1:numel(q0), q0(i).JointPosition = initialGuess(i); end
            guessList{end+1} = q0;
        else
            guessList{end+1} = initialGuess;
        end
    end
    guessList{end+1} = homeConfig;

    % Add a specific "Elbow Up" guess to avoid self-collisions
    elbowUp = homeConfig;
    if numel(elbowUp) >= 2, elbowUp(2).JointPosition = -0.5; end
    guessList{end+1} = elbowUp;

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
    jointAngles = [configSol.JointPosition]';
end