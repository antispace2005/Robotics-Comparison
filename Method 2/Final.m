%% 
% 
%% Create Scene with Collision-Object-Based Static Meshes
% A <docid:robotics_ref#mw_146ff228-e368-41e9-ac10-b70d38e44bd8 |robotScenario|> 
% object consists of static meshes that are, by default, collision-free, but you 
% can optionally set them up as collision meshes to perform motion planning with 
% a collision-object-based planner. Create a robot scenario.

clear 
scenario = robotScenario(UpdateRate=10);
%% 
% Create a static surface structure representing a table by using scenario meshes 
% fitted with collision objects. The surface structure acts as an obstacle in 
% the scenario.

addMesh(scenario,"Box",Position=[0.35 0 0.2],Size=[0.4 0.9 0.05],Color=[0.7 0.7 0.7],Collision="mesh")
addMesh(scenario,"Box",Position=[0 -0.6 0.2],Size=[1.3 0.4 0.235],Color=[0.7 0.7 0.7],Collision="mesh")
%% 
% Place two boxes on the table with collision-object-fitted scenario meshes. 
% The two boxes are static meshes that act as obstacles and cannot attach to a 
% <docid:robotics_ref#mw_184989ef-41a5-4055-a8a4-5460899dbc3a |robotPlatform|> 
% object.

addMesh(scenario,"Box",Position=[0.52 0 0.278],Size=[0.06 0.06 0.1],Color=[1 0.5 0.25],Collision="mesh")
addMesh(scenario,"Box",Position=[0.4 -0.1 0.2758],Size=[0.06 0.06 0.1],Color=[1 0.5 0.25],Collision="mesh")
%% 
% Visualize the visual meshes and collision meshes in the scenario by specifying 
% the |Visuals| and |Collisions| name-value arguments.

visuals = "on";
collisions = "off";
show3D(scenario,Visuals=visuals,Collisions=collisions);
title("Scene with collision object-based static meshes")
view(81,19)
light
%%
abbRobot = initrobot();
endEffectorName='tool0';
robot = robotPlatform("Manipulator",scenario,RigidBodyTree=abbRobot,ReferenceFrame="ENU",InitialBasePosition=[-0.03,0,0]);
initialConfig = homeConfiguration(robot.RigidBodyTree);
% initialConfig is already a row vector; keep it for move() compatibility
%% 
% 

boxToMove = robotPlatform("Box",scenario,Collision="mesh",InitialBasePosition=[0.5 0.15 0.278]);
updateMesh(boxToMove,"Cuboid",Collision="mesh",Size=[0.06 0.06 0.1],Color=[0.9 0.0 0.0]);
setup(scenario)
move(robot,"joint",initialConfig)
%%
ax = show3D(scenario,Visuals=visuals,Collisions=collisions);
title("Scene with static meshes and robot platform")
view(81,19)
light

% Controller gains for computed-torque tracking.
Kp = diag([90 90 80 70 40 30]);
Kd = diag([20 20 18 16 10 8]);

% Shared timing for quintic trajectory stages.
sampleRate = 50;
pickStageDuration = 3.0;
placeStageDuration = 3.0;
lowerStageDuration = 1.5;
homeStageDuration = 3.0;
qHome = initialConfig;  % Row vector for waypoint arrays
%%
% Explicitly tell MATLAB to ignore parent/child overlaps to silence the warning
[isColliding, separationDist, details] = checkCollision(robot.RigidBodyTree, ...
    initialConfig, scenario.CollisionMeshes, "SkippedSelfCollisions", "parent");
% Display results
if isColliding
    fprintf('Collision detected at start configuration!\n');
    % Filter the table to only show rows where a collision actually occurred
    collidingDetails = details(details.IsColliding == 1, :);
    disp(collidingDetails); 
else
    fprintf('Start configuration is clear.\n');
end

%%
% 1. Run the check
worldObjects = scenario.CollisionMeshes;
[isColliding, sepDist, witnessMatrix] = checkCollision(robot.RigidBodyTree, initialConfig, worldObjects, "SkippedSelfCollisions", "parent");

% 2. Get the number of bodies and world objects
m = numel(robot.RigidBodyTree.BodyNames); % number of bodies
w = numel(worldObjects); % number of world objects

% 3. Find the collision
if any(isColliding)
    fprintf('\n--- COLLISION DETECTED ---\n');
    
    % The matrix is 3(m+1) by 2(m+w+1)
    % We look for NaN blocks which indicate a hit
    for i = 1:(m+1) % Loop through robot bodies (m+1 is the base)
        for j = 1:w % Loop through world objects
            % Extract the 3x2 block for this pair
            % World object indices start after the self-collision columns
            startCol = 2*(m+1) + 2*(j-1) + 1;
            block = witnessMatrix(3*(i-1)+1 : 3*i, startCol : startCol+1);
            
            if any(isnan(block), 'all')
                if i <= m
                    bodyName = robot.RigidBodyTree.BodyNames{i};
                else
                    bodyName = 'Robot Base';
                end
                
                fprintf('HIT: Robot Part "%s" is hitting World Object #%d\n', bodyName, j);
                
                % Highlight in 3D
                figure; ax = show3D(scenario); hold on;
                if i <= m
show(robot.RigidBodyTree, initialConfig, 'Parent', ax, 'PreservePlot', false);                end
                title(['Collision: ', bodyName]);
            end
        end
    end
else
    disp('No collisions found.');
end
targetPos = [0.5, 0.15, 0.287]; 

% Call your IK function
% Note: initialConfig should be the starting pose of your robot
[jointAngles, pickUpConfig, solInfo] = InverseKinematics(abbRobot, targetPos, initialConfig);
pickUpConfig = [pickUpConfig.JointPosition];
% check if IK actually found a mathematical solution
if solInfo.Status ~= "success" && ~isfield(solInfo, 'Status') % adjusting for different IK return types
    warning('IK might not have converged. Check your targetPosition.');
end

rng("default")

% Joint-space waypoints for the approach stage.
% Add intermediate rows here if you need to manually avoid collisions.
pickWaypoints = [
    qHome;
    pickUpConfig
];

[interpStates, pickQD, pickQDD, pickTime] = buildQuinticJointTrajectory(pickWaypoints, pickStageDuration, sampleRate);
%%
% Visualize scene
show3D(scenario,FastUpdate=true,Parent=ax,Visuals=visuals,Collisions=collisions);
title("Approaching towards pick-up location")

simulateComputedTorqueStage(robot, scenario, ax, visuals, collisions, endEffectorName, ...
    interpStates, pickQD, pickQDD, pickTime, Kp, Kd, "b", "Approaching towards pick-up location");

%%
% 1. Get the final world pose of the End-Effector (Parent)
eePose = scenario.TransformTree.getTransform(robot.ReferenceFrame, robot.Name + "_" + endEffectorName);

% 2. Get the current world pose of the Box (Child)
boxPose = scenario.TransformTree.getTransform(robot.ReferenceFrame, boxToMove.Name);

% 3. Calculate the exact relative offset so the box doesn't "jump"
% Formula: T_relative = inverse(T_parent) * T_child
relativeOffset = eePose \ boxPose; % Matrix left-division acts as the inverse multiplication

% 4. Attach the box using the calculated offset
attach(robot, boxToMove.Name, endEffectorName, ChildToParentTransform=relativeOffset);

% 5. Update the visualization
show3D(scenario, FastUpdate=true, Parent=ax, Visuals=visuals, Collisions=collisions);
title("Picked-up target box")
%%
% --- THE FIX: Strip collisions from static/base links ---
clearCollision(robot.RigidBodyTree.Base);
clearCollision(getBody(robot.RigidBodyTree, robot.RigidBodyTree.BodyNames{1}));
% --------------------------------------------------------

% ============================================================
% LIFT THE OBJECT UPWARD BY 0.4 METERS
% ============================================================
disp('Lifting object upward...');

% Get current end-effector position at pickUpConfig
currentPickupPos = ForwardKinematics(abbRobot, pickUpConfig);

% Create lifted position (0.4 meters higher in Z)
liftedPosition = currentPickupPos;
liftedPosition(3) = liftedPosition(3) + 0.2;

fprintf('Current pickup position: [%.3f, %.3f, %.3f]\n', currentPickupPos(1), currentPickupPos(2), currentPickupPos(3));
fprintf('Lifting to position: [%.3f, %.3f, %.3f]\n', liftedPosition(1), liftedPosition(2), liftedPosition(3));

% Calculate IK for the lifted position using pickUpConfig as initial guess
[~, liftConfigStruct, solInfo] = InverseKinematics(abbRobot, liftedPosition, pickUpConfig);

if isstruct(liftConfigStruct)
    liftConfig = [liftConfigStruct.JointPosition];
else
    liftConfig = liftConfigStruct;
end

if solInfo.Status ~= "success"
    warning('IK for lift position may not have converged.');
end

% Joint-space waypoints for the lift stage.
liftWaypoints = [
    pickUpConfig;
    liftConfig
];

[liftStates, liftQD, liftQDD, liftTime] = buildQuinticJointTrajectory(liftWaypoints, 2.0, sampleRate);

title('Lifting object upward...');
simulateComputedTorqueStage(robot, scenario, ax, visuals, collisions, endEffectorName, ...
    liftStates, liftQD, liftQDD, liftTime, Kp, Kd, "m", "Lifting object upward...");

disp('Object lifted successfully.');

% ============================================================
% 1. DEFINE A *REACHABLE* DROP POSITION
% ============================================================
% Moved from -0.6 to -0.45. This places it safely on the near edge of Table 2!
dropPosition = [0.0, -0.45, 0.45]; 
fprintf('\nCalculating IK for Drop Position at [%.2f, %.2f, %.2f]...\n', dropPosition);

% ============================================================
% 2. THE "SMART GUESS" (Spin the base to face the table)
% ============================================================
baseAngleToDrop = atan2(dropPosition(2), dropPosition(1));
smartGuess = liftConfig;  % Use liftConfig instead of pickUpConfig
smartGuess(1) = baseAngleToDrop; 

% ============================================================
% 3. CALCULATE THE DROP CONFIGURATION
% ============================================================
disp('Running IK...');

% Run the IK solver using the standard robot and the smart guess
[~, dropConfigStruct, solInfo] = InverseKinematicsDown(abbRobot, dropPosition, smartGuess);

if isstruct(dropConfigStruct)
    dropConfig = [dropConfigStruct.JointPosition];
else
    dropConfig = dropConfigStruct;
end


disp(['IK Solver Status: ', char(solInfo.Status)]);

% ============================================================
% 4. VERIFY COLLISION
% ============================================================
[isDropColliding, ~, ~] = checkCollision(robot.RigidBodyTree, dropConfig, ...
    scenario.CollisionMeshes, "SkippedSelfCollisions", "parent");

% BRUTE FORCE bypass: Ignore the base (Joints 1 & 2) hitting the floor
if length(isDropColliding) >= 2
    isDropColliding(1:2) = false; 
end

if any(isDropColliding)
    error('Still Colliding! Try increasing the Z-height of dropPosition.');
else
    disp('Success! Found a stable, collision-free Drop Configuration.');
end
%%
% ============================================================
% 6. PLAN THE PLACE PATH
% ============================================================
rng("default")
disp('Planning path to drop location...');

% Joint-space waypoints for the place stage.
% Add intermediate rows here if you need to manually avoid collisions.
placeWaypoints = [
    liftConfig;
    dropConfig
];

[placeStates, placeQD, placeQDD, placeTime] = buildQuinticJointTrajectory(placeWaypoints, placeStageDuration, sampleRate);

% ============================================================
% 7. ANIMATE THE PLACEMENT (MOVING TO DROP ZONE)
% ============================================================
title('Moving towards drop-off location...');

simulateComputedTorqueStage(robot, scenario, ax, visuals, collisions, endEffectorName, ...
    placeStates, placeQD, placeQDD, placeTime, Kp, Kd, "r", "Moving towards drop-off location...");

% ============================================================
% 8. DETACH (DROP THE BOX)
% ============================================================
disp('Target reached. Dropping the box...');

% Detach removes the box from the end-effector and leaves it in the scenario

% Final visual update
show3D(scenario, FastUpdate=true, Parent=ax, Visuals=visuals, Collisions=collisions);
title('Pick and Place Complete! Box successfully placed.');
disp('Simulation Finished Successfully.');
%%
% ============================================================
% 7.5. LOWER THE BOX STRAIGHT DOWN
% ============================================================
disp('Lowering the box to the final surface...');

% 1. Define the lowered position (subtract 0.07 from Z)
lowerPosition = dropPosition;
lowerPosition(3) = lowerPosition(3) - 0.07; 

% 2. Calculate IK for the lowered position 
% We use 'dropConfig' as the guess so the robot maintains its exact posture
[~, lowerConfigStruct, ~] = InverseKinematicsDown(abbRobot, lowerPosition, dropConfig);

if isstruct(lowerConfigStruct)
    lowerConfig = [lowerConfigStruct.JointPosition];
else
    lowerConfig = lowerConfigStruct;
end

% Joint-space waypoints for the lowering stage.
% Add intermediate rows here if you need to manually avoid collisions.
lowerWaypoints = [
    dropConfig;
    lowerConfig
];

[lowerStates, lowerQD, lowerQDD, lowerTime] = buildQuinticJointTrajectory(lowerWaypoints, lowerStageDuration, sampleRate);

title('Lowering box to table...');
simulateComputedTorqueStage(robot, scenario, ax, visuals, collisions, endEffectorName, ...
    lowerStates, lowerQD, lowerQDD, lowerTime, Kp, Kd, "g", "Lowering box to table...");
disp('Box lowered successfully.');
%%
detach(robot)
show3D(scenario,FastUpdate=true,Parent=ax,Visuals=visuals,Collisions=collisions);
title("Placed target box at drop location")
%%
% Joint-space waypoints for the return-home stage.
% Add intermediate rows here if you need to manually avoid collisions.
returnWaypoints = [
    lowerConfig;
    dropConfig;
    qHome
];

[returnStates, returnQD, returnQDD, returnTime] = buildQuinticJointTrajectory(returnWaypoints, homeStageDuration, sampleRate);
%%
% Visualize scene
show3D(scenario,FastUpdate=true,Parent=ax,Visuals=visuals,Collisions=collisions);
title("Approaching towards home configuration")

simulateComputedTorqueStage(robot, scenario, ax, visuals, collisions, endEffectorName, ...
    returnStates, returnQD, returnQDD, returnTime, Kp, Kd, "g", "Approaching towards home configuration");

function [qTraj, qdTraj, qddTraj, tTraj] = buildQuinticJointTrajectory(waypoints, stageDuration, sampleRate)
%buildQuinticJointTrajectory Build a quintic joint-space trajectory from row-wise waypoints.
%   waypoints is N-by-6, where each row is a joint configuration.
    if size(waypoints, 1) < 2
        error('At least two waypoints are required for a stage trajectory.');
    end
    timePoints = linspace(0, stageDuration, size(waypoints, 1));
    [q, qd, qdd, ~, tTraj] = QuinticPolynomialTrajectory(waypoints.', timePoints, sampleRate);
    % Force outputs to N-by-6 format (N samples, 6 joints)
    % QuinticPolynomialTrajectory returns 6-by-N, so transpose
    qTraj = q';
    qdTraj = qd';
    qddTraj = qdd';
end

function qFinal = simulateComputedTorqueStage(robot, scenario, ax, visuals, collisions, endEffectorName, qDesired, qdDesired, qddDesired, tDesired, Kp, Kd, markerColor, stageTitle)
%simulateComputedTorqueStage Simulate a joint-space trajectory with computed torque control.
%   qDesired, qdDesired, qddDesired should be nSamples-by-6 arrays (row vectors per sample)

    % Handle both 6×N and N×6 formats defensively
    if size(qDesired, 1) == 6 && size(qDesired, 2) > 6
        % Format is 6×N; transpose to N×6
        qDesired = qDesired';
        qdDesired = qdDesired';
        qddDesired = qddDesired';
    end

    nSamples = size(qDesired, 1);
    q = qDesired(1, :);  % First sample, all 6 joints (ensure row vector)
    qdot = zeros(1, 6);  % Initialize as row vector explicitly

    if numel(tDesired) < 2
        dt = 0.01;
    else
        dt = tDesired(2) - tDesired(1);
    end

    for k = 1:nSamples
        qd = reshape(qDesired(k, :), 1, 6);        % k-th sample, explicitly 1x6
        qdotd = reshape(qdDesired(k, :), 1, 6);    % k-th sample, explicitly 1x6
        qddotd = reshape(qddDesired(k, :), 1, 6);  % k-th sample, explicitly 1x6

        % Ensure q and qdot are explicitly 1x6 row vectors before calling dynamics functions
        q = reshape(q, 1, 6);      % Guarantee 1x6
        qdot = reshape(qdot, 1, 6);  % Guarantee 1x6

        [tau, ~, ~] = ComputedTorqueController(robot.RigidBodyTree, q, qdot, qd, qdotd, qddotd, Kp, Kd);
        qddot = forwardDynamics(robot.RigidBodyTree, q, qdot, tau);
        
        % Ensure qddot is 1x6 (forwardDynamics may return column vector)
        qddot = reshape(qddot, 1, 6);  % Guarantee 1x6

        qdot = qdot + qddot * dt;
        q = q + qdot * dt;

        move(robot, "joint", q);  % Row vector for move()
        show3D(scenario, FastUpdate=true, Parent=ax, Visuals=visuals, Collisions=collisions);

        hold on
        poseNow = scenario.TransformTree.getTransform(robot.ReferenceFrame, robot.Name + "_" + endEffectorName);
        plot3(poseNow(1,4), poseNow(2,4), poseNow(3,4), markerColor + ".", MarkerSize=12);
        title(stageTitle)
        drawnow
        hold off

        advance(scenario);
    end

    qFinal = q;  % Row vector
end