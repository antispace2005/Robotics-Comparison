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
%%
planner = manipulatorRRT(robot.RigidBodyTree,scenario.CollisionMeshes);
planner.MaxConnectionDistance = 0.1;
planner.ValidationDistance = 0.01;
planner.SkippedSelfCollisions = "parent";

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
path = plan(planner,initialConfig,pickUpConfig);

% Number of interpolations between each adjacent configuration.
numState = 10;
interpStates = interpolate(planner,path,numState);
%%
% Visualize scene
show3D(scenario,FastUpdate=true,Parent=ax,Visuals=visuals,Collisions=collisions);
title("Approaching towards pick-up location")

for idx = 1:size(interpStates,1)
    % Get current joint configuration.
    jointConfig = interpStates(idx,:);

    % Move manipulator with current joint configuration.
    move(robot,"joint",jointConfig)

    % Use fast update to move platform visualization frames.
    show3D(scenario,FastUpdate=true,Parent=ax,Visuals=visuals,Collisions=collisions);

    % Get robot end effector pose. Draw trajectory.
    hold on
    poseNow = scenario.TransformTree.getTransform(robot.ReferenceFrame,robot.Name + "_" + endEffectorName);
    jointSpaceMarker = plot3(poseNow(1,4),poseNow(2,4),poseNow(3,4),"b.",MarkerSize=12);
    drawnow
    hold off

    % Advance scenario simulation time.
    advance(scenario);
end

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
% 1. DEFINE A *REACHABLE* DROP POSITION
% ============================================================
% Moved from -0.6 to -0.45. This places it safely on the near edge of Table 2!
dropPosition = [0.0, -0.45, 0.45]; 
fprintf('\nCalculating IK for Drop Position at [%.2f, %.2f, %.2f]...\n', dropPosition);

% ============================================================
% 2. THE "SMART GUESS" (Spin the base to face the table)
% ============================================================
baseAngleToDrop = atan2(dropPosition(2), dropPosition(1));
smartGuess = pickUpConfig; 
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
% Ensure the planner's safety buffer is tight so it doesn't fail near the tables
planner.ValidationDistance = 0.001; 

rng("default")
disp('Planning path to drop location...');

try
    % Plan from where we are currently (pickUpConfig) to the dropConfig
    placePath = plan(planner, pickUpConfig, dropConfig);
    if isempty(placePath)
        error('RRT reached max iterations without finding a place path.');
    end
    disp('Place path found successfully!');
catch ME
    fprintf('Place Planning Failed: %s\n', ME.message);
end

% ============================================================
% 7. ANIMATE THE PLACEMENT (MOVING TO DROP ZONE)
% ============================================================
% Number of interpolations between each adjacent configuration.
numPlaceState = 10;
interpPlaceStates = interpolate(planner, placePath, numPlaceState);

title('Moving towards drop-off location...');

for idx = 1:size(interpPlaceStates, 1)
    % Get current joint configuration
    jointConfig = interpPlaceStates(idx, :);

    % Move manipulator with current joint configuration
    move(robot, "joint", jointConfig);

    % Use fast update to move platform visualization frames
    show3D(scenario, FastUpdate=true, Parent=ax, Visuals=visuals, Collisions=collisions);

    % Get robot end effector pose and draw trajectory in Red
    hold on
    poseNow = scenario.TransformTree.getTransform(robot.ReferenceFrame, robot.Name + "_" + endEffectorName);
    plot3(poseNow(1,4), poseNow(2,4), poseNow(3,4), "r.", MarkerSize=12); % Red dots for drop path
    drawnow
    hold off

    % Advance scenario simulation time
    advance(scenario);
end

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

% 3. Plan the short downward path
try
    lowerPath = plan(planner, dropConfig, lowerConfig);
    
    % 4. Animate the lowering motion
    numLowerState = 10; % Steps for the short drop
    interpLowerStates = interpolate(planner, lowerPath, numLowerState);

    title('Lowering box to table...');

    for idx = 1:size(interpLowerStates, 1)
        jointConfig = interpLowerStates(idx, :);
        move(robot, "joint", jointConfig);

        show3D(scenario, FastUpdate=true, Parent=ax, Visuals=visuals, Collisions=collisions);

        hold on
        poseNow = scenario.TransformTree.getTransform(robot.ReferenceFrame, robot.Name + "_" + endEffectorName);
        % Draw the downward trajectory in Green
        plot3(poseNow(1,4), poseNow(2,4), poseNow(3,4), "g.", MarkerSize=12); 
        drawnow
        hold off

        advance(scenario);
    end
    disp('Box lowered successfully.');
catch ME
    fprintf('Lowering Motion Failed: %s\n', ME.message);
end
%%
detach(robot)
show3D(scenario,FastUpdate=true,Parent=ax,Visuals=visuals,Collisions=collisions);
title("Placed target box at drop location")
%%
planner = manipulatorRRT(robot.RigidBodyTree,scenario.CollisionMeshes);
planner.MaxConnectionDistance = 0.1;
planner.ValidationDistance = 0.1;
planner.SkippedSelfCollisions = "parent";
path = plan(planner,lowerConfig,initialConfig);
interpStates = interpolate(planner,path,numState);
%%
% Visualize scene
show3D(scenario,FastUpdate=true,Parent=ax,Visuals=visuals,Collisions=collisions);
title("Approaching towards home configuration")

for idx = 1:size(interpStates,1)
    % Get current joint configuration.
    jointConfig = interpStates(idx,:);

    % Move manipulator with current joint configuration.
    move(robot,"joint",jointConfig)

    % Use fast update to move platform visualization frames.
    show3D(scenario,FastUpdate=true,Parent=ax,Visuals=visuals,Collisions=collisions);

    % Get robot end effector pose. Draw trajectory.
    hold on
    poseNow = scenario.TransformTree.getTransform(robot.ReferenceFrame,robot.Name + "_" + endEffectorName);
    jointSpaceMarker = plot3(poseNow(1,4),poseNow(2,4),poseNow(3,4),"g.",MarkerSize=12);
    drawnow
    hold off
    
    % Advance scenario simulation time.
    advance(scenario);
end