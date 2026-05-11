% 1. Create a rigid body tree
% 'DataFormat', 'column' is standard for modern MATLAB robotics workflows
robot = rigidBodyTree('DataFormat', 'column');

% 2. Define the D-H parameters extracted from your table
% Columns are: [a, alpha, d, theta_offset]
% Note: The joint angle 'q' is added dynamically by the 'revolute' joint type.

a = [0; 0.27; 0.07; 0; 0; 0];
alpha = [-pi/2; 0; -pi/2; pi/2; -pi/2; 0];
d = [0.290; 0; 0; 0.302; 0; 0.072];

% Extracting just the constant offsets from the theta column
theta_offset = [0; -pi/2; 0; 0; 0; 0]; 

% Combine into a single DH parameter matrix
dhparams = [a, alpha, d, theta_offset];

% 3. Build the robot body by body
bodyNames = {'body1', 'body2', 'body3', 'body4', 'body5', 'body6'};
jointNames = {'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'};

for i = 1:6
    % Create a rigid body
    body = rigidBody(bodyNames{i});
    
    % Create a revolute joint
    jnt = rigidBodyJoint(jointNames{i}, 'revolute');
    
    % Set the fixed transform using the D-H parameters
    % The 'dh' flag tells MATLAB to interpret the array as [a alpha d theta]
    setFixedTransform(jnt, dhparams(i, :), 'dh');
    
    % Attach the joint to the current body
    body.Joint = jnt;

    % Add the body to the rigid body tree
    if i == 1
        % The first body attaches to the base
        addBody(robot, body, 'base');
    else
        % Subsequent bodies attach to the previous body
        addBody(robot, body, bodyNames{i-1});
    end
    
end



% --- Set Physical Joint Limits (converted from degrees to radians) ---
% Axis 1: Rotation motion
robot.Bodies{1}.Joint.PositionLimits = deg2rad([-165, 165]);

% Axis 2: Arm motion
robot.Bodies{2}.Joint.PositionLimits = deg2rad([-110, 110]);

% Axis 3: Arm motion (Note: Minimum is -110, Maximum is 70)
robot.Bodies{3}.Joint.PositionLimits = deg2rad([-110, 70]);

% Axis 4: Wrist motion
robot.Bodies{4}.Joint.PositionLimits = deg2rad([-160, 160]);

% Axis 5: Bend motion
robot.Bodies{5}.Joint.PositionLimits = deg2rad([-120, 120]);

% Axis 6: Turn motion (Using the default working range)
robot.Bodies{6}.Joint.PositionLimits = deg2rad([-400, 400]);



% 4. Verify and Visualize
% Print the tree details to the command window
showdetails(robot);

% Plot the 3D model of the robot in its home configuration (all q = 0)
figure;
show(robot);
title('6-DOF Robotic Arm');
view([0 0]);
grid on;
%%
function [T, position, orientation_rpy] = calculateFK(robot, q)
    % calculateFK: Computes the Forward Kinematics for the robot arm
    %
    % Inputs:
    %   robot - The rigidBodyTree object
    %   q     - A 6x1 array of joint angles (in radians)
    %
    % Outputs:
    %   T               - 4x4 Homogeneous Transformation Matrix of the end-effector
    %   position        - 1x3 vector of [X, Y, Z] coordinates
    %   orientation_rpy - 1x3 vector of [Roll, Pitch, Yaw] angles (in radians)
    
    % 1. Ensure the input 'q' is a column vector (6x1) to match our robot DataFormat
    q_col = q(:); 
    
    % 2. Calculate the Forward Kinematics using MATLAB's built-in solver
    % We ask for the transform from the 'base' frame to 'body6' (the end effector)
    T = getTransform(robot, q_col, 'body6');
    
    % 3. Extract the [X, Y, Z] translation coordinates from the matrix
    position = tform2trvec(T);
    
    % 4. Extract the Roll, Pitch, Yaw rotation angles from the matrix
    % (ZYX order is standard for spatial rotations)
    orientation_rpy = tform2eul(T, 'ZYX');
    
end
%%
function [q_sol, success, solInfo] = calculateIK(robot, T_target, q_guess)
    % calculateIK: Computes the Inverse Kinematics for the robot arm
    %
    % Inputs:
    %   robot   - The rigidBodyTree object
    %   T_target- 4x4 Homogeneous Transformation Matrix of the desired pose
    %   q_guess - 6x1 vector of joint angles to start the solver's search.
    %             (Usually the robot's current position)
    %
    % Outputs:
    %   q_sol   - 6x1 vector of joint angles that reach the target
    %   success - Boolean (true/false) indicating if a valid solution was found
    %   solInfo - Structure containing details about solver iterations and error
    
    % 1. Identify the end-effector
    eeName = robot.BodyNames{end};
    
    % 2. Create the Inverse Kinematics solver object
    % (We create it, attach it to our robot, and suppress the command window output)
    ik = inverseKinematics('RigidBodyTree', robot);
    
    % 3. Define the Weights
    % Format: [Weight_Rx, Weight_Ry, Weight_Rz, Weight_X, Weight_Y, Weight_Z]
    % Setting them all to 1 means we care equally about hitting the exact 
    % X,Y,Z position AND the exact Roll, Pitch, Yaw orientation.
    weights = [1, 1, 1, 1, 1, 1];
    
    % 4. Ensure the initial guess is a column vector
    q_guess = q_guess(:);
    
    % 5. Run the numerical solver
    [q_sol, solInfo] = ik(eeName, T_target, weights, q_guess);
    
    % 6. Check if the solver succeeded
    % We consider it a success if the exit flag is 1 (converged) or 2 (step size too small but close)
    % AND the positional error is less than 1 millimeter (0.001)
    if (solInfo.ExitFlag == 1 || solInfo.ExitFlag == 2) && solInfo.PoseErrorNorm < 0.001
        success = true;
    else
        success = false;
    end
end
%%
disp('=======================================');
disp('INVERSE KINEMATICS TEST');
disp('=======================================');

% 1. Define a known target by generating a valid pose
q_secret = [pi/3; -pi/4; pi/6; 0; pi/4; 0]; % The angles we want the solver to find
T_target = getTransform(robot, q_secret, robot.BodyNames{end}); % The resulting 3D target

disp('Target Transformation Matrix:');
disp(T_target);

% 2. Provide an initial guess
% Giving a guess close to the answer helps the solver find it instantly.
% Using homeConfiguration or zeros is standard if the robot is starting from rest.
q_guess = zeros(6, 1); 

% 3. Run the Inverse Kinematics function
[q_solution, isSuccess, info] = calculateIK(robot, T_target, q_guess);

% 4. Display Results
if isSuccess
    disp('SUCCESS! Solution found:');
    disp('Angles (in radians):');
    disp(q_solution');
    disp('Angles (in degrees):');
    disp(rad2deg(q_solution)');
    
    % Visualize the solved position
    figure;
    show(robot, q_solution);
    title('IK Solution Pose');
    view(3); grid on;
else
    disp('FAILED! The solver could not reach this target.');
    disp('Exit reason:');
    disp(info.Status);
end
%%
function analyzeWorkspace(robot, numSamples)
    % analyzeWorkspace: Generates a 2D projection of the reachable workspace
    %
    % Inputs:
    %   robot      - The rigidBodyTree object
    %   numSamples - Number of random points to generate (default: 5000)
    
    if nargin < 2
        numSamples = 5000; 
    end
    
    % 1. Identify the end-effector
    bodyNames = robot.BodyNames;
    eeName = bodyNames{end}; 
    
    % Pre-allocate arrays for speed
    positions = zeros(numSamples, 3);
    
    % 2. Extract joint limits
    qMin = zeros(6, 1);
    qMax = zeros(6, 1);
    for i = 1:6
        qMin(i) = robot.Bodies{i}.Joint.PositionLimits(1);
        qMax(i) = robot.Bodies{i}.Joint.PositionLimits(2);
    end
    
    disp(['Generating ', num2str(numSamples), ' workspace points. Please wait...']);
    
    % ==========================================
    % 3. ORIGINAL MONTE CARLO LOOP
    % ==========================================
    for i = 1:numSamples
        % Generate random joint configuration (q) exactly within physical limits
        q_rand = qMin + (qMax - qMin) .* rand(6, 1);
        
        % Calculate Forward Kinematics for position
        T = getTransform(robot, q_rand, eeName);
        positions(i, :) = tform2trvec(T);
    end
    
    % ==========================================
    % 4. TRUE 2D VISUALIZATION
    % ==========================================
    % Extract individual axes for 2D math
    X = positions(:, 1);
    Y = positions(:, 2);
    Z = positions(:, 3);
    
    % Calculate the 2D boundaries (The 0.8 tightly wraps the concave edges)
    idx_top = boundary(X, Y, 0.8);
    idx_side = boundary(X, Z, 0.8);
    
    % Create the figure
    figure('Name', 'True 2D Workspace Projections', 'Position', [100, 100, 1000, 500]);
    
    % --- LEFT PLOT: TOP VIEW (X-Y Projection) ---
    subplot(1, 2, 1);
    
    % Draw the flat 2D polygon
    fill(X(idx_top), Y(idx_top), 'blue', 'FaceAlpha', 0.3, 'EdgeColor', 'blue', 'LineWidth', 1.5);
    hold on;
    
    % Mark the origin (robot base)
    plot(0, 0, 'k+', 'MarkerSize', 10, 'LineWidth', 2);
    text(0.05, 0.05, 'Robot Base', 'FontWeight', 'bold');
    
    title('Top View (X-Y Plane)');
    xlabel('X (meters)'); 
    ylabel('Y (meters)');
    axis equal; 
    grid on;
    
    % --- RIGHT PLOT: SIDE VIEW (X-Z Projection) ---
    subplot(1, 2, 2);
    
    % Draw the flat 2D polygon
    fill(X(idx_side), Z(idx_side), 'red', 'FaceAlpha', 0.3, 'EdgeColor', 'red', 'LineWidth', 1.5);
    hold on;
    
    % Mark the origin (robot base)
    plot(0, 0, 'k+', 'MarkerSize', 10, 'LineWidth', 2);
    text(0.05, 0.05, 'Robot Base', 'FontWeight', 'bold');
    
    title('Side View (X-Z Plane)');
    xlabel('X (meters)'); 
    ylabel('Z (meters)');
    axis equal; 
    grid on;
    
    disp('2D Projection complete!');
end
%%
% Run the workspace analysis with 10,000 points
% (You can lower this number if your computer runs it too slowly)
analyzeWorkspace(robot,20000);
%%
function [J, isSingular, manipulability, V_task, qdot_inv] = analyzeJacobian(robot, q, qdot, V_desired)
    % analyzeJacobian: Performs Jacobian, Singularity, and Velocity analysis
    %
    % Inputs:
    %   robot     - The rigidBodyTree object
    %   q         - 6x1 vector of current joint angles (Position)
    %   qdot      - 6x1 vector of joint velocities (Optional)
    %   V_desired - 6x1 vector of desired end-effector velocities (Optional)
    %               Format: [wx; wy; wz; vx; vy; vz]
    
    % Handle optional inputs with nargin
    if nargin < 3
        qdot = zeros(6, 1); % Default: joints are not moving
    end
    if nargin < 4
        V_desired = zeros(6, 1); % Default: no desired task velocity
    end
    
    % Ensure inputs are column vectors
    q = q(:); qdot = qdot(:); V_desired = V_desired(:);
    
    % Identify the end-effector
    eeName = robot.BodyNames{end};
    
    % ==========================================
    % 1. THE JACOBIAN MATRIX
    % ==========================================
    % MATLAB returns a 6xN matrix. 
    % Rows 1-3: Angular velocity (wx, wy, wz)
    % Rows 4-6: Linear velocity (vx, vy, vz)
    J = geometricJacobian(robot, q, eeName);
    
    % ==========================================
    % 2. SINGULARITY ANALYSIS
    % ==========================================
    % Calculate Yoshikawa's Manipulability Measure w = sqrt(det(J*J'))
    % For a 6-DOF robot where J is square (6x6), this is simply |det(J)|
    manipulability = abs(det(J));
    
    % Check the condition number of the matrix. 
    % A very high condition number means the matrix is nearly non-invertible.
    cond_J = cond(J);
    
    % Define a threshold for singularity (e.g., manipulability very close to 0)
    singularity_threshold = 0.005;
    isSingular = manipulability < singularity_threshold;
    
    % ==========================================
    % 3. VELOCITY MAPPING
    % ==========================================
    
    % Forward Velocity Mapping (Joint Space -> Task Space)
    % V = J * qdot
    V_task = J * qdot;
    
    % Inverse Velocity Mapping (Task Space -> Joint Space)
    % qdot = J_inverse * V
    % We use pinv (pseudo-inverse) instead of standard inverse (inv) because 
    % if the robot is at a singularity, standard inversion crashes MATLAB.
    qdot_inv = pinv(J) * V_desired;
    
end
%%
% --- Setup Test Variables ---
% 1. A random "safe" joint configuration
q_safe = [pi/4; 0; pi/4; 0; pi/4; 0]; 

% 2. The joint speeds (e.g., all joints moving at 0.5 rad/s)
qdot_test = [0.5; 0.5; 0.5; 0.5; 0.5; 0.5]; 

% 3. A desired hand velocity (e.g., move 10 cm/s straight up the Z-axis)
% Format: [wx, wy, wz, vx, vy, vz]
V_target = [0; 0; 0; 0; 0; 0.10]; 

% --- Run the Function ---
[J, isSingular, w, V_task, qdot_inv] = analyzeJacobian(robot, q_safe, qdot_test, V_target);

disp('=======================================');
disp('JACOBIAN ANALYSIS (SAFE POSE)');
disp('=======================================');
disp('1. Jacobian Matrix:');
disp(J);

disp('2. Singularity Analysis:');
fprintf('Manipulability Index (w): %.4f\n', w);
if isSingular
    disp('WARNING: Robot is at or near a SINGULARITY! You lost a degree of freedom.');
else
    disp('STATUS: Safe. Robot has full dexterity.');
end

disp(' ');
disp('3. Velocity Mapping (Forward):');
disp('If joints spin at 0.5 rad/s, the hand will move at [wx,wy,wz, vx,vy,vz]:');
disp(V_task');

disp('4. Velocity Mapping (Inverse):');
disp('To move hand straight up at 0.1 m/s, joints must spin at (rad/s):');
disp(qdot_inv');


% ==========================================================
% TEST 2: FORCING A SINGULARITY
% ==========================================================
% If we stretch the arm perfectly straight (q = 0 for your L-shape arm), 
% it cannot push "forward" anymore because the links are maxed out.
q_singular = [0; 0; 0; 0; 0; 0]; 

[~, isSingular_bad, w_bad, ~, ~] = analyzeJacobian(robot, q_singular);

disp(' ');
disp('=======================================');
disp('JACOBIAN ANALYSIS (SINGULAR POSE)');
disp('=======================================');
fprintf('Manipulability Index (w): %.6f\n', w_bad);
if isSingular_bad
    disp('WARNING: Robot is at a SINGULARITY! (Arm is locked out)');
end
%%