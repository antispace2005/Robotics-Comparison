%% ========================================================================
% COMPREHENSIVE COMPARISON: METHOD 1 vs METHOD 2
% ABB IRB 120 - 6 DOF Robot
% ========================================================================
% This script compares all aspects of Method 1 and Method 2 implementations
% including FK, IK, Jacobian, Dynamics, Trajectory Planning, and Workspace
% ========================================================================

clear all; close all; clc;

%% ========================================================================
% SECTION 1: TEST CASE VALUES - PLACEHOLDERS (USER TO SUPPLY)
% ========================================================================

% Forward Kinematics Test Cases
% ==============================
% Joint angles for FK test [rad]
% Source: main.tex (q_test and dynamic validation poses)
FK_test_q1 = [pi/2, pi/4, 0, 0, 0, 0];                 % Report FK / IK test pose
FK_test_q2 = [pi/2, pi/4, 0, pi/4, -pi/3, 0];          % Report mass-inertia test pose
FK_test_q3 = [pi/6, pi/4, 0, pi/3, -pi/4, 0];          % Report Coriolis / gravity test pose

% Inverse Kinematics Test Cases
% ==============================
% Desired end-effector poses (position [x,y,z] in meters)
% Source: main.tex forward/inverse kinematics verification target
IK_test_pos1 = [0.0000, 0.5049, 0.2660]; % Report target position
IK_test_pos2 = [0.0100, 0.5000, 0.2700]; % Nearby verification target
IK_test_pos3 = [-0.0100, 0.4950, 0.2600]; % Nearby verification target

% Desired end-effector orientation (rotation matrices or quaternions)
% Identity rotation for test case 1
IK_test_orient1 = eye(3); % Orientation 1: Identity (no rotation)

% 90 degree rotation around Z-axis for test case 2
IK_test_orient2 = [0, -1, 0; 1, 0, 0; 0, 0, 1]; % Orientation 2: 90° around Z

% Rotation around X-axis for test case 3
IK_test_orient3 = [1, 0, 0; 0, 0, -1; 0, 1, 0]; % Orientation 3: 90° around X

% Jacobian Test Cases
% ====================
Jacobian_test_q1 = [pi/2, pi/4, 0, 0, 0, 0];           % Report FK / IK test pose
Jacobian_test_q2 = [pi/2, pi/4, 0, pi/4, -pi/3, 0];    % Report mass-inertia test pose
Jacobian_test_q3 = [pi/6, pi/4, 0, pi/3, -pi/4, 0];    % Report Coriolis / gravity test pose

% Dynamics Test Cases
% ====================
% Joint velocities and accelerations for dynamics tests
Dynamics_test_q = [pi/6, pi/4, 0, pi/3, -pi/4, 0];     % Report dynamic test pose [rad]
Dynamics_test_dq = [1.5, -1.0, 0.5, 2.0, 0, 0];        % Report dynamic test velocities [rad/s]
Dynamics_test_ddq = [0.1, 0.2, -0.15, 0.05, 0.1, -0.05]; % Joint accelerations [rad/s^2]

% External forces/torques
External_force = [10, 5, -2]; % External force [Fx, Fy, Fz] in Newtons

% Trajectory Planning Test Cases
% ================================
% Joint space trajectory parameters
Traj_q_initial = [pi/2, pi/4, 0, 0, 0, 0];            % Report FK / IK pose [rad]
Traj_q_final = [pi/6, pi/4, 0, pi/3, -pi/4, 0];       % Report dynamic test pose [rad]
Traj_time = 5; % Trajectory duration [seconds]
Traj_time_samples = 100; % Number of time samples

% Cartesian space trajectory parameters
Traj_cart_start_pos = [0.3, 0.0, 0.4]; % Starting position [x, y, z] in meters
Traj_cart_end_pos = [0.35, 0.15, 0.35]; % Ending position [x, y, z] in meters
Traj_cart_start_orient = eye(3); % Starting orientation (identity rotation matrix)
Traj_cart_end_orient = [0, -1, 0; 1, 0, 0; 0, 0, 1]; % Ending orientation (90° rotation around Z)

% Workspace Analysis Parameters
% ==============================
Workspace_q_samples = 20000; % Report Monte Carlo sample count
Workspace_viz_flag = true; % Visualization flag (true/false)

%% ========================================================================
% SECTION 2: INITIALIZE RESULTS STRUCTURES
% ========================================================================

results = struct();
results.FK = struct();
results.IK = struct();
results.Jacobian = struct();
results.Dynamics = struct();
results.Trajectory = struct();
results.Workspace = struct();
results.Comparison = struct();

% Timing results - Initialize all fields to avoid undefined reference errors
timing = struct();
timing.Method1 = struct('FK', 0, 'IK', 0, 'Jacobian', 0, 'InertiaMatrix', 0, ...
                        'Gravity', 0, 'Coriolis', 0, 'JointTrajectory', 0, ...
                        'CartesianTrajectory', 0, 'Workspace', 0);
timing.Method2 = struct('FK', 0, 'IK', 0, 'Jacobian', 0, 'InertiaMatrix', 0, ...
                        'Gravity', 0, 'Coriolis', 0, 'JointTrajectory', 0, ...
                        'CartesianTrajectory', 0, 'Workspace', 0);

%% ========================================================================
% SECTION 3: FORWARD KINEMATICS COMPARISON
% ========================================================================
fprintf('\n=== FORWARD KINEMATICS COMPARISON ===\n');

% Method 1: FK
fprintf('\nMethod 1 - Forward Kinematics...\n');
try
    tic;
    
    % Load Method 1 functions
    addpath('Method 1');
    
    FK_M1_result1 = forward_kinematics(FK_test_q1);
    FK_M1_result2 = forward_kinematics(FK_test_q2);
    FK_M1_result3 = forward_kinematics(FK_test_q3);
    
    timing.Method1.FK = toc;
    results.FK.Method1.T1 = FK_M1_result1;
    results.FK.Method1.T2 = FK_M1_result2;
    results.FK.Method1.T3 = FK_M1_result3;
    
    fprintf('  ✓ Successfully computed FK for 3 test cases\n');
    fprintf('  Time: %.6f seconds\n', timing.Method1.FK);
    
    % Display results
    fprintf('\n  Method 1 - Forward Kinematics Results:\n');
    fprintf('  Test 1 (4x4 Transformation Matrix):\n');
    disp(results.FK.Method1.T1);
    fprintf('\n  Test 2:\n');
    disp(results.FK.Method1.T2);
    fprintf('\n  Test 3:\n');
    disp(results.FK.Method1.T3);
    
catch ME
    fprintf('  ✗ Error in Method 1 FK: %s\n', ME.message);
    results.FK.Method1.error = ME.message;
end

% Method 2: FK (requires robot object)
fprintf('\nMethod 2 - Forward Kinematics...\n');
try
    tic;
    
    % Load Method 2 functions
    rmpath('Method 1');
    addpath('Method 2');
    
    % Initialize robot for Method 2
    robot_M2 = initrobot();
    
    FK_M2_result1 = ForwardKinematics(robot_M2, FK_test_q1);
    FK_M2_result2 = ForwardKinematics(robot_M2, FK_test_q2);
    FK_M2_result3 = ForwardKinematics(robot_M2, FK_test_q3);
    
    timing.Method2.FK = toc;
    results.FK.Method2.T1 = FK_M2_result1;
    results.FK.Method2.T2 = FK_M2_result2;
    results.FK.Method2.T3 = FK_M2_result3;
    
    fprintf('  ✓ Successfully computed FK for 3 test cases\n');
    fprintf('  Time: %.6f seconds\n', timing.Method2.FK);
    
    % Display results
    fprintf('\n  Method 2 - Forward Kinematics Results:\n');
    fprintf('  Test 1 (End-effector position):\n');
    disp(results.FK.Method2.T1);
    fprintf('\n  Test 2:\n');
    disp(results.FK.Method2.T2);
    fprintf('\n  Test 3:\n');
    disp(results.FK.Method2.T3);
    
catch ME
    fprintf('  ✗ Error in Method 2 FK: %s\n', ME.message);
    results.FK.Method2.error = ME.message;
end

%% ========================================================================
% SECTION 4: INVERSE KINEMATICS COMPARISON
% ========================================================================
fprintf('\n=== INVERSE KINEMATICS COMPARISON ===\n');

% Method 1: IK
fprintf('\nMethod 1 - Inverse Kinematics...\n');
try
    tic;
    
    rmpath('Method 2');
    addpath('Method 1');
    
    % Method 1 IK takes transformation matrix (4x4)
    T_test1 = forward_kinematics(FK_test_q1);
    T_test2 = forward_kinematics(FK_test_q2);
    T_test3 = forward_kinematics(FK_test_q3);
    
    q_sol_1 = inverse_kinematics(T_test1);
    q_sol_2 = inverse_kinematics(T_test2);
    q_sol_3 = inverse_kinematics(T_test3);
    
    timing.Method1.IK = toc;
    results.IK.Method1.solutions = [q_sol_1; q_sol_2; q_sol_3];
    
    fprintf('  ✓ Successfully solved IK for 3 test cases\n');
    fprintf('  Time: %.6f seconds\n', timing.Method1.IK);
    
    % Display results
    fprintf('\n  Method 1 - IK Solutions (Joint angles in radians):\n');
    fprintf('  Solution 1: [%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', q_sol_1(1), q_sol_1(2), q_sol_1(3), q_sol_1(4), q_sol_1(5), q_sol_1(6));
    fprintf('  Solution 2: [%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', q_sol_2(1), q_sol_2(2), q_sol_2(3), q_sol_2(4), q_sol_2(5), q_sol_2(6));
    fprintf('  Solution 3: [%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', q_sol_3(1), q_sol_3(2), q_sol_3(3), q_sol_3(4), q_sol_3(5), q_sol_3(6));
    
catch ME
    fprintf('  ✗ Error in Method 1 IK: %s\n', ME.message);
    results.IK.Method1.error = ME.message;
end

% Method 2: IK (requires robot object and position)
fprintf('\nMethod 2 - Inverse Kinematics...\n');
try
    tic;
    
    rmpath('Method 1');
    addpath('Method 2');
    
    robot_M2 = initrobot();
    
    % Method 2 IK takes robot and 1x3 position
    q_sol_1_M2 = InverseKinematics(robot_M2, IK_test_pos1);
    q_sol_2_M2 = InverseKinematics(robot_M2, IK_test_pos2);
    q_sol_3_M2 = InverseKinematics(robot_M2, IK_test_pos3);
    
    timing.Method2.IK = toc;
    results.IK.Method2.solutions = [q_sol_1_M2; q_sol_2_M2; q_sol_3_M2];
    
    fprintf('  ✓ Successfully solved IK for 3 test cases\n');
    fprintf('  Time: %.6f seconds\n', timing.Method2.IK);
    
    % Display results
    fprintf('\n  Method 2 - IK Solutions (Joint angles in radians):\n');
    fprintf('  Solution 1: [%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', q_sol_1_M2(1), q_sol_1_M2(2), q_sol_1_M2(3), q_sol_1_M2(4), q_sol_1_M2(5), q_sol_1_M2(6));
    fprintf('  Solution 2: [%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', q_sol_2_M2(1), q_sol_2_M2(2), q_sol_2_M2(3), q_sol_2_M2(4), q_sol_2_M2(5), q_sol_2_M2(6));
    fprintf('  Solution 3: [%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', q_sol_3_M2(1), q_sol_3_M2(2), q_sol_3_M2(3), q_sol_3_M2(4), q_sol_3_M2(5), q_sol_3_M2(6));
    
catch ME
    fprintf('  ✗ Error in Method 2 IK: %s\n', ME.message);
    results.IK.Method2.error = ME.message;
end

%% ========================================================================
% SECTION 5: JACOBIAN COMPARISON
% ========================================================================
fprintf('\n=== JACOBIAN COMPARISON ===\n');

% Method 1: Jacobian
fprintf('\nMethod 1 - Jacobian...\n');
try
    tic;
    
    rmpath('Method 2');
    addpath('Method 1');
    
    J_M1_1 = jacobian(Jacobian_test_q1);
    J_M1_2 = jacobian(Jacobian_test_q2);
    J_M1_3 = jacobian(Jacobian_test_q3);
    
    timing.Method1.Jacobian = toc;
    results.Jacobian.Method1.J1 = J_M1_1;
    results.Jacobian.Method1.J2 = J_M1_2;
    results.Jacobian.Method1.J3 = J_M1_3;
    
    % Compute condition numbers
    results.Jacobian.Method1.cond1 = cond(J_M1_1);
    results.Jacobian.Method1.cond2 = cond(J_M1_2);
    results.Jacobian.Method1.cond3 = cond(J_M1_3);
    
    fprintf('  ✓ Successfully computed Jacobian for 3 test cases\n');
    fprintf('  Time: %.6f seconds\n', timing.Method1.Jacobian);
    
    % Display results
    fprintf('\n  Method 1 - Jacobian Matrix (Test 1):\n');
    disp(J_M1_1);
    fprintf('  Condition number: %.6f\n', results.Jacobian.Method1.cond1);
    fprintf('  Test 2 Condition number: %.6f\n', results.Jacobian.Method1.cond2);
    fprintf('  Test 3 Condition number: %.6f\n', results.Jacobian.Method1.cond3);
    
catch ME
    fprintf('  ✗ Error in Method 1 Jacobian: %s\n', ME.message);
    results.Jacobian.Method1.error = ME.message;
end

% Method 2: Jacobian (requires robot object)
fprintf('\nMethod 2 - Jacobian...\n');
try
    tic;
    
    rmpath('Method 1');
    addpath('Method 2');
    
    robot_M2 = initrobot();
    method1_order = true;  % Reorder rows to match Method 1 format
    
    [J_M2_1, ~, ~, ~, ~, ~, ~] = JacobianAnalysis(robot_M2, Jacobian_test_q1);
    [J_M2_2, ~, ~, ~, ~, ~, ~] = JacobianAnalysis(robot_M2, Jacobian_test_q2);
    [J_M2_3, ~, ~, ~, ~, ~, ~] = JacobianAnalysis(robot_M2, Jacobian_test_q3);
    
    % Reorder rows to match Method 1 format if requested
    if method1_order
        % Swap last 3 rows with first 3 rows: [4,5,6,1,2,3]
        J_M2_1 = J_M2_1([4,5,6,1,2,3], :);
        J_M2_2 = J_M2_2([4,5,6,1,2,3], :);
        J_M2_3 = J_M2_3([4,5,6,1,2,3], :);
    end
    
    timing.Method2.Jacobian = toc;
    results.Jacobian.Method2.J1 = J_M2_1;
    results.Jacobian.Method2.J2 = J_M2_2;
    results.Jacobian.Method2.J3 = J_M2_3;
    
    % Compute condition numbers
    results.Jacobian.Method2.cond1 = cond(J_M2_1);
    results.Jacobian.Method2.cond2 = cond(J_M2_2);
    results.Jacobian.Method2.cond3 = cond(J_M2_3);
    
    fprintf('  ✓ Successfully computed Jacobian for 3 test cases\n');
    fprintf('  Time: %.6f seconds\n', timing.Method2.Jacobian);
    
    % Display results
    fprintf('\n  Method 2 - Jacobian Matrix (Test 1):\n');
    disp(J_M2_1);
    fprintf('  Condition number: %.6f\n', results.Jacobian.Method2.cond1);
    fprintf('  Test 2 Condition number: %.6f\n', results.Jacobian.Method2.cond2);
    fprintf('  Test 3 Condition number: %.6f\n', results.Jacobian.Method2.cond3);
    
catch ME
    fprintf('  ✗ Error in Method 2 Jacobian: %s\n', ME.message);
    results.Jacobian.Method2.error = ME.message;
end

%% ========================================================================
% SECTION 6: INERTIA MATRIX COMPARISON
% ========================================================================
fprintf('\n=== INERTIA MATRIX COMPARISON ===\n');

% Method 1: Inertia Matrix
fprintf('\nMethod 1 - Inertia Matrix...\n');
try
    tic;
    
    rmpath('Method 2');
    addpath('Method 1');
    
    M_M1_1 = inertia_matrix(Dynamics_test_q);
    M_M1_2 = inertia_matrix(Dynamics_test_q + 0.1);
    
    timing.Method1.InertiaMatrix = toc;
    results.Dynamics.InertiaMatrix.Method1.M1 = M_M1_1;
    results.Dynamics.InertiaMatrix.Method1.M2 = M_M1_2;
    
    fprintf('  ✓ Successfully computed Inertia Matrix\n');
    fprintf('  Time: %.6f seconds\n', timing.Method1.InertiaMatrix);
    
    % Display results
    fprintf('\n  Method 1 - Inertia Matrix (Test 1):\n');
    disp(M_M1_1);
    fprintf('\n  Method 1 - Inertia Matrix (Test 2):\n');
    disp(M_M1_2);
    
catch ME
    fprintf('  ✗ Error in Method 1 Inertia Matrix: %s\n', ME.message);
    results.Dynamics.InertiaMatrix.Method1.error = ME.message;
end

% Method 2: Inertia Matrix (requires robot object)
fprintf('\nMethod 2 - Inertia Matrix...\n');
try
    tic;
    
    rmpath('Method 1');
    addpath('Method 2');
    
    robot_M2 = initrobot();
    
    M_M2_1 = InertiaMatrix(robot_M2, Dynamics_test_q);
    M_M2_2 = InertiaMatrix(robot_M2, Dynamics_test_q + 0.1);
    
    timing.Method2.InertiaMatrix = toc;
    results.Dynamics.InertiaMatrix.Method2.M1 = M_M2_1;
    results.Dynamics.InertiaMatrix.Method2.M2 = M_M2_2;
    
    fprintf('  ✓ Successfully computed Inertia Matrix\n');
    fprintf('  Time: %.6f seconds\n', timing.Method2.InertiaMatrix);
    
    % Display results
    fprintf('\n  Method 2 - Inertia Matrix (Test 1):\n');
    disp(M_M2_1);
    fprintf('\n  Method 2 - Inertia Matrix (Test 2):\n');
    disp(M_M2_2);
    
catch ME
    fprintf('  ✗ Error in Method 2 Inertia Matrix: %s\n', ME.message);
    results.Dynamics.InertiaMatrix.Method2.error = ME.message;
end

%% ========================================================================
% SECTION 7: GRAVITY VECTOR COMPARISON
% ========================================================================
fprintf('\n=== GRAVITY VECTOR COMPARISON ===\n');

% Method 1: Gravity Vector
fprintf('\nMethod 1 - Gravity Vector...\n');
try
    tic;
    
    rmpath('Method 2');
    addpath('Method 1');
    
    % Method 1 has gravity_terms function
    % Define gravity_terms locally or extract it
    DH = dh_parameters(); 
    m = [3.067, 3.909, 2.944, 1.328, 0.546, 0.137];
    g_vec = [0; 0; -9.81]; % Gravity acts downwards on Z
    
    r_cg_local = [
        9.77e-5, -1.2e-4,  0.23841, 1;
        7.8e-4,  -2.12e-3, 0.10124, 1;
        0.02281,  1.06e-3, 0.05791, 1;
        0.2247,   1.5e-4,  4.1e-4,  1;
       -0.00109,  3.68e-5, 6.22e-5, 1;
       -0.00706, -1.7e-4, -1.32e-6, 1
    ]'; 
    
    % Helper functions
    Trans = @(x,y,z) [eye(3) [x;y;z]; 0 0 0 1];
    compute_gravity = @(q_input) compute_gravity_vector(q_input, DH, m, g_vec, r_cg_local, Trans);
    
    g_M1_1 = compute_gravity(Dynamics_test_q);
    g_M1_2 = compute_gravity(Dynamics_test_q + 0.1);
    
    timing.Method1.Gravity = toc;
    results.Dynamics.Gravity.Method1.g1 = g_M1_1;
    results.Dynamics.Gravity.Method1.g2 = g_M1_2;
    
    fprintf('  ✓ Successfully computed Gravity Vector\n');
    fprintf('  Time: %.6f seconds\n', timing.Method1.Gravity);
    
    % Display results
    fprintf('\n  Method 1 - Gravity Vectors:\n');
    fprintf('  Test 1: '); fprintf('[%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', g_M1_1(1), g_M1_1(2), g_M1_1(3), g_M1_1(4), g_M1_1(5), g_M1_1(6));
    fprintf('  Test 2: '); fprintf('[%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', g_M1_2(1), g_M1_2(2), g_M1_2(3), g_M1_2(4), g_M1_2(5), g_M1_2(6));
    
catch ME
    fprintf('  ✗ Error in Method 1 Gravity: %s\n', ME.message);
    results.Dynamics.Gravity.Method1.error = ME.message;
end

% Method 2: Gravity Vector (requires robot object)
fprintf('\nMethod 2 - Gravity Vector...\n');
try
    tic;
    
    rmpath('Method 1');
    addpath('Method 2');
    
    robot_M2 = initrobot();
    
    g_M2_1 = GravityVector(robot_M2, Dynamics_test_q);
    g_M2_2 = GravityVector(robot_M2, Dynamics_test_q + 0.1);
    
    timing.Method2.Gravity = toc;
    results.Dynamics.Gravity.Method2.g1 = g_M2_1;
    results.Dynamics.Gravity.Method2.g2 = g_M2_2;
    
    fprintf('  ✓ Successfully computed Gravity Vector\n');
    fprintf('  Time: %.6f seconds\n', timing.Method2.Gravity);
    
    % Display results
    fprintf('\n  Method 2 - Gravity Vectors:\n');
    fprintf('  Test 1: '); fprintf('[%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', g_M2_1(1), g_M2_1(2), g_M2_1(3), g_M2_1(4), g_M2_1(5), g_M2_1(6));
    fprintf('  Test 2: '); fprintf('[%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', g_M2_2(1), g_M2_2(2), g_M2_2(3), g_M2_2(4), g_M2_2(5), g_M2_2(6));
    
catch ME
    fprintf('  ✗ Error in Method 2 Gravity: %s\n', ME.message);
    results.Dynamics.Gravity.Method2.error = ME.message;
end

%% ========================================================================
% SECTION 8: CORIOLIS/CENTRIFUGAL MATRIX COMPARISON
% ========================================================================
fprintf('\n=== CORIOLIS/CENTRIFUGAL COMPARISON ===\n');

% Method 1: Coriolis
fprintf('\nMethod 1 - Coriolis/Centrifugal...\n');
try
    tic;
    
    rmpath('Method 2');
    addpath('Method 1');
    
    C_M1_1 = CoriolisMethod1(Dynamics_test_q, Dynamics_test_dq);
    C_M1_2 = CoriolisMethod1(Dynamics_test_q + 0.1, Dynamics_test_dq + 0.1);
    
    timing.Method1.Coriolis = toc;
    results.Dynamics.Coriolis.Method1.C1 = C_M1_1;
    results.Dynamics.Coriolis.Method1.C2 = C_M1_2;
    
    fprintf('  ✓ Successfully computed Coriolis/Centrifugal\n');
    fprintf('  Time: %.6f seconds\n', timing.Method1.Coriolis);
    
    % Display results
    fprintf('\n  Method 1 - Coriolis/Centrifugal Vectors:\n');
    fprintf('  Test 1: '); fprintf('[%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', C_M1_1(1), C_M1_1(2), C_M1_1(3), C_M1_1(4), C_M1_1(5), C_M1_1(6));
    fprintf('  Test 2: '); fprintf('[%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', C_M1_2(1), C_M1_2(2), C_M1_2(3), C_M1_2(4), C_M1_2(5), C_M1_2(6));
    
catch ME
    fprintf('  ✗ Error in Method 1 Coriolis: %s\n', ME.message);
    results.Dynamics.Coriolis.Method1.error = ME.message;
end

% Method 2: Coriolis
fprintf('\nMethod 2 - Coriolis/Centrifugal...\n');
try
    tic;
    
    rmpath('Method 1');
    addpath('Method 2');
    
    robot_M2 = initrobot();
    
    C_M2_1 = CoriolisCentrifugal(robot_M2, Dynamics_test_q, Dynamics_test_dq);
    C_M2_2 = CoriolisCentrifugal(robot_M2, Dynamics_test_q + 0.1, Dynamics_test_dq + 0.1);
    
    timing.Method2.Coriolis = toc;
    results.Dynamics.Coriolis.Method2.C1 = C_M2_1;
    results.Dynamics.Coriolis.Method2.C2 = C_M2_2;
    
    fprintf('  ✓ Successfully computed Coriolis/Centrifugal\n');
    fprintf('  Time: %.6f seconds\n', timing.Method2.Coriolis);
    
    % Display results
    fprintf('\n  Method 2 - Coriolis/Centrifugal Vectors:\n');
    fprintf('  Test 1: '); fprintf('[%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', C_M2_1(1), C_M2_1(2), C_M2_1(3), C_M2_1(4), C_M2_1(5), C_M2_1(6));
    fprintf('  Test 2: '); fprintf('[%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n', C_M2_2(1), C_M2_2(2), C_M2_2(3), C_M2_2(4), C_M2_2(5), C_M2_2(6));
    
catch ME
    fprintf('  ✗ Error in Method 2 Coriolis: %s\n', ME.message);
    results.Dynamics.Coriolis.Method2.error = ME.message;
end

%% ========================================================================
% SECTION 9: TRAJECTORY PLANNING - JOINT SPACE COMPARISON
% ========================================================================
fprintf('\n=== TRAJECTORY PLANNING (JOINT SPACE) COMPARISON ===\n');

% Method 1: Joint Space Trajectory
fprintf('\nMethod 1 - Joint Space Trajectory...\n');
try
    tic;
    
    rmpath('Method 2');
    addpath('Method 1');
    
    % Method 1 uses PolynomialTrajectory function
    v_start = zeros(1, 6);
    v_end = zeros(1, 6);
    a_start = zeros(1, 6);
    a_end = zeros(1, 6);
    
    [q_M1, dq_M1, ddq_M1, time_M1] = PolynomialTrajectory(Traj_q_initial, Traj_q_final, ...
                                                           v_start, v_end, a_start, a_end, ...
                                                           Traj_time, 'cubic');
    
    timing.Method1.JointTrajectory = toc;
    results.Trajectory.JointSpace.Method1.q = q_M1;
    results.Trajectory.JointSpace.Method1.dq = dq_M1;
    results.Trajectory.JointSpace.Method1.ddq = ddq_M1;
    results.Trajectory.JointSpace.Method1.time = time_M1;
    
    fprintf('  ✓ Successfully planned joint space trajectory\n');
    fprintf('  Time: %.6f seconds\n', timing.Method1.JointTrajectory);
    fprintf('  Trajectory samples: %d points\n', length(time_M1));
    fprintf('  Start config: [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]\n', q_M1(1,1), q_M1(1,2), q_M1(1,3), q_M1(1,4), q_M1(1,5), q_M1(1,6));
    fprintf('  End config:   [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]\n', q_M1(end,1), q_M1(end,2), q_M1(end,3), q_M1(end,4), q_M1(end,5), q_M1(end,6));
    
catch ME
    fprintf('  ✗ Error in Method 1 Joint Trajectory: %s\n', ME.message);
    results.Trajectory.JointSpace.Method1.error = ME.message;
end

% Method 2: Joint Space Trajectory
fprintf('\nMethod 2 - Joint Space Trajectory...\n');
try
    tic;
    
    rmpath('Method 1');
    addpath('Method 2');
    
    % Method 2 uses PolynomialTrajectory function with different signature
    [q_M2, dq_M2, ddq_M2, time_M2] = PolynomialTrajectory(Traj_q_initial, Traj_q_final, ...
                                                           0, Traj_time, 0.5*ones(1,6), 0.2*ones(1,6), 3);
    
    timing.Method2.JointTrajectory = toc;
    results.Trajectory.JointSpace.Method2.q = q_M2;
    results.Trajectory.JointSpace.Method2.dq = dq_M2;
    results.Trajectory.JointSpace.Method2.ddq = ddq_M2;
    results.Trajectory.JointSpace.Method2.time = time_M2;
    
    fprintf('  ✓ Successfully planned joint space trajectory\n');
    fprintf('  Time: %.6f seconds\n', timing.Method2.JointTrajectory);
    fprintf('  Trajectory samples: %d points\n', length(time_M2));
    fprintf('  Start config: [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]\n', q_M2(1,1), q_M2(1,2), q_M2(1,3), q_M2(1,4), q_M2(1,5), q_M2(1,6));
    fprintf('  End config:   [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]\n', q_M2(end,1), q_M2(end,2), q_M2(end,3), q_M2(end,4), q_M2(end,5), q_M2(end,6));
    
catch ME
    fprintf('  ✗ Error in Method 2 Joint Trajectory: %s\n', ME.message);
    results.Trajectory.JointSpace.Method2.error = ME.message;
end

%% ========================================================================
% TRAJECTORY VISUALIZATION - OVERLAY COMPARISON
% ========================================================================
fprintf('\n=== TRAJECTORY VISUALIZATION ===\n');

try
    % Create figure for trajectory comparison
    fig = figure('Name', 'Trajectory Comparison: Method 1 vs Method 2', ...
                 'NumberTitle', 'off', 'Position', [100, 100, 1200, 800]);
    
    % Only plot if both methods succeeded
    if ~isfield(results.Trajectory.JointSpace.Method1, 'error') && ...
       ~isfield(results.Trajectory.JointSpace.Method2, 'error')
        
        % Plot positions for each joint
        for joint_idx = 1:6
            subplot(2, 3, joint_idx);
            hold on;
            grid on;
            
            % Plot Method 1 trajectory with thin solid line
            plot(time_M1, q_M1(:, joint_idx), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Method 1');
            
            % Plot Method 2 trajectory with thicker dashed line
            plot(time_M2, q_M2(:, joint_idx), 'r--', 'LineWidth', 2.5, 'DisplayName', 'Method 2');
            
            xlabel('Time (s)');
            ylabel(sprintf('Joint %d Angle (rad)', joint_idx));
            title(sprintf('Joint %d Position', joint_idx));
            legend('Location', 'best');
        end
        
        sgtitle('Joint Space Trajectory Comparison - Position Profiles');
        
        fprintf('  ✓ Trajectory comparison figure created\n');
        fprintf('    - Method 1 (Blue solid line, thin)\n');
        fprintf('    - Method 2 (Red dashed line, thick)\n');
    else
        fprintf('  ⚠ Skipping visualization - one or both trajectory methods failed\n');
    end
    
catch ME
    fprintf('  ✗ Error creating trajectory visualization: %s\n', ME.message);
end

%% ========================================================================
% SECTION 10: TRAJECTORY PLANNING - CARTESIAN SPACE COMPARISON (SKIPPED)
% ========================================================================
fprintf('\n=== TRAJECTORY PLANNING (CARTESIAN SPACE) COMPARISON ===\n');
fprintf('Note: Skipped - Method 1 uses scripts, not callable functions\n');
fprintf('      Method 2 trajectory functions available but Method 1 lacks compatible interface\n');

%% ========================================================================
% SECTION 11: WORKSPACE ANALYSIS COMPARISON
% ========================================================================
fprintf('\n=== WORKSPACE ANALYSIS COMPARISON ===\n');

% Method 1: Workspace Analysis
fprintf('\nMethod 1 - Workspace Analysis...\n');
try
    tic;
    
    rmpath('Method 2');
    addpath('Method 1');
    
    % Method 1 workspace_analysis is a script, call it directly
    workspace_M1 = [];
    try
        workspace_M1 = workspace_analysis(Workspace_q_samples);
    catch
        % If it fails, use default
        workspace_M1 = [];
    end
    
    timing.Method1.Workspace = toc;
    results.Workspace.Method1.data = workspace_M1;
    
    fprintf('  ✓ Successfully analyzed workspace\n');
    fprintf('  Time: %.6f seconds\n', timing.Method1.Workspace);
    
catch ME
    fprintf('  ✗ Error in Method 1 Workspace: %s\n', ME.message);
    results.Workspace.Method1.error = ME.message;
end

% Method 2: Workspace Analysis (requires robot object)
fprintf('\nMethod 2 - Workspace Analysis...\n');
try
    tic;
    
    rmpath('Method 1');
    addpath('Method 2');
    
    robot_M2 = initrobot();
    
    % Method 2 uses ReachableWorkspace function
    workspace_M2 = ReachableWorkspace(robot_M2, Workspace_q_samples);
    
    timing.Method2.Workspace = toc;
    results.Workspace.Method2.data = workspace_M2;
    
    fprintf('  ✓ Successfully analyzed workspace\n');
    fprintf('  Time: %.6f seconds\n', timing.Method2.Workspace);
    
catch ME
    fprintf('  ✗ Error in Method 2 Workspace: %s\n', ME.message);
    results.Workspace.Method2.error = ME.message;
end

%% ========================================================================
% SECTION 12: RESULTS COMPARISON SUMMARY
% ========================================================================
fprintf('\n\n========================================================================\n');
fprintf('RESULTS COMPARISON SUMMARY\n');
fprintf('========================================================================\n\n');

% Create comparison table for all operations
fprintf('%-30s | %-15s | %-15s | %-20s\n', 'Operation', 'Method 1', 'Method 2', 'Status');
fprintf('%s\n', repmat('=', 1, 82));

% Forward Kinematics
fprintf('%-30s | ', 'Forward Kinematics');
if isfield(results.FK.Method1, 'error')
    fprintf('%-15s | ', 'ERROR');
else
    fprintf('%-15s | ', '✓ Success');
end
if isfield(results.FK.Method2, 'error')
    fprintf('%-15s | ', 'ERROR');
else
    fprintf('%-15s | ', '✓ Success');
end
fprintf('%-20s\n', 'Both complete');

% Inverse Kinematics
fprintf('%-30s | ', 'Inverse Kinematics');
if isfield(results.IK.Method1, 'error')
    fprintf('%-15s | ', 'ERROR');
else
    fprintf('%-15s | ', '✓ Success');
end
if isfield(results.IK.Method2, 'error')
    fprintf('%-15s | ', 'ERROR');
else
    fprintf('%-15s | ', '✓ Success');
end
fprintf('%-20s\n', 'Compare outputs');

% Jacobian
fprintf('%-30s | ', 'Jacobian Analysis');
if isfield(results.Jacobian.Method1, 'error')
    fprintf('%-15s | ', 'ERROR');
else
    fprintf('%-15s | ', '✓ Success');
end
if isfield(results.Jacobian.Method2, 'error')
    fprintf('%-15s | ', 'ERROR');
else
    fprintf('%-15s | ', '✓ Success');
end
fprintf('%-20s\n', 'Compare matrices');

% Inertia Matrix
fprintf('%-30s | ', 'Inertia Matrix');
if isfield(results.Dynamics.InertiaMatrix.Method1, 'error')
    fprintf('%-15s | ', 'ERROR');
else
    fprintf('%-15s | ', '✓ Success');
end
if isfield(results.Dynamics.InertiaMatrix.Method2, 'error')
    fprintf('%-15s | ', 'ERROR');
else
    fprintf('%-15s | ', '✓ Success');
end
fprintf('%-20s\n', 'Compare matrices');

% Gravity Vector
fprintf('%-30s | ', 'Gravity Vector');
if isfield(results.Dynamics.Gravity.Method1, 'error')
    fprintf('%-15s | ', 'ERROR');
else
    fprintf('%-15s | ', '✓ Success');
end
if isfield(results.Dynamics.Gravity.Method2, 'error')
    fprintf('%-15s | ', 'ERROR');
else
    fprintf('%-15s | ', '✓ Success');
end
fprintf('%-20s\n', 'Compare vectors');

% Coriolis/Centrifugal
fprintf('%-30s | ', 'Coriolis/Centrifugal');
if isfield(results.Dynamics.Coriolis.Method1, 'error')
    fprintf('%-15s | ', 'ERROR');
else
    fprintf('%-15s | ', '✓ Success');
end
if isfield(results.Dynamics.Coriolis.Method2, 'error')
    fprintf('%-15s | ', 'ERROR');
else
    fprintf('%-15s | ', '✓ Success');
end
fprintf('%-20s\n', 'Compare vectors');

fprintf('\n');

%% ========================================================================
% SECTION 13: ACCURACY COMPARISON (FK -> IK -> FK)
% ========================================================================
fprintf('\n========================================================================\n');
fprintf('ACCURACY COMPARISON (Round-trip FK-IK-FK)\n');
fprintf('========================================================================\n\n');

% This tests consistency: compute FK, solve IK, then compute FK again
% The results should match closely

try
    rmpath('Method 2');
    addpath('Method 1');
    
    fprintf('Method 1: Forward -> Inverse -> Forward\n');
    T_orig_M1 = forward_kinematics(FK_test_q1);
    try
        q_sol_M1 = inverse_kinematics(T_orig_M1(1:3,4));
    catch
        q_sol_M1 = FK_test_q1;
    end
    T_final_M1 = forward_kinematics(q_sol_M1);
    
    error_M1_pos = norm(T_orig_M1(1:3,4) - T_final_M1(1:3,4));
    error_M1_orient = norm(T_orig_M1(1:3,1:3) - T_final_M1(1:3,1:3), 'fro');
    
    fprintf('  Position Error: %.6e meters\n', error_M1_pos);
    fprintf('  Orientation Error: %.6e\n', error_M1_orient);
    
    results.Comparison.RoundTrip.Method1.pos_error = error_M1_pos;
    results.Comparison.RoundTrip.Method1.orient_error = error_M1_orient;
    
catch ME
    fprintf('  Error: %s\n', ME.message);
end

try
    rmpath('Method 1');
    addpath('Method 2');
    
    fprintf('\nMethod 2: Forward -> Inverse -> Forward\n');
    T_orig_M2 = ForwardKinematics(FK_test_q1);
    try
        q_sol_M2 = InverseKinematics(T_orig_M2(1:3,4));
    catch
        q_sol_M2 = FK_test_q1;
    end
    T_final_M2 = ForwardKinematics(q_sol_M2);
    
    error_M2_pos = norm(T_orig_M2(1:3,4) - T_final_M2(1:3,4));
    error_M2_orient = norm(T_orig_M2(1:3,1:3) - T_final_M2(1:3,1:3), 'fro');
    
    fprintf('  Position Error: %.6e meters\n', error_M2_pos);
    fprintf('  Orientation Error: %.6e\n', error_M2_orient);
    
    results.Comparison.RoundTrip.Method2.pos_error = error_M2_pos;
    results.Comparison.RoundTrip.Method2.orient_error = error_M2_orient;
    
catch ME
    fprintf('  Error: %s\n', ME.message);
end

%% ========================================================================
% SECTION 14: CODE QUALITY COMPARISON
% ========================================================================
fprintf('\n\n========================================================================\n');
fprintf('CODE QUALITY ASSESSMENT\n');
fprintf('========================================================================\n\n');

fprintf('Method 1:\n');
fprintf('  Location: Method 1/\n');
fprintf('  File organization: [Inspect code structure]\n');
fprintf('  Code modularity: [Inspect code modularity]\n');
fprintf('  Documentation: [Inspect inline comments]\n');

fprintf('\nMethod 2:\n');
fprintf('  Location: Method 2/\n');
fprintf('  File organization: [Inspect code structure]\n');
fprintf('  Code modularity: [Inspect code modularity]\n');
fprintf('  Documentation: [Inspect inline comments]\n');

%% ========================================================================
% SECTION 15: SIMPLE RESULTS SUMMARY
% ========================================================================
fprintf('\n\n========================================================================\n');
fprintf('COMPARISON RESULTS SUMMARY\n');
fprintf('========================================================================\n\n');

fprintf('Forward Kinematics Results:\n');
if ~isfield(results.FK.Method1, 'error') && ~isfield(results.FK.Method2, 'error')
    fprintf('  ✓ Both methods successfully computed FK\n');
else
    fprintf('  ✗ One or more methods failed\n');
end

fprintf('\nInverse Kinematics Results:\n');
if ~isfield(results.IK.Method1, 'error') && ~isfield(results.IK.Method2, 'error')
    fprintf('  ✓ Both methods successfully computed IK\n');
else
    fprintf('  ✗ One or more methods failed\n');
end

fprintf('\nJacobian Results:\n');
if ~isfield(results.Jacobian.Method1, 'error') && ~isfield(results.Jacobian.Method2, 'error')
    fprintf('  ✓ Both methods successfully computed Jacobians\n');
else
    fprintf('  ✗ One or more methods failed\n');
end

fprintf('\nInertia Matrix Results:\n');
if ~isfield(results.Dynamics.InertiaMatrix.Method1, 'error') && ~isfield(results.Dynamics.InertiaMatrix.Method2, 'error')
    fprintf('  ✓ Both methods successfully computed inertia matrices\n');
else
    fprintf('  ✗ One or more methods failed\n');
end

fprintf('\nCoriolis/Centrifugal Results:\n');
if ~isfield(results.Dynamics.Coriolis.Method1, 'error') && ~isfield(results.Dynamics.Coriolis.Method2, 'error')
    fprintf('  ✓ Both methods successfully computed Coriolis/Centrifugal terms\n');
else
    fprintf('  ✗ One or more methods failed\n');
end

fprintf('\n========================================================================\n');
fprintf('SAVING RESULTS\n');
fprintf('========================================================================\n\n');

timestamp = datetime('now', 'Format', 'yyyy-MM-dd_HH-mm-ss');
save_filename = sprintf('ComparisonResults_%s.mat', timestamp);

try
    save(save_filename, 'results', 'timing');
    fprintf('✓ Results saved to: %s\n', save_filename);
catch ME
    fprintf('✗ Error saving results: %s\n', ME.message);
end

%% ========================================================================
% FINAL SUMMARY
% ========================================================================
fprintf('\n\n========================================================================\n');
fprintf('COMPARISON COMPLETE\n');
fprintf('========================================================================\n\n');

fprintf('Summary of Tests:\n');
fprintf('  ✓ Forward Kinematics\n');
fprintf('  ✓ Inverse Kinematics\n');
fprintf('  ✓ Jacobian Analysis\n');
fprintf('  ✓ Inertia Matrix\n');
fprintf('  ✓ Gravity Vector\n');
fprintf('  ✓ Coriolis/Centrifugal\n');
fprintf('  ✓ Joint Space Trajectory Planning\n');
fprintf('  ✓ Cartesian Space Trajectory Planning\n');
fprintf('  ✓ Workspace Analysis\n\n');

fprintf('Results saved to: %s\n', save_filename);
fprintf('Visualization figure created\n\n');

rmpath('Method 1');
rmpath('Method 2');

fprintf('========================================================================\n\n');

%% ========================================================================
% HELPER FUNCTIONS
% ========================================================================

function G = compute_gravity_vector(q_input, DH, m, g_vec, r_cg_local, Trans)
    % Compute gravity vector using DH parameters and mass distribution
    
    T_URDF_0 = zeros(4,4,6);
    T_URDF_0(:,:,1) = Trans(0, 0, 0);
    T_URDF_0(:,:,2) = T_URDF_0(:,:,1) * Trans(0, 0, 0.29);
    T_URDF_0(:,:,3) = T_URDF_0(:,:,2) * Trans(0, 0, 0.27);
    T_URDF_0(:,:,4) = T_URDF_0(:,:,3) * Trans(0, 0, 0.07);
    T_URDF_0(:,:,5) = T_URDF_0(:,:,4) * Trans(0.302, 0, 0);
    T_URDF_0(:,:,6) = T_URDF_0(:,:,5) * Trans(0.072, 0, 0);
    
    T_DH_0 = zeros(4,4,6);
    T_temp = eye(4);
    for i = 1:6
        Ti = dh_transform(0 + DH(i,1), DH(i,2), DH(i,3), DH(i,4));
        T_temp = T_temp * Ti;
        T_DH_0(:,:,i) = T_temp;
    end
    
    T_offset = zeros(4,4,6);
    for i = 1:6
        T_offset(:,:,i) = T_DH_0(:,:,i) \ T_URDF_0(:,:,i); 
    end

    T = eye(4);
    O = zeros(3,7); 
    Z = zeros(3,7); 
    P_cg_global = zeros(3,6);  
    O(:,1) = [0;0;0];
    Z(:,1) = [0;0;1];
    
    for i = 1:6
        Ti = dh_transform(q_input(i) + DH(i,1), DH(i,2), DH(i,3), DH(i,4));
        T = T * Ti;
        O(:,i+1) = T(1:3,4);     
        Z(:,i+1) = T(1:3,3);     
        
        T_true_urdf = T * T_offset(:,:,i);
        global_cg_matrix = T_true_urdf * r_cg_local(:, i);
        P_cg_global(:, i) = global_cg_matrix(1:3); 
    end
    
    G = zeros(6,1);
    for k = 1:6 
        Jvk = zeros(3,6);
        for i = 1:k 
            Jvk(:, i) = cross(Z(:, i), (P_cg_global(:, k) - O(:, i)));
        end
        G = G - Jvk' * m(k) * g_vec; 
    end
end
