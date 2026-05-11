%% Dynamics Testing Script
% Comprehensive test of all dynamics functions for the robot
% Run this in MATLAB with the robot loaded

clear all; close all; clc;

% Load robot (adjust path if needed)
robot = importrobot('abbIrb120.urdf');

fprintf('\n');
fprintf('╔═══════════════════════════════════════╗\n');
fprintf('║   Robot Dynamics Testing Framework    ║\n');
fprintf('╚═══════════════════════════════════════╝\n\n');

% Test the dynamics functions
TestDynamics(robot);

%% Individual function tests (optional)

fprintf('\n--- Individual Function Tests ---\n\n');

% Test 1: Inertia Matrix only
fprintf('Test 1: Inertia Matrix at home configuration\n');
q = zeros(1, 6);
M = InertiaMatrix(robot, q);
fprintf('Shape: %d x %d\n', size(M,1), size(M,2));
fprintf('Det(M) = %.4f (should be > 0 for proper robot)\n\n', det(M));

% Test 2: Gravity Vector
fprintf('Test 2: Gravity Vector at various configurations\n');
for i = 1:3
    q_test = randn(1, 6) * 0.5;
    G = GravityVector(robot, q_test);
    fprintf('Config %d: ||G|| = %.4f\n', i, norm(G));
end
fprintf('\n');

% Test 3: Coriolis/Centrifugal
fprintf('Test 3: Coriolis/Centrifugal at various velocities\n');
q = zeros(1, 6);
for qdot_mag = [0.1, 0.5, 1.0]
    qdot = qdot_mag * ones(1, 6);
    C = CoriolisCentrifugal(robot, q, qdot);
    fprintf('qdot_magnitude = %.1f: ||C|| = %.4f\n', qdot_mag, norm(C));
end
fprintf('\n');

% Test 4: Full dynamics with different accelerations
fprintf('Test 4: Full dynamics - Torque scaling with acceleration\n');
q = zeros(1, 6);
qdot = zeros(1, 6);
for qddot_mag = [0.1, 0.5, 1.0]
    qddot = qddot_mag * ones(1, 6);
    [M, C, G, tau] = DynamicsModel(robot, q, qdot, qddot);
    fprintf('qddot_magnitude = %.1f: ||tau|| = %.4f\n', qddot_mag, norm(tau));
end

fprintf('\n✓ All tests completed!\n\n');
