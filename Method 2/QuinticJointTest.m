%% --- 6-DOF QUINTIC JOINT-SPACE EXECUTION ---
clear; clc; close all;

% 1. Define Joint Targets (6 DOF x 2 Waypoints)
q_start = [0, 0, 0, 0, 0, 0]';
q_end   = [pi/4, pi/3, -pi/4, pi/6, pi/6, pi/2]';
wayPoints = [q_start, q_end];

timePoints = [0, 5]; 
numSamples = 100;

% 2. Define High-Level Boundary Conditions
% For 6 joints and 2 waypoints, we need 6x2 matrices of zeros
v_bounds = zeros(6, 2);
a_bounds = zeros(6, 2);

% 3. Call the Quintic Wrapper
[q_traj, qd_traj, qdd_traj, ~, t] = QuinticPolynomialTrajectory(wayPoints, timePoints, numSamples, ...
    'VelocityBoundaryCondition', v_bounds, ...
    'AccelerationBoundaryCondition', a_bounds);

% --- VISUALIZATION ---
figure('Color', 'w', 'Name', 'Quintic 6-DOF Analysis');

subplot(3, 1, 1);
plot(t, q_traj, 'LineWidth', 2); grid on;
title('Joint Positions');
legend('q1','q2','q3','q4','q5','q6', 'Location', 'northeastoutside');

subplot(3, 1, 2);
plot(t, qd_traj, 'LineWidth', 2); grid on;
title('Joint Velocities');

subplot(3, 1, 3);
plot(t, qdd_traj, 'LineWidth', 2); grid on;
title('Joint Accelerations');
xlabel('Time (s)');
sgtitle('RST Joint-Space Trajectory - QUINTIC planning');