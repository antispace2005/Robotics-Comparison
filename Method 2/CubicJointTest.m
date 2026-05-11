%% --- JOINT-SPACE PLANNING SCRIPT ---
clear; clc; close all;

% 1. Define Joint Waypoints (6 DOF x 2 waypoints)
% Note: We transpose (') to get the 6-by-2 matrix the function expects
q_start = [0, 0, 0, 0, 0, 0]';
q_end   = [pi/4, pi/3, -pi/4, pi/6, pi/6, pi/2]';

wayPoints = [q_start, q_end];
timePoints = [0, 5]; % 5-second movement
sampleRate = 100;    % 100 samples total

% 2. Generate the Trajectory
% We pass zeros for VelocityBoundaryCondition to ensure a smooth start/stop
[q_traj, qd_traj, qdd_traj, ~, t] = CubicPolynomialTrajectory(wayPoints, timePoints, sampleRate, ...
    'VelocityBoundaryCondition', zeros(6, 2));

% --- PLOTTING ---
figure('Name', 'Joint-Space Trajectory (6-DOF)');
subplot(3, 1, 1);
plot(t, q_traj, 'LineWidth', 2); grid on;
title('Joint Positions');
ylabel('Angle (rad)');
legend('q1','q2','q3','q4','q5','q6', 'Location', 'northeastoutside');

subplot(3, 1, 2);
plot(t, qd_traj, 'LineWidth', 2); grid on;
title('Joint Velocities');
ylabel('Velocity (rad/s)');

subplot(3, 1, 3);
plot(t, qdd_traj, 'LineWidth', 2); grid on;
title('Joint Accelerations');
ylabel('Accel (rad/s^2)');
xlabel('Time (s)');
sgtitle('RST Joint-Space Trajectory - CUBIC Polynomial');