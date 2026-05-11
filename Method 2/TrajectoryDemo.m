%% Trajectory Planning Examples
% Demonstrates joint-space and Cartesian trajectory planning

clear all; close all; clc;

% Load robot
robot = importrobot('abbIrb120.urdf');

fprintf('\n');
fprintf('╔═══════════════════════════════════════╗\n');
fprintf('║   Trajectory Planning Framework       ║\n');
fprintf('╚═══════════════════════════════════════╝\n\n');

%% Example 1: Single-segment cubic trajectory
fprintf('Example 1: Single-segment cubic trajectory\n');
fprintf('-------------------------------------------\n\n');

q0 = zeros(1, 6);
qf = [0.5, -0.5, 0.3, 0, 0, 0];
t0 = 0; tf = 3;

[q_cubic, qd_cubic, qdd_cubic, t_cubic] = PolynomialTrajectory(q0, qf, t0, tf, [], [], 3);

fprintf('Start configuration: '); disp(q0);
fprintf('End configuration:   '); disp(qf);
fprintf('Duration: %.1f seconds\n', tf - t0);
fprintf('Samples: %d\n\n', numel(t_cubic));

figure('Name', 'Cubic Trajectory');
plot(t_cubic, q_cubic(:, 1), 'b-', 'LineWidth', 2);
xlabel('Time (s)'); ylabel('Joint 1 Position (rad)');
title('Cubic Trajectory - Joint 1');
grid on;

%% Example 2: Quintic trajectory (smoother acceleration)
fprintf('Example 2: Quintic trajectory (smoother)\n');
fprintf('----------------------------------------\n\n');

[q_quintic, qd_quintic, qdd_quintic, t_quintic] = PolynomialTrajectory(q0, qf, t0, tf, [], [], 5);

fprintf('Quintic vs Cubic comparison:\n');
fprintf('- Cubic:   peak acceleration = %.4f rad/s²\n', max(abs(qdd_cubic(:, 1))));
fprintf('- Quintic: peak acceleration = %.4f rad/s²\n\n', max(abs(qdd_quintic(:, 1))));

% Plot comparison
figure('Name', 'Acceleration Comparison');
subplot(1, 2, 1);
plot(t_cubic, qdd_cubic(:, 1), 'b-', 'LineWidth', 2, 'DisplayName', 'Cubic');
hold on;
plot(t_quintic, qdd_quintic(:, 1), 'r--', 'LineWidth', 2, 'DisplayName', 'Quintic');
xlabel('Time (s)'); ylabel('Acceleration (rad/s²)');
title('Acceleration Profile - Joint 1');
grid on; legend();

subplot(1, 2, 2);
plot(t_cubic, qd_cubic(:, 1), 'b-', 'LineWidth', 2, 'DisplayName', 'Cubic');
hold on;
plot(t_quintic, qd_quintic(:, 1), 'r--', 'LineWidth', 2, 'DisplayName', 'Quintic');
xlabel('Time (s)'); ylabel('Velocity (rad/s)');
title('Velocity Profile - Joint 1');
grid on; legend();

%% Example 3: Multi-waypoint trajectory
fprintf('Example 3: Multi-waypoint trajectory\n');
fprintf('-------------------------------------\n\n');

waypoints = [
    zeros(1, 6);           % Start
    [0.3, -0.3, 0.2, 0, 0, 0];  % Waypoint 1
    [0.5, -0.5, 0.3, 0, 0, 0];  % Waypoint 2
    [0.3, -0.2, 0.1, 0, 0, 0];  % Waypoint 3
    zeros(1, 6)            % End
];
timepoints = [0, 1, 2, 3, 4];

[q_multi, qd_multi, qdd_multi, t_multi] = JointSpaceTrajectory(waypoints, timepoints, 5);

fprintf('Waypoints: %d\n', size(waypoints, 1));
fprintf('Total duration: %.1f seconds\n', timepoints(end) - timepoints(1));
fprintf('Total samples: %d\n\n', numel(t_multi));

figure('Name', 'Multi-waypoint Trajectory');
for i = 1:3
    subplot(1, 3, i);
    plot(t_multi, q_multi(:, i), 'b-', 'LineWidth', 2);
    hold on;
    plot(timepoints, waypoints(:, i), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
    xlabel('Time (s)');
    ylabel(sprintf('Joint %d (rad)', i));
    title(sprintf('Multi-waypoint - Joint %d', i));
    grid on;
end

%% Example 4: Cartesian trajectory (linear motion in 3D)
fprintf('Example 4: Cartesian trajectory\n');
fprintf('--------------------------------\n\n');

start_xyz = [0.3, 0.2, 0.4];
end_xyz = [0.4, -0.2, 0.5];
traj_duration = 2.0;

fprintf('Start position: '); disp(start_xyz);
fprintf('End position:   '); disp(end_xyz);
fprintf('Duration: %.1f seconds\n', traj_duration);
fprintf('Computing... (this uses IK)\n\n');

[q_cart, pos_cart, t_cart] = CartesianTrajectory(robot, start_xyz, end_xyz, traj_duration, 50);

fprintf('Cartesian trajectory points: %d\n', size(q_cart, 1));
fprintf('End-effector path error (start): %.4f m\n', norm(pos_cart(1, :) - start_xyz));
fprintf('End-effector path error (end):   %.4f m\n\n', norm(pos_cart(end, :) - end_xyz));

figure('Name', 'Cartesian Trajectory');
subplot(1, 2, 1);
plot3(pos_cart(:, 1), pos_cart(:, 2), pos_cart(:, 3), 'b-', 'LineWidth', 2);
hold on;
plot3(start_xyz(1), start_xyz(2), start_xyz(3), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot3(end_xyz(1), end_xyz(2), end_xyz(3), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('End-effector Cartesian Trajectory');
grid on; legend('Path', 'Start', 'End');
view(3);

subplot(1, 2, 2);
plot(t_cart, q_cart(:, 1:3), 'LineWidth', 2);
xlabel('Time (s)');
ylabel('Joint Angle (rad)');
title('Joint Angles Along Cartesian Path');
grid on;
legend('Joint 1', 'Joint 2', 'Joint 3');

%% Summary
fprintf('✓ All trajectory planning examples completed!\n\n');
fprintf('Summary:\n');
fprintf('- Cubic:        Fast but discontinuous acceleration\n');
fprintf('- Quintic:      Smooth acceleration profile (recommended)\n');
fprintf('- Multi-point:  Smooth path through multiple waypoints\n');
fprintf('- Cartesian:    Linear motion in 3D space via IK\n\n');
