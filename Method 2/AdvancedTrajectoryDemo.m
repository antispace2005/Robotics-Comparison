%% Advanced Trajectory Examples Using polynomialTrajectory and Our Toolkit
% Demonstrates integration with MATLAB's built-in polynomialTrajectory (R2023a+)
% and comparison with custom trajectory functions

clear; clc;
robot = initrobot();
fprintf('\n╔══════════════════════════════════════════════╗\n');
fprintf('║  Advanced Trajectory Generation Examples   ║\n');
fprintf('╚══════════════════════════════════════════════╝\n\n');

%% Example 1: PolynomialTrajectoryAdvanced - Multi-waypoint with spline interpolation
fprintf('Example 1: Multi-Waypoint Spline Interpolation\n');
fprintf('─────────────────────────────────────────────\n');

waypoints = [
    0, 0, 0, 0, 0, 0;
    0.3, 0.2, -0.1, 0, 0, 0;
    0.5, 0.3, -0.2, 0.1, 0.05, 0;
    0, 0, 0, 0, 0, 0
];
times = [0, 1, 3, 5];

try
    [q_adv, qd_adv, qdd_adv, t_adv, pp] = PolynomialTrajectoryAdvanced(robot, waypoints, times);
    fprintf('✓ Generated %d samples through %d waypoints\n', size(q_adv,1), size(waypoints,1));
    fprintf('  Time: %.2f to %.2f seconds\n', t_adv(1), t_adv(end));
    
    figure('Name', 'Example 1: Advanced Spline Trajectory');
    PlotTrajectory(q_adv, qd_adv, qdd_adv, t_adv);
    sgtitle('Multi-Waypoint Spline Interpolation');
catch ME
    fprintf('⚠ Example 1 skipped: %s\n', ME.message);
end

%% Example 2: TaskSpacePolynomialTrajectory - 3D waypoints with MATLAB's polynomialTrajectory
fprintf('\nExample 2: Task-Space Polynomial Trajectory (R2023a+)\n');
fprintf('───────────────────────────────────────────────────\n');

waypoints3D = [
    0.4, 0.2, 0.5;
    0.5, 0.3, 0.5;
    0.4, 0.5, 0.5
];
times3D = [0, 2, 4];

try
    fprintf('Generating task-space trajectory...\n');
    [q_ts, pos_ts, orient_ts, t_ts] = TaskSpacePolynomialTrajectory(robot, waypoints3D, times3D, ...
        'SampleRate', 50);
    
    fprintf('✓ Generated %d samples\n', size(q_ts, 1));
    fprintf('  Start position: [%.3f %.3f %.3f]\n', pos_ts(1,:));
    fprintf('  End position:   [%.3f %.3f %.3f]\n', pos_ts(end,:));
    
    % Verify path stays close to waypoints
    errors = zeros(size(waypoints3D, 1), 1);
    for i = 1:size(waypoints3D, 1)
        [~, idx] = min(abs(t_ts - times3D(i)));
        errors(i) = norm(pos_ts(idx, :) - waypoints3D(i, :));
    end
    fprintf('  Waypoint errors: [%.6f %.6f %.6f]\n', errors);
    
    figure('Name', 'Example 2: Task-Space Trajectory');
    subplot(1,2,1);
    plot3(pos_ts(:,1), pos_ts(:,2), pos_ts(:,3), 'b-', 'LineWidth', 2);
    hold on;
    plot3(waypoints3D(:,1), waypoints3D(:,2), waypoints3D(:,3), 'ro', 'MarkerSize', 10);
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    legend('Trajectory', 'Waypoints');
    grid on; axis equal;
    title('3D Cartesian Path');
    
    subplot(1,2,2);
    plot(t_ts, q_ts);
    xlabel('Time (s)'); ylabel('Joint Angle (rad)');
    legend('J1', 'J2', 'J3', 'J4', 'J5', 'J6');
    grid on;
    title('Joint Trajectory');
    
catch ME
    fprintf('⚠ Example 2 skipped: %s\n', ME.message);
end

%% Example 3: Comparison of trajectory methods
fprintf('\nExample 3: Trajectory Method Comparison\n');
fprintf('──────────────────────────────────────\n');

q0 = [0, 0, 0, 0, 0, 0];
qf = [0.5, 0.3, -0.2, 0.1, 0.05, 0];
duration = 2;

% Method 1: Standard polynomial (fast, simple)
tic;
[q1, qd1, qdd1, t1] = PolynomialTrajectory(q0, qf, 0, duration, [], [], 5);
time1 = toc;

% Method 2: Joint space trajectory (equivalent to multi-segment)
tic;
[q2, qd2, qdd2, t2] = JointSpaceTrajectory(robot, [q0; qf], [duration]);
time2 = toc;

fprintf('✓ Polynomial method: %.4f s to generate %d samples\n', time1, size(q1,1));
fprintf('✓ Joint-space method: %.4f s to generate %d samples\n', time2, size(q2,1));

figure('Name', 'Example 3: Method Comparison');
plot(t1, qd1(:,1), 'b-', 'LineWidth', 2, 'DisplayName', 'Polynomial');
hold on;
plot(t2, qd2(:,1), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Joint-Space');
xlabel('Time (s)'); ylabel('Joint Velocity (rad/s)');
legend; grid on;
title('Joint 1 Velocity Comparison');

%% Example 4: Complex trajectory with orientation
fprintf('\nExample 4: Trajectory Validation\n');
fprintf('────────────────────────────────\n');

% Generate and verify trajectory accuracy
q_start = homeConfiguration(robot).JointPosition';
target = [0.4; 0.3; 0.5];
q_target = InverseKinematics(robot, target);

[q_traj, qd_traj, qdd_traj, t_traj] = PolynomialTrajectory(q_start, q_target, 0, 3, [], [], 5);

% Verify via forward kinematics
pos_start = ForwardKinematics(robot, q_traj(1,:));
pos_end = ForwardKinematics(robot, q_traj(end,:));

fprintf('✓ Start position: [%.4f %.4f %.4f]\n', pos_start);
fprintf('✓ End position:   [%.4f %.4f %.4f]\n', pos_end);
fprintf('  Target was:     [%.4f %.4f %.4f]\n', target');

% Compute trajectory statistics
q_max = max(q_traj);
qd_max = max(abs(qd_traj));
qdd_max = max(abs(qdd_traj));

fprintf('\n  Joint position ranges:\n');
for i = 1:6
    fprintf('    J%d: %.4f to %.4f\n', i, min(q_traj(:,i)), max(q_traj(:,i)));
end

fprintf('\n  Maximum joint velocities:\n');
for i = 1:6
    fprintf('    J%d: %.4f rad/s\n', i, qd_max(i));
end

fprintf('\n  Maximum joint accelerations:\n');
for i = 1:6
    fprintf('    J%d: %.4f rad/s²\n', i, qdd_max(i));
end

figure('Name', 'Example 4: Trajectory Validation');
PlotTrajectory(q_traj, qd_traj, qdd_traj, t_traj);
sgtitle('Trajectory Validation');

%% Summary
fprintf('\n╔══════════════════════════════════════════════╗\n');
fprintf('║             Examples Complete               ║\n');
fprintf('╚══════════════════════════════════════════════╝\n\n');

fprintf('Summary of Trajectory Functions:\n');
fprintf('─────────────────────────────────\n');
fprintf('1. PolynomialTrajectory          - Fast point-to-point (cubic/quintic)\n');
fprintf('2. PolynomialTrajectoryAdvanced - Multi-waypoint with splines\n');
fprintf('3. JointSpaceTrajectory         - Multi-waypoint segments\n');
fprintf('4. CartesianTrajectory          - Linear 3D paths via IK\n');
fprintf('5. TaskSpacePolynomialTrajectory- MATLAB''s polynomialTrajectory (R2023a+)\n');

fprintf('\nChoose based on:\n');
fprintf('  • Simple motion          → PolynomialTrajectory\n');
fprintf('  • Multiple waypoints     → PolynomialTrajectoryAdvanced or JointSpaceTrajectory\n');
fprintf('  • Straight 3D line      → CartesianTrajectory\n');
fprintf('  • Advanced 3D paths     → TaskSpacePolynomialTrajectory (if available)\n');
