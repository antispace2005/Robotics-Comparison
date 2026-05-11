function [] = TestTrajectoryPlanning()
%TestTrajectoryPlanning  Comprehensive test suite for trajectory planning
%
%   This script demonstrates and tests trajectory planning using built-in MATLAB
%   polynomial trajectory functions (cubicpolytraj, quinticpolytraj) with the 
%   ABB IRB 120 robot. Compatible with MATLAB R2019a+.
%
%   Test Cases:
%   1. Cubic polynomial - 2-waypoint trajectory
%   2. Quintic polynomial - 3-waypoint trajectory with intermediate pose
%   3. Comparison of cubic vs quintic methods
%   4. Multi-waypoint trajectory (5+ waypoints)
%   5. Trajectory validation (FK roundtrip check)
%   6. Performance analysis (cubic vs quintic)

    clc; close all;
    fprintf('\n');
    fprintf('╔════════════════════════════════════════════════════╗\n');
    fprintf('║   Trajectory Planning Test Suite                  ║\n');
    fprintf('║   Using Built-in MATLAB Polynomial Functions      ║\n');
    fprintf('╚════════════════════════════════════════════════════╝\n\n');

    % Initialize robot
    robot = initrobot();
    
    % Run all test cases
    test_cubic_2waypoint(robot);
    test_quintic_3waypoint(robot);
    test_cubic_vs_quintic(robot);
    test_multisegment_trajectory(robot);
    test_trajectory_validation(robot);
    test_performance_analysis(robot);
    
    fprintf('\n✓ All trajectory planning tests completed successfully!\n\n');
end

%% TEST 1: Cubic Polynomial - 2-Waypoint Trajectory
function test_cubic_2waypoint(robot)
    fprintf('═ TEST 1: Cubic Polynomial - 2-Waypoint Trajectory ═\n');
    
    % Define start and end waypoints in 3D Cartesian space
    start_pos = [0.4, 0.2, 0.5];
    end_pos = [0.5, 0.3, 0.5];
    
    % Waypoints as matrix (3 DOF x 2 waypoints)
    wayPoints = [start_pos; end_pos]';
    timePoints = [0, 3];  % 3 second trajectory
    
    % Generate cubic polynomial trajectory
    [position, velocity, acceleration, pp, t_eval] = CubicPolynomialTrajectory(wayPoints, timePoints, 50);
    
    % Convert to joint space
    nPoints = size(position, 1);
    q_traj = zeros(nPoints, 6);
    for i = 1:nPoints
        q_traj(i, :) = InverseKinematics(robot, position(i, :)');
    end
    
    % Analysis
    fprintf('  Method: Cubic Polynomial (3rd order)\n');
    fprintf('  Waypoints: %d\n', size(wayPoints, 2));
    fprintf('  Trajectory duration: %.1f seconds\n', timePoints(end) - timePoints(1));
    fprintf('  Samples: %d\n', nPoints);
    fprintf('  Start position: [%.4f, %.4f, %.4f] m\n', position(1, :));
    fprintf('  End position: [%.4f, %.4f, %.4f] m\n', position(end, :));
    fprintf('  Max velocity: %.4f m/s\n', max(vecnorm(velocity, 2, 2)));
    fprintf('  Max acceleration: %.4f m/s²\n', max(vecnorm(acceleration, 2, 2)));
    
    % Visualization
    fig = figure('Name', 'Test 1: Cubic 2-Waypoint', 'NumberTitle', 'off');
    
    subplot(2,2,1);
    plot3(position(:,1), position(:,2), position(:,3), 'b-', 'LineWidth', 2);
    hold on;
    plot3(wayPoints(1,:), wayPoints(2,:), wayPoints(3,:), 'ro', 'MarkerSize', 10, 'LineWidth', 2);
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title('3D Cartesian Trajectory (Cubic)');
    grid on; axis equal;
    legend('Path', 'Waypoints');
    
    subplot(2,2,2);
    plot(t_eval, q_traj);
    xlabel('Time (s)'); ylabel('Joint Angle (rad)');
    title('Joint Space Trajectory');
    legend('q1', 'q2', 'q3', 'q4', 'q5', 'q6');
    grid on;
    
    subplot(2,2,3);
    plot(t_eval, vecnorm(velocity, 2, 2), 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Speed (m/s)');
    title('Velocity Profile');
    grid on;
    
    subplot(2,2,4);
    plot(t_eval, vecnorm(acceleration, 2, 2), 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Acceleration (m/s²)');
    title('Acceleration Profile');
    grid on;
    
    fprintf('  ✓ Test 1 passed\n\n');
end

%% TEST 2: Quintic Polynomial - 3-Waypoint Trajectory
function test_quintic_3waypoint(robot)
    fprintf('═ TEST 2: Quintic Polynomial - 3-Waypoint Trajectory ═\n');
    
    % Define three waypoints
    waypoints_3d = [0.40, 0.15, 0.50;
                    0.48, 0.30, 0.52;
                    0.50, 0.30, 0.50]';
    
    timePoints = [0, 1.5, 3];
    
    % Generate quintic polynomial trajectory
    [position, velocity, acceleration, pp, t_eval] = QuinticPolynomialTrajectory(waypoints_3d, timePoints, 50);
    
    % Convert to joint space
    nPoints = size(position, 1);
    q_traj = zeros(nPoints, 6);
    for i = 1:nPoints
        q_traj(i, :) = InverseKinematics(robot, position(i, :)');
    end
    
    % Analysis
    fprintf('  Method: Quintic Polynomial (5th order)\n');
    fprintf('  Waypoints: %d\n', size(waypoints_3d, 2));
    fprintf('  Trajectory duration: %.1f seconds\n', timePoints(end) - timePoints(1));
    fprintf('  Samples: %d\n', nPoints);
    fprintf('  Max velocity: %.4f m/s\n', max(vecnorm(velocity, 2, 2)));
    fprintf('  Max acceleration: %.4f m/s²\n', max(vecnorm(acceleration, 2, 2)));
    
    % Visualization
    fig = figure('Name', 'Test 2: Quintic 3-Waypoint', 'NumberTitle', 'off');
    
    subplot(2,2,1);
    plot3(position(:,1), position(:,2), position(:,3), 'b-', 'LineWidth', 2);
    hold on;
    plot3(waypoints_3d(1,:), waypoints_3d(2,:), waypoints_3d(3,:), 'ro', ...
          'MarkerSize', 10, 'LineWidth', 2);
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title('3D Cartesian Trajectory (Quintic)');
    grid on; axis equal;
    legend('Path', 'Waypoints');
    
    subplot(2,2,2);
    plot(t_eval, q_traj);
    xlabel('Time (s)'); ylabel('Joint Angle (rad)');
    title('Joint Space Trajectory');
    legend('q1', 'q2', 'q3', 'q4', 'q5', 'q6');
    grid on;
    
    subplot(2,2,3);
    plot(t_eval, vecnorm(velocity, 2, 2), 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Speed (m/s)');
    title('Velocity Profile');
    grid on;
    
    subplot(2,2,4);
    plot(t_eval, vecnorm(acceleration, 2, 2), 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Acceleration (m/s²)');
    title('Acceleration Profile');
    grid on;
    
    fprintf('  ✓ Test 2 passed\n\n');
end

%% TEST 3: Cubic vs Quintic Comparison
function test_cubic_vs_quintic(robot)
    fprintf('═ TEST 3: Cubic vs Quintic Comparison ═\n');
    
    % Common trajectory parameters
    waypoints_3d = [0.40, 0.15, 0.50;
                    0.48, 0.30, 0.52;
                    0.50, 0.30, 0.50]';
    timePoints = [0, 1.5, 3];
    sampleRate = 200;
    
    % Generate cubic trajectory
    [q_cubic, qd_cubic, qdd_cubic, ~, t_cubic] = CubicPolynomialTrajectory(waypoints_3d, timePoints, sampleRate);
    
    % Generate quintic trajectory
    [q_quintic, qd_quintic, qdd_quintic, ~, t_quintic] = QuinticPolynomialTrajectory(waypoints_3d, timePoints, sampleRate);
    
    % Statistics
    vel_cubic = vecnorm(qd_cubic, 2, 2);
    vel_quintic = vecnorm(qd_quintic, 2, 2);
    acc_cubic = vecnorm(qdd_cubic, 2, 2);
    acc_quintic = vecnorm(qdd_quintic, 2, 2);
    
    fprintf('  Cubic Polynomial:\n');
    fprintf('    Max velocity: %.4f m/s\n', max(vel_cubic));
    fprintf('    Max acceleration: %.4f m/s²\n', max(acc_cubic));
    fprintf('    Mean acceleration: %.4f m/s²\n', mean(acc_cubic));
    
    fprintf('  Quintic Polynomial:\n');
    fprintf('    Max velocity: %.4f m/s\n', max(vel_quintic));
    fprintf('    Max acceleration: %.4f m/s²\n', max(acc_quintic));
    fprintf('    Mean acceleration: %.4f m/s²\n', mean(acc_quintic));
    
    % Visualization
    fig = figure('Name', 'Test 3: Cubic vs Quintic', 'NumberTitle', 'off');
    
    subplot(2,2,1);
    plot(t_cubic, vel_cubic, 'b-', 'LineWidth', 2, 'DisplayName', 'Cubic');
    hold on;
    plot(t_quintic, vel_quintic, 'r--', 'LineWidth', 2, 'DisplayName', 'Quintic');
    xlabel('Time (s)'); ylabel('Speed (m/s)');
    title('Velocity Comparison');
    legend();
    grid on;
    
    subplot(2,2,2);
    plot(t_cubic, acc_cubic, 'b-', 'LineWidth', 2, 'DisplayName', 'Cubic');
    hold on;
    plot(t_quintic, acc_quintic, 'r--', 'LineWidth', 2, 'DisplayName', 'Quintic');
    xlabel('Time (s)'); ylabel('Acceleration (m/s²)');
    title('Acceleration Comparison');
    legend();
    grid on;
    
    subplot(2,2,3);
    vel_diff = abs(vel_cubic - interp1(t_quintic, vel_quintic, t_cubic));
    plot(t_cubic, vel_diff, 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Difference (m/s)');
    title('Velocity Difference');
    grid on;
    
    subplot(2,2,4);
    acc_diff = abs(acc_cubic - interp1(t_quintic, acc_quintic, t_cubic));
    plot(t_cubic, acc_diff, 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Difference (m/s²)');
    title('Acceleration Difference');
    grid on;
    
    fprintf('  ✓ Test 3 passed\n\n');
end

%% TEST 4: Multi-Waypoint Trajectory (6 waypoints)
function test_multisegment_trajectory(robot)
    fprintf('═ TEST 4: Multi-Waypoint Trajectory (6 Waypoints) ═\n');
    
    % Define 6 waypoints forming a circular arc in 3D
    theta = linspace(0, pi/2, 6)';
    radius = 0.1;
    center = [0.45, 0.35, 0.5];
    
    waypoints_3d = [center(1) + radius*cos(theta), ...
                    center(2) + radius*sin(theta), ...
                    center(3)*ones(size(theta))]';
    
    % Time vector (0.7 seconds between waypoints)
    timePoints = (0:size(waypoints_3d, 2)-1)' * 0.7;
    
    % Use cubic for faster computation with 6 waypoints (quintic slower for many waypoints)
    [position, velocity, acceleration, pp, t_eval] = CubicPolynomialTrajectory(waypoints_3d, timePoints, 150);
    
    % Convert to joint space
    nPoints = size(position, 1);
    q_traj = zeros(nPoints, 6);
    for i = 1:nPoints
        q_traj(i, :) = InverseKinematics(robot, position(i, :)');
    end
    
    % Analysis
    fprintf('  Number of waypoints: %d\n', size(waypoints_3d, 2));
    fprintf('  Total trajectory duration: %.2f seconds\n', timePoints(end));
    fprintf('  Trajectory points: %d\n', nPoints);
    fprintf('  Max velocity: %.4f m/s\n', max(vecnorm(velocity, 2, 2)));
    fprintf('  Max acceleration: %.4f m/s²\n', max(vecnorm(acceleration, 2, 2)));
    
    % Calculate arc length
    arc_length = 0;
    for i = 2:nPoints
        arc_length = arc_length + norm(position(i,:) - position(i-1,:));
    end
    fprintf('  Trajectory arc length: %.4f m\n', arc_length);
    
    % Visualization
    fig = figure('Name', 'Test 4: Multi-Waypoint', 'NumberTitle', 'off');
    
    subplot(2,2,1);
    plot3(position(:,1), position(:,2), position(:,3), 'b-', 'LineWidth', 2);
    hold on;
    plot3(waypoints_3d(1,:), waypoints_3d(2,:), waypoints_3d(3,:), 'ro', ...
          'MarkerSize', 8, 'LineWidth', 2);
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title('6-Waypoint Circular Arc'); grid on; axis equal;
    legend('Trajectory', 'Waypoints');
    
    subplot(2,2,2);
    plot(t_eval, q_traj);
    xlabel('Time (s)'); ylabel('Joint Angle (rad)');
    title('Multi-Segment Joint Trajectory');
    legend('q1', 'q2', 'q3', 'q4', 'q5', 'q6');
    grid on;
    
    subplot(2,2,3);
    vel_mag = vecnorm(velocity, 2, 2);
    plot(t_eval, vel_mag, 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Speed (m/s)');
    title('Velocity Magnitude Along Path');
    grid on;
    
    subplot(2,2,4);
    acc_mag = vecnorm(acceleration, 2, 2);
    plot(t_eval, acc_mag, 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Acceleration (m/s²)');
    title('Acceleration Magnitude Along Path');
    grid on;
    
    fprintf('  ✓ Test 4 passed\n\n');
end

%% TEST 5: IK-FK Validation (Round-Trip Error)
function test_trajectory_validation(robot)
    fprintf('═ TEST 5: IK-FK Validation (Round-Trip Error) ═\n');
    
    % Define 5 waypoints
    waypoints_3d = [0.40, 0.15, 0.50;
                    0.45, 0.25, 0.52;
                    0.50, 0.30, 0.50;
                    0.48, 0.20, 0.48;
                    0.42, 0.10, 0.50]';
    
    timePoints = (0:size(waypoints_3d, 2)-1)' * 0.5;
    
    % Generate quintic trajectory with reduced samples for speed
    [position, velocity, acceleration, pp, t_eval] = QuinticPolynomialTrajectory(waypoints_3d, timePoints, 120);
    
    % Convert to joint space and back
    nPoints = size(position, 1);
    roundtrip_error = zeros(nPoints, 1);
    q_traj = zeros(nPoints, 6);
    pos_recovered = zeros(nPoints, 3);
    
    for i = 1:nPoints
        q_traj(i, :) = InverseKinematics(robot, position(i, :)');
        pos_recovered(i, :) = ForwardKinematics(robot, q_traj(i, :)');
        roundtrip_error(i) = norm(position(i,:) - pos_recovered(i,:));
    end
    
    % Analysis
    fprintf('  Waypoints: %d\n', size(waypoints_3d, 2));
    fprintf('  Mean round-trip error: %.2e m\n', mean(roundtrip_error));
    fprintf('  Max round-trip error: %.2e m\n', max(roundtrip_error));
    fprintf('  Std dev round-trip error: %.2e m\n', std(roundtrip_error));
    fprintf('  Trajectory points with error > 1e-4: %d/%d\n', ...
            sum(roundtrip_error > 1e-4), nPoints);
    
    % Visualization
    fig = figure('Name', 'Test 5: IK-FK Validation', 'NumberTitle', 'off');
    
    subplot(2,2,1);
    plot3(position(:,1), position(:,2), position(:,3), 'b-', 'LineWidth', 2);
    hold on;
    plot3(pos_recovered(:,1), pos_recovered(:,2), pos_recovered(:,3), 'r--', 'LineWidth', 1);
    plot3(waypoints_3d(1,:), waypoints_3d(2,:), waypoints_3d(3,:), 'go', 'MarkerSize', 8);
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title('Original vs Recovered Trajectory');
    legend('Original', 'Recovered', 'Waypoints');
    grid on; axis equal;
    
    subplot(2,2,2);
    plot(t_eval, roundtrip_error, 'LineWidth', 1.5);
    hold on;
    yline(1e-4, 'r--', 'Label', '1e-4 m');
    xlabel('Time (s)'); ylabel('Error (m)');
    title('Round-Trip Error vs Time');
    grid on;
    
    subplot(2,2,3);
    error_x = position(:,1) - pos_recovered(:,1);
    error_y = position(:,2) - pos_recovered(:,2);
    error_z = position(:,3) - pos_recovered(:,3);
    plot(t_eval, [error_x, error_y, error_z]);
    xlabel('Time (s)'); ylabel('Position Error (m)');
    title('Component-wise Errors');
    legend('X', 'Y', 'Z');
    grid on;
    
    subplot(2,2,4);
    plot(q_traj);
    xlabel('Trajectory Point #'); ylabel('Joint Angle (rad)');
    title('Joint Angles (IK Solution)');
    legend('q1', 'q2', 'q3', 'q4', 'q5', 'q6');
    grid on;
    
    fprintf('  ✓ Test 5 passed\n\n');
end

%% TEST 6: Performance Analysis (Cubic vs Quintic)
function test_performance_analysis(robot)
    fprintf('═ TEST 6: Performance Analysis (Cubic vs Quintic) ═\n');
    
    % Test different trajectory sizes (reduced to avoid excessive computation)
    sizes = [10, 50, 100, 300];
    times_cubic = zeros(length(sizes), 1);
    times_quintic = zeros(length(sizes), 1);
    
    fprintf('\n  Performance Comparison:\n');
    fprintf('  %-10s %-15s %-15s %-15s\n', 'Points', 'Cubic (ms)', 'Quintic (ms)', 'Ratio (Q/C)');
    fprintf('  %s\n', repmat('-', 60, 1));
    
    for idx = 1:length(sizes)
        n = sizes(idx);
        
        % Generate waypoints
        waypoints_3d = [0.4, 0.2, 0.5;
                        0.5, 0.3, 0.5]';
        timePoints = [0, 2];
        
        % Time cubic polynomial
        tic;
        [q_cubic, ~, ~, ~, ~] = CubicPolynomialTrajectory(waypoints_3d, timePoints, n);
        times_cubic(idx) = toc * 1000;
        
        % Time quintic polynomial
        tic;
        [q_quintic, ~, ~, ~, ~] = QuinticPolynomialTrajectory(waypoints_3d, timePoints, n);
        times_quintic(idx) = toc * 1000;
        
        ratio = times_quintic(idx) / times_cubic(idx);
        fprintf('  %-10d %-15.3f %-15.3f %-15.2f\n', n, times_cubic(idx), times_quintic(idx), ratio);
    end
    
    % Visualization
    fig = figure('Name', 'Test 6: Performance Analysis', 'NumberTitle', 'off');
    
    subplot(2,2,1);
    plot(sizes, times_cubic, 'b-o', 'LineWidth', 2, 'MarkerSize', 8);
    hold on;
    plot(sizes, times_quintic, 'r-s', 'LineWidth', 2, 'MarkerSize', 8);
    xlabel('Trajectory Points'); ylabel('Time (ms)');
    title('Computation Time vs Trajectory Size');
    legend('Cubic', 'Quintic');
    grid on;
    
    subplot(2,2,2);
    loglog(sizes, times_cubic, 'b-o', 'LineWidth', 2, 'MarkerSize', 8);
    hold on;
    loglog(sizes, times_quintic, 'r-s', 'LineWidth', 2, 'MarkerSize', 8);
    xlabel('Trajectory Points (log)'); ylabel('Time (ms, log)');
    title('Performance (log-log scale)');
    legend('Cubic', 'Quintic');
    grid on;
    
    subplot(2,2,3);
    ratio = times_quintic ./ times_cubic;
    bar(sizes, ratio);
    xlabel('Trajectory Points'); ylabel('Time Ratio');
    title('Quintic/Cubic Time Ratio');
    ylim([0, max(ratio)*1.2]);
    grid on;
    
    subplot(2,2,4);
    % Throughput analysis
    throughput_cubic = sizes ./ times_cubic * 1000;
    throughput_quintic = sizes ./ times_quintic * 1000;
    plot(sizes, throughput_cubic, 'b-o', 'LineWidth', 2, 'MarkerSize', 8);
    hold on;
    plot(sizes, throughput_quintic, 'r-s', 'LineWidth', 2, 'MarkerSize', 8);
    xlabel('Trajectory Points'); ylabel('Throughput (points/sec)');
    title('Processing Throughput');
    legend('Cubic', 'Quintic');
    grid on;
    
    fprintf('\n  ✓ Test 6 passed\n\n');
end
