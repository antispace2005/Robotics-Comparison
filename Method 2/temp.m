% 1. Call your function and capture the output
waypoints = []
[position, velocity, acceleration, pp, t_out] = CubicPolynomialTrajectory(wayPoints, timePoints, 100);

% ==========================================
%         TRAJECTORY PLOTTING (6 JOINTS)
% ==========================================
figure('Name', 'Joint Trajectory Analysis (All 6 Joints)');

% --- POSITION PLOT ---
subplot(3,1,1);
% Changed to 1:6 to grab all 6 joints
plot(t_out, position(:, 1:6), 'LineWidth', 2);
grid on;
title('Joint Positions');
ylabel('Position (rad)');
legend('Joint 1', 'Joint 2', 'Joint 3', 'Joint 4', 'Joint 5', 'Joint 6', 'Location', 'northeastoutside');

% --- VELOCITY PLOT ---
subplot(3,1,2);
plot(t_out, velocity(:, 1:6), 'LineWidth', 2);
grid on;
title('Joint Velocities');
ylabel('Velocity (rad/s)');
legend('Joint 1', 'Joint 2', 'Joint 3', 'Joint 4', 'Joint 5', 'Joint 6', 'Location', 'northeastoutside');

% --- ACCELERATION PLOT ---
subplot(3,1,3);
plot(t_out, acceleration(:, 1:6), 'LineWidth', 2);
grid on;
title('Joint Accelerations');
ylabel('Acceleration (rad/s^2)');
xlabel('Time (seconds)');
legend('Joint 1', 'Joint 2', 'Joint 3', 'Joint 4', 'Joint 5', 'Joint 6', 'Location', 'northeastoutside');

% Overall Title
sgtitle('Cubic Polynomial Trajectory (Joints 1-6)');


% ==========================================
%             ROBOT ANIMATION
% ==========================================

% FIX: Set the data format to 'row' so it accepts your numeric arrays
robot.DataFormat = 'row'; 

figure('Name', 'Robot Motion Animation');
title('Robot Trajectory Animation');

% Calculate the time step 
dt = t_out(2) - t_out(1); 

% Loop through every time sample
for i = 1:length(t_out)
    
    % Extract the 6 joint angles for the current time step
    current_config = position(i, :); 
    
    % Now 'show' will happily accept the row of numbers
    show(robot, current_config, 'PreservePlot', false, 'Frames', 'off');
    
    drawnow;
    pause(dt); 
end