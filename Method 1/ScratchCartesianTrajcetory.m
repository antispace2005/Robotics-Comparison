%% --- MAIN SCRIPT SECTION (Must be at the top) ---

% --- INITIALIZATION ---
% 1. Define Cartesian Boundary Conditions [X, Y, Z, Roll, Pitch, Yaw]
X_start = [0.3, -0.01, 0.4, 0, 1.5, -0.01]; 
X_end   = [0.4, -0.2, 0.5, 0, pi/2, pi/4]; 

% Professor's "Velocity/Acceleration Constraints" for the Cartesian Path
V_start = zeros(1,6); V_end = zeros(1,6); 
A_start = zeros(1,6); A_end = zeros(1,6);
total_time = 5;       
traj_type  = 'quintic'; % The "Selected Function" for the trajectory 

% --- PRE-LOOP: CALCULATE SELECTED FUNCTION COEFFICIENTS ---
% We solve for the polynomial coefficients (C) once so we can evaluate them in the loop.
C_coeffs = get_polynomial_coeffs(X_start, X_end, V_start, V_end, A_start, A_end, total_time, traj_type);

% --- THE LOOP PROCEDURE ---
sample_rate = 100; % Define our frequency
dt = 1/sample_rate; % Our time increment (delta t) 
t = 0; % Start time
i = 1; % Index for storing results

% Initialize storage for plotting
t_vec = 0:dt:total_time;
q_traj = zeros(length(t_vec), 6);

% 5. Go to the beginning of the loop 
while t <= total_time
    
    % 1. Increment the time by t = t + delta_t 
    % (Handled at the end of the loop or by the loop condition)
    
    % 2. Calculate the position and orientation of the hand 
    %    based on the selected function for the trajectory 
    current_Cartesian_Pose = evaluate_polynomial(C_coeffs, t, traj_type);
    
    % 3. Calculate the joint values for the position and orientation 
    %    through the inverse kinematic equations 
    T06_target = pose_to_T06(current_Cartesian_Pose);
    q_current = inverse_kinematics(T06_target);
    
    % 4. Send the joint information to the controller 
    % (In simulation, we store it for the final analysis)
    q_traj(i, :) = q_current;
    
    % Finalizing Step 1 & 5
    t = t + dt; 
    i = i + 1;
end

% --- POST-PROCESSING & PLOTTING ---
% (Calculating velocities/accelerations from the resulting joint angles)
qd_traj  = [zeros(1,6); diff(q_traj) / dt];
qdd_traj = [zeros(1,6); diff(qd_traj) / dt];

% Define legend labels for the 6 joints
joint_labels = {'Joint 1', 'Joint 2', 'Joint 3', 'Joint 4', 'Joint 5', 'Joint 6'};

figure('Name', 'Method 1: Cartesian Trajectory');

subplot(3,1,1); 
plot(t_vec(1:size(q_traj,1)), q_traj, 'LineWidth', 2); 
grid on; 
title('Joint Positions');
legend(joint_labels, 'Location', 'best'); % Added Legend

subplot(3,1,2); 
plot(t_vec(1:size(q_traj,1)), qd_traj, 'LineWidth', 2); 
grid on; 
title('Joint Velocities');
legend(joint_labels, 'Location', 'best'); % Added Legend

subplot(3,1,3); 
plot(t_vec(1:size(q_traj,1)), qdd_traj, 'LineWidth', 2); 
grid on; 
title('Joint Accelerations');
legend(joint_labels, 'Location', 'best'); % Added Legend

sgtitle(['Analytical Cartesian-Space Trajectory - ', upper(traj_type), ' Polynomial']);

%% --- FUNCTION SECTION (Must be at the very bottom) ---
function C = get_polynomial_coeffs(q0, qf, v0, vf, a0, af, tf, type)
    % Solves for the coefficients based on the analytical matrix method
    C = zeros(6, 6); % Up to 6 coefficients for 6 Cartesian variables
    for j = 1:6
        if strcmpi(type, 'cubic')
            M = [1, 0, 0, 0; 1, tf, tf^2, tf^3; 0, 1, 0, 0; 0, 1, 2*tf, 3*tf^2];
            B = [q0(j); qf(j); v0(j); vf(j)];
            C(1:4, j) = M\B;
        else % quintic
            M = [1, 0, 0, 0, 0, 0; 1, tf, tf^2, tf^3, tf^4, tf^5; 0, 1, 0, 0, 0, 0;
                 0, 1, 2*tf, 3*tf^2, 4*tf^3, 5*tf^4; 0, 0, 2, 0, 0, 0; 0, 0, 2, 6*tf, 12*tf^2, 20*tf^3];
            B = [q0(j); qf(j); v0(j); vf(j); a0(j); af(j)];
            C(:, j) = M\B;
        end
    end
end

function pose = evaluate_polynomial(C, t, type)
    % Evaluates the "Selected Function" at time t
    pose = zeros(1, 6);
    for j = 1:6
        if strcmpi(type, 'cubic')
            pose(j) = C(1,j) + C(2,j)*t + C(3,j)*t^2 + C(4,j)*t^3;
        else
            pose(j) = C(1,j) + C(2,j)*t + C(3,j)*t^2 + C(4,j)*t^3 + C(5,j)*t^4 + C(6,j)*t^5;
        end
    end
end

function q = inverse_kinematics(T06)
    % (Your analytical IK code from previous step goes here...)
    px = T06(1,4); py = T06(2,4); pz = T06(3,4);
    nx = T06(1,3); ny = T06(2,3); nz = T06(3,3);
    d6 = 0.072; wx = px - d6 * nx; wy = py - d6 * ny; wz = pz - d6 * nz;
    d1 = 0.290; a2 = 0.270; a3 = 0.070; d4 = 0.302; L3 = sqrt(a3^2 + d4^2); 
    q1 = atan2(wy, wx); r = sqrt(wx^2 + wy^2); s = wz - d1;
    D = (r^2 + s^2 - a2^2 - L3^2) / (2 * a2 * L3); D = max(min(D,1),-1); 
    theta = atan2(D, sqrt(1 - D^2)); q3 = theta - atan2(a3, d4);      
    M = a2 + L3 * sin(theta); N = L3 * cos(theta);
    q2 = atan2(s, r) - atan2(-N, M);
    T03 = forward_kinematics([q1 q2 q3]);
    R03 = T03(1:3,1:3); R06 = T06(1:3,1:3); R36 = R03' * R06;
    q5 = atan2( sqrt(R36(1,3)^2 + R36(2,3)^2), R36(3,3) );
    if abs(sin(q5)) < 1e-6
        q4 = 0; q6 = atan2(-R36(1,2), R36(1,1));
    else
        q4 = atan2(R36(2,3), R36(1,3)); q6 = atan2(R36(3,2), -R36(3,1));
    end
    q = [q1 q2 q3 q4 q5 q6];
end

function T_out = forward_kinematics(q)
    DH = [ 0,      0.290, 0,     -pi/2;
          -pi/2,   0,     0.270,  0;
           0,      0,     0.070, -pi/2;
           0,      0.302, 0,      pi/2;
           0,      0,     0,     -pi/2;
           0,      0.072, 0,      0];
    T = eye(4); 
    for i = 1:length(q)
        theta = q(i) + DH(i,1); d = DH(i,2); a = DH(i,3); alpha = DH(i,4);
        Ti = [cos(theta), -sin(theta)*cos(alpha),  sin(theta)*sin(alpha), a*cos(theta);
              sin(theta),  cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta);
              0,           sin(alpha),             cos(alpha),            d;
              0,           0,                      0,                     1];
        T = T * Ti; 
    end
    T_out = T; 
end

function T06 = pose_to_T06(pose)
    px = pose(1); py = pose(2); pz = pose(3);
    roll = pose(4); pitch = pose(5); yaw = pose(6);
    Rx = [1, 0, 0; 0, cos(roll), -sin(roll); 0, sin(roll), cos(roll)];
    Ry = [cos(pitch), 0, sin(pitch); 0, 1, 0; -sin(pitch), 0, cos(pitch)];
    Rz = [cos(yaw), -sin(yaw), 0; sin(yaw), cos(yaw), 0; 0, 0, 1];
    T06 = eye(4); T06(1:3, 1:3) = Rz * Ry * Rx; T06(1:3, 4) = [px; py; pz];
end