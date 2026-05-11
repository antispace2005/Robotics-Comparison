%% --- MAIN SCRIPT SECTION ---

% Initial and Final Joint Angles for the 6 joints
q_start = [0, 0, 0, 0, 0, 0];
q_end   = [pi/4, pi/3, -pi/4, pi/6, pi/6, pi/2]; 

% Velocity Constraints
v_start = [0, 0, 0, 0, 0, 0]; 
v_end   = [0, 0, 0, 0, 0, 0]; 

% Acceleration Constraints (For Quintic) 
a_start = [0, 0, 0, 0, 0, 0];
a_end   = [0, 0, 0, 0, 0, 0];

total_time = 5;       % seconds
traj_type  = 'cubic'; % Can be changed to 'quintic' 

% 2. Call the analytical solver
[pos, vel, accel, t_vec] = PolynomialTrajectory(q_start, q_end, v_start, v_end, a_start, a_end, total_time, traj_type);

% ==========================================
%         TRAJECTORY PLOTTING 
% ==========================================
% Define legend labels for the 6 joints
joint_labels = {'Joint 1', 'Joint 2', 'Joint 3', 'Joint 4', 'Joint 5', 'Joint 6'};

figure('Name', 'Method 1: Analytical Trajectory Planning');

% --- 1. JOINT POSITIONS ---
subplot(3, 1, 1);
plot(t_vec, pos, 'LineWidth', 2);
grid on;
title('Joint Angles (Position)');
ylabel('Angle (rad)');
legend(joint_labels, 'Location', 'best');

% --- 2. JOINT VELOCITIES ---
subplot(3, 1, 2);
plot(t_vec, vel, 'LineWidth', 2);
grid on;
title('Joint Velocities');
ylabel('Velocity (rad/s)');
legend(joint_labels, 'Location', 'best');

% --- 3. JOINT ACCELERATIONS ---
subplot(3, 1, 3);
plot(t_vec, accel, 'LineWidth', 2);
grid on;
title('Joint Accelerations');
ylabel('Acceleration (rad/s^2)');
xlabel('Time (seconds)');
legend(joint_labels, 'Location', 'best');

sgtitle(['Analytical Joint-Space Trajectory - ', upper(traj_type), ' Polynomial']);

%% --- FUNCTION SECTION ---
function [q, qd, qdd, t] = PolynomialTrajectory(q0, qf, v0, vf, a0, af, tf, type)
    % Based on analytical modeling requirements
    sample_rate = 100; 
    num_pts = round(tf * sample_rate) + 1; 
    t = linspace(0, tf, num_pts)';
    
    % Pre-allocate output matrices (Time x 6 Joints)
    q = zeros(num_pts, 6); qd = q; qdd = q;
    
    for j = 1:6
        if strcmpi(type, 'cubic')
            % 3rd-Order: 4 Unknowns (c0, c1, c2, c3)
            % Solve M*C = B where B = [q0; qf; v0; vf]
            M = [1, 0,  0,    0;
                 1, tf, tf^2, tf^3;
                 0, 1,  0,    0;
                 0, 1,  2*tf, 3*tf^2];
            B = [q0(j); qf(j); v0(j); vf(j)];
            C = M\B; % Analytical coefficient vector
            
            q(:,j)   = C(1) + C(2)*t + C(3)*t.^2 + C(4)*t.^3;
            qd(:,j)  = C(2) + 2*C(3)*t + 3*C(4)*t.^2;
            qdd(:,j) = 2*C(3) + 6*C(4)*t; % Note: Acceleration is linear here
            
        elseif strcmpi(type, 'quintic')
            % 5th-Order: 6 Unknowns (c0 to c5)
            % Adds acceleration constraints to solve the jump problem
            M = [1, 0,  0,    0,     0,      0;
                 1, tf, tf^2, tf^3,  tf^4,   tf^5;
                 0, 1,  0,    0,     0,      0;
                 0, 1,  2*tf, 3*tf^2, 4*tf^3, 5*tf^4;
                 0, 0,  2,    0,     0,      0;
                 0, 0,  2,    6*tf,  12*tf^2, 20*tf^3];
            B = [q0(j); qf(j); v0(j); vf(j); a0(j); af(j)];
            C = M\B; 
            
            q(:,j)   = C(1) + C(2)*t + C(3)*t.^2 + C(4)*t.^3 + C(5)*t.^4 + C(6)*t.^5;
            qd(:,j)  = C(2) + 2*C(3)*t + 3*C(4)*t.^2 + 4*C(5)*t.^3 + 5*C(6)*t.^4;
            qdd(:,j) = 2*C(3) + 6*C(4)*t + 12*C(5)*t.^2 + 20*C(6)*t.^3;
        end
    end
end