function [q, qd, qdd, t] = PolynomialTrajectory(q0, qf, v0, vf, a0, af, tf, type)
    % PolynomialTrajectory  Generate cubic or quintic polynomial trajectory
    %
    %   [q, qd, qdd, t] = PolynomialTrajectory(q0, qf, v0, vf, a0, af, tf, type)
    %
    %   Inputs:
    %       q0    - initial joint positions (1x6 vector)
    %       qf    - final joint positions (1x6 vector)
    %       v0    - initial joint velocities (1x6 vector)
    %       vf    - final joint velocities (1x6 vector)
    %       a0    - initial joint accelerations (1x6 vector)
    %       af    - final joint accelerations (1x6 vector)
    %       tf    - total time duration (scalar, seconds)
    %       type  - trajectory type: 'cubic' or 'quintic' (string)
    %
    %   Outputs:
    %       q     - joint positions trajectory (time x 6 joints)
    %       qd    - joint velocities trajectory (time x 6 joints)
    %       qdd   - joint accelerations trajectory (time x 6 joints)
    %       t     - time vector (time x 1)
    %
    %   Description:
    %       Based on analytical polynomial trajectory modeling. Solves for
    %       trajectory coefficients using boundary conditions.
    
    % Sample rate and time vector
    sample_rate = 100; 
    num_pts = round(tf * sample_rate);
    t = linspace(0, tf, num_pts)';
    
    % Pre-allocate output matrices (Time x 6 Joints)
    q = zeros(num_pts, 6); 
    qd = zeros(num_pts, 6); 
    qdd = zeros(num_pts, 6);
    
    for j = 1:6
        if strcmpi(type, 'cubic')
            % 3rd-Order Polynomial: 4 Unknowns (c0, c1, c2, c3)
            % Boundary conditions: position and velocity at start and end
            % Solve M*C = B where B = [q0; qf; v0; vf]
            M = [1, 0,  0,    0;
                 1, tf, tf^2, tf^3;
                 0, 1,  0,    0;
                 0, 1,  2*tf, 3*tf^2];
            B = [q0(j); qf(j); v0(j); vf(j)];
            C = M\B; % Analytical coefficient vector
            
            % Trajectory equations
            q(:,j)   = C(1) + C(2)*t + C(3)*t.^2 + C(4)*t.^3;
            qd(:,j)  = C(2) + 2*C(3)*t + 3*C(4)*t.^2;
            qdd(:,j) = 2*C(3) + 6*C(4)*t; % Acceleration is linear in cubic
            
        elseif strcmpi(type, 'quintic')
            % 5th-Order Polynomial: 6 Unknowns (c0 to c5)
            % Boundary conditions: position, velocity, and acceleration constraints
            % Adds acceleration constraints to avoid discontinuous jumps
            M = [1, 0,  0,    0,     0,      0;
                 1, tf, tf^2, tf^3,  tf^4,   tf^5;
                 0, 1,  0,    0,     0,      0;
                 0, 1,  2*tf, 3*tf^2, 4*tf^3, 5*tf^4;
                 0, 0,  2,    0,     0,      0;
                 0, 0,  2,    6*tf,  12*tf^2, 20*tf^3];
            B = [q0(j); qf(j); v0(j); vf(j); a0(j); af(j)];
            C = M\B; % Solve for coefficients
            
            % Trajectory equations
            q(:,j)   = C(1) + C(2)*t + C(3)*t.^2 + C(4)*t.^3 + C(5)*t.^4 + C(6)*t.^5;
            qd(:,j)  = C(2) + 2*C(3)*t + 3*C(4)*t.^2 + 4*C(5)*t.^3 + 5*C(6)*t.^4;
            qdd(:,j) = 2*C(3) + 6*C(4)*t + 12*C(5)*t.^2 + 20*C(6)*t.^3;
        else
            error('Unknown trajectory type: %s. Use ''cubic'' or ''quintic''.', type);
        end
    end
end
