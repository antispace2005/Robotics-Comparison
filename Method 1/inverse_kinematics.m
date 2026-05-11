function q = inverse_kinematics(T06)
    % ==========================================
    % 1. EXTRACT TARGET POSITION & ORIENTATION
    % ==========================================
    px = T06(1,4);
    py = T06(2,4);
    pz = T06(3,4);
    
    nx = T06(1,3);
    ny = T06(2,3);
    nz = T06(3,3);
    
    % ==========================================
    % 2. WRIST CENTER CALCULATION (Decoupling)
    % ==========================================
    d6 = 0.072;
    wx = px - d6 * nx;
    wy = py - d6 * ny;
    wz = pz - d6 * nz;
    
    % ==========================================
    % 3. ROBOT PHYSICAL PARAMETERS (ABB IRB 120)
    % ==========================================
    d1 = 0.290;
    a2 = 0.270;
    a3 = 0.070;
    d4 = 0.302; 
    
    % The true physical length of the forearm (diagonal from joint 3 to wrist)
    L3 = sqrt(a3^2 + d4^2); 
    
    % ==========================================
    % 4. SOLVE BASE & ARM ANGLES (q1, q2, q3)
    % ==========================================
    % Base rotation
    q1 = atan2(wy, wx);
    
    % True planar radius and height to the wrist center
    r = sqrt(wx^2 + wy^2); 
    s = wz - d1;
    
    % The Law of Cosines for the offset elbow
    D = (r^2 + s^2 - a2^2 - L3^2) / (2 * a2 * L3);
    D = max(min(D,1),-1); % Clamp to prevent complex numbers
    
    % q3 (Elbow angle)
    % D is the SINE of the triangle's internal angle due to the robot's shape
    theta = atan2(D, sqrt(1 - D^2)); % Elbow-up solution
    q3 = theta - atan2(a3, d4);      % Phase shift for the physical metal offset
    
    % q2 (Shoulder angle)
    % Project the arm into the 2D plane to find the shoulder lift
    M = a2 + L3 * sin(theta);
    N = L3 * cos(theta);
    q2 = atan2(s, r) - atan2(-N, M);
    
    % ==========================================
    % 5. SOLVE SPHERICAL WRIST ANGLES (q4, q5, q6)
    % ==========================================
    T03 = forward_kinematics([q1 q2 q3]);
    
    R03 = T03(1:3,1:3);
    R06 = T06(1:3,1:3);
    
    % Find the rotation required by the wrist to match the target
    R36 = R03' * R06;
    
    % Extract wrist angles
    q5 = atan2( sqrt(R36(1,3)^2 + R36(2,3)^2), R36(3,3) );
    
    % Singularity check (if q5 is zero, axes 4 and 6 align)
    if abs(sin(q5)) < 1e-6
        q4 = 0;
        q6 = atan2(-R36(1,2), R36(1,1));
    else
        q4 = atan2(R36(2,3), R36(1,3));
        q6 = atan2(R36(3,2), -R36(3,1));
    end
    
    % Output final joint vector
    q = [q1 q2 q3 q4 q5 q6];
end