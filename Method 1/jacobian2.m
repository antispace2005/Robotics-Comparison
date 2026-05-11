function J = jacobian2(q)

% 1. Define Robot Parameters (from DH Table)
a2 = 0.270;
a3 = 0.070;
d4 = 0.302;
d6 = 0.072; % Added d6 for the Flange shift later

% % 2. Define the Test Joint Configuration
% q = [pi/6, pi/4, 0, pi/3, -pi/4, 0];

% Pre-calculate sines and cosines for readability
c1 = cos(q(1)); s1 = sin(q(1));
c2 = cos(q(2)); s2 = sin(q(2));
c4 = cos(q(4)); s4 = sin(q(4));
c5 = cos(q(5)); s5 = sin(q(5));

% Combined angles
c23 = cos(q(2) + q(3));
s23 = sin(q(2) + q(3));

% 3. Calculate Wrist Center terms and Partial Derivatives
r = a2*s2 + a3*s23 + d4*c23;
dr_dq2 = a2*c2 - d4*s23 + a3*c23;
dr_dq3 = a3*c23 - d4*s23;

dz_dq2 = -a2*s2 - d4*c23 - a3*s23;
dz_dq3 = -a3*s23 - d4*c23;

% 4. Build the J11 Block (Linear Velocity from Arm)
J11 = [
    -r*s1,  c1*dr_dq2,  c1*dr_dq3;
     r*c1,  s1*dr_dq2,  s1*dr_dq3;
        0,     dz_dq2,     dz_dq3
];

% 5. Build the J21 Block (Angular Velocity from Arm)
z0 = [0; 0; 1];
z1 = [-s1; c1; 0];
z2 = [-s1; c1; 0];
J21 = [z0, z1, z2];

% 6. Build the J12 Block (Linear Velocity from Wrist)
J12 = zeros(3, 3);

% 7. Build the J22 Block (Angular Velocity from Wrist)
z3 = [
    c1*c23; 
    s1*c23; 
    -s23
];

z4 = [
    c1*s23*s4 - s1*c4; 
    s1*s23*s4 + c1*c4; 
    c23*s4
];

% --- UPDATED z5 EQUATION ---
z5 = [
    c1*(c23*c5 - s23*c4*s5) - s1*s4*s5; 
    s1*(c23*c5 - s23*c4*s5) + c1*s4*s5; 
   -c23*c4*s5 - s23*c5
];
J22 = [z3, z4, z5];

% 8. Assemble the Final Analytical Jacobian (At Wrist Center)
J = [J11, J12; 
                J21, J22];

% disp('--- 1. Analytical Jacobian at Wrist Center (For Report) ---');
% disp(J);

end