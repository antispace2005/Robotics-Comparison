% =========================================================
% REPORT SCRIPT: Method 1 (Analytical Coriolis/Centrifugal)
% =========================================================
clc; clear; format shortG;

% 1. Define the Test State
q    = [pi/6; pi/4; 0; pi/3; -pi/4; 0];
qdot = [1.5; -1.0; 0.5; 2.0; 0; 0];

% 2. Calculate using Analytical Method (Finite Differences)
V = coriolis_centrifugal(q, qdot);

% 3. Display for Report
disp('   METHOD 1: ANALYTICAL CORIOLIS & CENTRIFUGAL TERMS     ');
disp('Output Torque Vector V(q, dq) [Nm]:');
for i = 1:6
    fprintf('   Joint %d: %12.4f\n', i, V(i));
end

% --- HELPER FUNCTION ---
function V = coriolis_centrifugal(q, dq)
    n = 6;
    delta = 1e-5; % Microscopic nudge
    
    % 1. Get the base Mass Matrix
    M_base = inertia_matrix(q);
    
    % 2. Calculate the 3D array of partial derivatives (dM/dq)
    dM_dq = zeros(n, n, n);
    for k = 1:n
        q_nudge = q;
        q_nudge(k) = q_nudge(k) + delta; 
        M_nudge = inertia_matrix(q_nudge);
        dM_dq(:,:,k) = (M_nudge - M_base) / delta; 
    end
    
    % 3. Calculate V_i using the Christoffel symbols
    V = zeros(n, 1);
    for i = 1:n
        for j = 1:n
            for k = 1:n
                term1 = dM_dq(i, j, k); 
                term2 = dM_dq(j, k, i); 
                christoffel_term = term1 - 0.5 * term2;
                V(i) = V(i) + christoffel_term * dq(j) * dq(k);
            end
        end
    end
end