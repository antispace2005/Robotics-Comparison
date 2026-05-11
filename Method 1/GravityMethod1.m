% =========================================================
% REPORT SCRIPT: Method 1 (Analytical Gravity Terms)
% =========================================================
clc; clear; format shortG;

% 1. Define the Test State
q = [pi/6; pi/4; 0; pi/3; -pi/4; 0];

% 2. Calculate using Analytical Method
G = gravity_terms(q);

% 3. Display for Report
disp('   METHOD 1: ANALYTICAL GRAVITY VECTOR G(q)        ');
disp('Output Gravity Torque Vector G(q) [Nm]:');
for i = 1:6
    fprintf('   Joint %d: %12.4f\n', i, G(i));
end

% --- HELPER FUNCTION ---
function G = gravity_terms(q)
    DH = dh_parameters(); 
    m = [3.067, 3.909, 2.944, 1.328, 0.546, 0.137];
    g_vec = [0; 0; -9.81]; % Gravity acts downwards on Z
    
    r_cg_local = [
        9.77e-5, -1.2e-4,  0.23841, 1;
        7.8e-4,  -2.12e-3, 0.10124, 1;
        0.02281,  1.06e-3, 0.05791, 1;
        0.2247,   1.5e-4,  4.1e-4,  1;
       -0.00109,  3.68e-5, 6.22e-5, 1;
       -0.00706, -1.7e-4, -1.32e-6, 1
    ]'; 
    
    Trans = @(x,y,z) [eye(3) [x;y;z]; 0 0 0 1];
    T_URDF_0 = zeros(4,4,6);
    T_URDF_0(:,:,1) = Trans(0, 0, 0);
    T_URDF_0(:,:,2) = T_URDF_0(:,:,1) * Trans(0, 0, 0.29);
    T_URDF_0(:,:,3) = T_URDF_0(:,:,2) * Trans(0, 0, 0.27);
    T_URDF_0(:,:,4) = T_URDF_0(:,:,3) * Trans(0, 0, 0.07);
    T_URDF_0(:,:,5) = T_URDF_0(:,:,4) * Trans(0.302, 0, 0);
    T_URDF_0(:,:,6) = T_URDF_0(:,:,5) * Trans(0.072, 0, 0);
    
    T_DH_0 = zeros(4,4,6);
    T_temp = eye(4);
    for i = 1:6
        Ti = dh_transform(0 + DH(i,1), DH(i,2), DH(i,3), DH(i,4));
        T_temp = T_temp * Ti;
        T_DH_0(:,:,i) = T_temp;
    end
    
    T_offset = zeros(4,4,6);
    for i = 1:6
        T_offset(:,:,i) = T_DH_0(:,:,i) \ T_URDF_0(:,:,i); 
    end

    T = eye(4);
    O = zeros(3,7); 
    Z = zeros(3,7); 
    P_cg_global = zeros(3,6);  
    O(:,1) = [0;0;0];
    Z(:,1) = [0;0;1];
    
    for i = 1:6
        Ti = dh_transform(q(i) + DH(i,1), DH(i,2), DH(i,3), DH(i,4));
        T = T * Ti;
        O(:,i+1) = T(1:3,4);     
        Z(:,i+1) = T(1:3,3);     
        
        T_true_urdf = T * T_offset(:,:,i);
        global_cg_matrix = T_true_urdf * r_cg_local(:, i);
        P_cg_global(:, i) = global_cg_matrix(1:3); 
    end
    
    G = zeros(6,1);
    for k = 1:6 
        Jvk = zeros(3,6);
        for i = 1:k 
            Jvk(:, i) = cross(Z(:, i), (P_cg_global(:, k) - O(:, i)));
        end
        % The gravity equation from your image
        G = G - Jvk' * m(k) * g_vec; 
    end
end