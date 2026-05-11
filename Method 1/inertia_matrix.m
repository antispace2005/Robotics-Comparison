function M = inertia_matrix(q)
    DH = dh_parameters(); 
    
    % 2. EXTRACT URDF MASSES (Link 1 to Link 6)
    m = [3.067, 3.909, 2.944, 1.328, 0.546, 0.137];
    
    % Added a '1' at the end of each for 4x4 matrix multiplication
    r_cg_local = [
        9.77e-5, -1.2e-4,  0.23841, 1;   % Link 1
        7.8e-4,  -2.12e-3, 0.10124, 1;   % Link 2
        0.02281,  1.06e-3, 0.05791, 1;   % Link 3
        0.2247,   1.5e-4,  4.1e-4,  1;   % Link 4
       -0.00109,  3.68e-5, 6.22e-5, 1;   % Link 5
       -0.00706, -1.7e-4, -1.32e-6, 1    % Link 6
    ]'; 
    
    % 4. EXTRACT LOCAL INERTIA TENSORS (From URDF ixx, iyy, izz, ixy, ixz, iyz)
    I_local = zeros(3,3,6);
    % Link 1
    I_local(:,:,1) = [0.0142175, -1.28579e-5, -2.31364e-5;
                     -1.28579e-5, 0.0144041,   1.93404e-5;
                     -2.31364e-5, 1.93404e-5,  0.0104533];
    % Link 2
    I_local(:,:,2) = [0.0603111,  9.83431e-6,  5.72407e-5;
                      9.83431e-6, 0.041569,   -0.00050497;
                      5.72407e-5,-0.00050497,  0.0259548];
    % Link 3
    I_local(:,:,3) = [0.00835606,-8.01545e-5,  0.00142884;
                     -8.01545e-5, 0.016713,   -0.000182227;
                      0.00142884,-0.000182227, 0.0126984];
    % Link 4
    I_local(:,:,4) = [0.00284661,-2.12765e-5, -1.6435e-5;
                     -2.12765e-5, 0.00401346,  1.31336e-5;
                     -1.6435e-5,  1.31336e-5,  0.0052535];
    % Link 5
    I_local(:,:,5) = [0.000404891, 1.61943e-6,  8.46805e-7;
                      1.61943e-6,  0.000892825,-1.51792e-8;
                      8.46805e-7, -1.51792e-8,  0.000815468];
    % Link 6
    I_local(:,:,6) = [0.001, 0, 0;
                      0, 0.001, 0;
                      0, 0, 0.001];

    % =================================================================
    % ADDED FIX: COMPUTE DH-to-URDF OFFSETS 
    % This measures the mathematical leash between DH and CAD frames at q=0
    % =================================================================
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
        % Calculate DH transforms at q=0
        Ti = dh_transform(0 + DH(i,1), DH(i,2), DH(i,3), DH(i,4));
        T_temp = T_temp * Ti;
        T_DH_0(:,:,i) = T_temp;
    end

    T_offset = zeros(4,4,6);
    for i = 1:6
        % The bridge matrix: From DH back to reality
        T_offset(:,:,i) = T_DH_0(:,:,i) \ T_URDF_0(:,:,i); 
    end
    % =================================================================

    % 5. INITIALIZE KINEMATICS TRACKING ARRAYS
    T = eye(4);
    O = zeros(3,7); 
    Z = zeros(3,7); 
    R_matrices = zeros(3,3,6); 
    P_cg_global = zeros(3,6);  
    O(:,1) = [0;0;0];
    Z(:,1) = [0;0;1];
    
    % 6. FORWARD KINEMATICS (Building the Skeleton & locating CMs)
    for i = 1:6
        theta = q(i) + DH(i,1);
        d     = DH(i,2);
        a     = DH(i,3);
        alpha = DH(i,4);
        
        Ti = dh_transform(theta, d, a, alpha);
        T = T * Ti;
        
        O(:,i+1) = T(1:3,4);     % DH Global position (Crucial for Jacobians)
        Z(:,i+1) = T(1:3,3);     % DH Global Z-axis (Crucial for Jacobians)
        
        % --- THE FIX IS APPLIED HERE ---
        % Pull the DH frame back to the physical motor housing
        T_true_urdf = T * T_offset(:,:,i);
        
        % Calculate global coordinate of this link's Center of Mass using the TRUE physical frame
        global_cg_matrix = T_true_urdf * r_cg_local(:, i);
        P_cg_global(:, i) = global_cg_matrix(1:3); 
        
        % Save the TRUE rotation matrix for inertia mapping
        R_matrices(:,:,i) = T_true_urdf(1:3, 1:3); 
    end
    
    % 7. BUILD THE MASS MATRIX M(q)
    M = zeros(6,6); % Initialize the 6x6 matrix
    
    for k = 1:6 % Loop through every link's Center of Mass
        Jvk = zeros(3,6);
        Jwk = zeros(3,6);
        
        % Calculate Jacobians strictly using DH Z and O vectors
        for i = 1:k 
            Jvk(:, i) = cross(Z(:, i), (P_cg_global(:, k) - O(:, i)));
            Jwk(:, i) = Z(:, i);
        end
        
        R_k = R_matrices(:,:,k);
        I_global_k = R_k * I_local(:,:,k) * R_k';
        
        M = M + (Jvk' * m(k) * Jvk) + (Jwk' * I_global_k * Jwk);
    end
end