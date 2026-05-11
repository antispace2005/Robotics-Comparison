function TestDynamics(robot)
%TestDynamics  Comprehensive test of robot dynamics functions.
%
%   TestDynamics(robot)
%
%   Tests all dynamics functions with various robot configurations.

    fprintf('\n========== DYNAMICS TEST SUITE ==========\n\n');

    % Get number of joints
    homeCfg = homeConfiguration(robot);
    nJoints = numel(homeCfg);

    % Test 1: Static configuration (zero velocity and acceleration)
    fprintf('TEST 1: Static Configuration (q=0, qdot=0, qddot=0)\n');
    fprintf('-----------------------------------------------\n');
    q_static = zeros(1, nJoints);
    qdot_static = zeros(1, nJoints);
    qddot_static = zeros(1, nJoints);

    [M1, C1, G1, tau1, bias1] = DynamicsModel(robot, q_static, qdot_static, qddot_static);
    fprintf('Inertia matrix M (%.1f x %.1f):\n', size(M1,1), size(M1,2));
    disp(M1);
    fprintf('Coriolis/Centrifugal C:\n');
    disp(C1');
    fprintf('Gravity G:\n');
    disp(G1');
    fprintf('Torque tau (should equal G when qddot=0, qdot=0):\n');
    disp(tau1');
    fprintf('\n');

    % Test 2: Home configuration
    fprintf('TEST 2: Home Configuration\n');
    fprintf('---------------------------\n');
    if isstruct(homeCfg)
        q_home = [homeCfg.JointPosition];
    else
        q_home = homeCfg(:)';
    end
    
    [M2, C2, G2, tau2] = DynamicsModel(robot, q_home, qdot_static, qddot_static);
    fprintf('Gravity G at home config:\n');
    disp(G2');
    fprintf('\n');

    % Test 3: With joint velocities
    fprintf('TEST 3: With Joint Velocities (q=0, qdot=0.5 rad/s, qddot=0)\n');
    fprintf('--------------------------------------------------------------\n');
    qdot_moving = 0.5 * ones(1, nJoints);
    
    [M3, C3, G3, tau3] = DynamicsModel(robot, q_static, qdot_moving, qddot_static);
    fprintf('Coriolis/Centrifugal C (non-zero due to velocity):\n');
    disp(C3');
    fprintf('Torque tau (should be C + G):\n');
    disp(tau3');
    fprintf('\n');

    % Test 4: With joint accelerations
    fprintf('TEST 4: With Joint Accelerations (q=0, qdot=0, qddot=1 rad/s^2)\n');
    fprintf('------------------------------------------------------------------\n');
    qddot_accel = 1.0 * ones(1, nJoints);
    
    [M4, C4, G4, tau4] = DynamicsModel(robot, q_static, qdot_static, qddot_accel);
    fprintf('Torque tau = M*qddot + G (acceleration + gravity):\n');
    disp(tau4');
    fprintf('\n');

    % Test 5: Random configuration
    fprintf('TEST 5: Random Configuration\n');
    fprintf('------------------------------\n');
    rng(42);
    q_rand = 2*pi * (rand(1, nJoints) - 0.5);
    qdot_rand = randn(1, nJoints);
    qddot_rand = randn(1, nJoints);
    
    [M5, C5, G5, tau5] = DynamicsModel(robot, q_rand, qdot_rand, qddot_rand);
    fprintf('Random q, qdot, qddot:\n');
    fprintf('q     = '); disp(q_rand);
    fprintf('qdot  = '); disp(qdot_rand);
    fprintf('qddot = '); disp(qddot_rand);
    fprintf('Computed torque:\n');
    disp(tau5');
    fprintf('\n');

    % Test 6: Property verification
    fprintf('TEST 6: Dynamic Properties Verification\n');
    fprintf('----------------------------------------\n');
    
    % Property: M should be symmetric and positive definite
    M = M5;
    M_sym = M - M';
    fprintf('M symmetry error (should be ~0):\n');
    fprintf('  ||M - M^T|| = %.2e\n', norm(M_sym));
    
    % Check eigenvalues of M (should be positive for PD)
    eigvals = eig(M);
    fprintf('Eigenvalues of M (should be positive):\n');
    disp(eigvals');
    fprintf('Min eigenvalue: %.4f\n', min(eigvals));
    
    fprintf('M is positive definite: %s\n', iif(all(eigvals > 1e-6), 'YES', 'NO'));
    fprintf('\n');

    % Test 7: Energy considerations
    fprintf('TEST 7: Kinetic and Potential Energy\n');
    fprintf('-------------------------------------\n');
    
    % Kinetic energy: KE = 0.5 * qdot^T * M * qdot
    KE = 0.5 * (qdot_rand * M5 * qdot_rand');
    fprintf('Kinetic Energy (KE = 0.5*qdot^T*M*qdot): %.4f J\n', KE);
    
    % Potential energy: PE = -G^T * q (simplified, depends on reference)
    PE = -G5' * q_rand';
    fprintf('Potential Energy term (simplified): %.4f J\n', PE);
    fprintf('Total Energy (KE + PE): %.4f J\n', KE + PE);
    fprintf('\n');

    % Test 8: Torque decomposition
    fprintf('TEST 8: Torque Decomposition\n');
    fprintf('-----------------------------\n');
    tau_inertia = M5 * qddot_rand';
    tau_coriolis = C5;
    tau_gravity = G5;
    tau_total = tau5;
    
    fprintf('Torque components for random state:\n');
    fprintf('  Inertial term  (M*qddot): '); disp(tau_inertia');
    fprintf('  Coriolis term  (C):       '); disp(tau_coriolis');
    fprintf('  Gravity term   (G):       '); disp(tau_gravity');
    fprintf('  Total          (tau):     '); disp(tau_total');
    
    % Verify decomposition
    tau_check = tau_inertia + tau_coriolis + tau_gravity;
    tau_error = norm(tau_check - tau_total);
    fprintf('Decomposition error (should be ~0): %.2e\n', tau_error);
    fprintf('\n');

    fprintf('========== END OF TESTS ==========\n\n');
end

function result = iif(condition, trueVal, falseVal)
    if condition
        result = trueVal;
    else
        result = falseVal;
    end
end
