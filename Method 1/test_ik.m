% =========================================================================
% XYZ INVERSE KINEMATICS TESTER (TA VERSION)
% =========================================================================

% 1. TYPE YOUR DESIRED XYZ COORDINATES HERE (in meters)
target_X = 0.00; 
target_Y = 0.5049; 
target_Z = 0.266;

% =========================================================================
% AUTOMATIC MATH HANDLING (Do not edit below this line)
% =========================================================================

% 2. Auto-Generate a "Neutral" Orientation
% A 6-DOF IK solver mathematically requires an orientation matrix to solve 
% joints 4, 5, and 6. We use the Identity Matrix to maintain a standard, 
% neutral forward-facing tool posture.
R_neutral = eye(3);

% 3. Build the 4x4 Homogeneous Transformation Matrix (T06)
T_target = [R_neutral, [target_X; target_Y; target_Z]; 
            0 0 0,   1];

disp('--- TARGET POSITION ---');
disp(['X: ', num2str(target_X), ' | Y: ', num2str(target_Y), ' | Z: ', num2str(target_Z)]);

% 4. Run the Inverse Kinematics!
q_computed = inverse_kinematics(T_target);

disp(' ');
disp('--- COMPUTED JOINT ANGLES (Degrees) ---');
disp(rad2deg(q_computed));

% =========================================================================
% VERIFICATION
% =========================================================================
T_check = forward_kinematics(q_computed);

actual_X = T_check(1,4);
actual_Y = T_check(2,4);
actual_Z = T_check(3,4);

disp(' ');
disp('--- VERIFICATION: WHERE DID IT ACTUALLY LAND? ---');
disp(['X: ', num2str(actual_X), ' | Y: ', num2str(actual_Y), ' | Z: ', num2str(actual_Z)]);

error_dist = sqrt((target_X - actual_X)^2 + (target_Y - actual_Y)^2 + (target_Z - actual_Z)^2);
if error_dist < 1e-4
    disp('✅ SUCCESS! The IK found the perfect angles for this XYZ.');
else
    disp('❌ FAILED! The angles did not reach the target XYZ.');
end