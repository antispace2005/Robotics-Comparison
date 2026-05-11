%% Method 1: Workspace Analysis (Reachable & Dexterous)
% Evaluated via Analytical Kinematics and Yoshikawa Manipulability

% 1. Initialization
num_samples = 20000; % High density for a good-looking report cloud
reachable_points = zeros(3, num_samples);
w_values = zeros(1, num_samples); % Array to store all manipulability scores

% ABB IRB 120 Joint Limits
joint_limits = [
    deg2rad([-165 165]);
    deg2rad([-110 110]);
    deg2rad([-110 70]);
    deg2rad([-160 160]);
    deg2rad([-120 120]);
    deg2rad([-400 400]);
];

disp('Calculating Method 1 workspace. Let it cook for a few seconds...');

% 2. Reachable & Dexterous Calculation Loop
for i = 1:num_samples
    % Generate a random valid joint configuration using our limits
    q_rand = zeros(1, 6);
    for j = 1:6
        min_val = joint_limits(j, 1);
        max_val = joint_limits(j, 2);
        q_rand(j) = min_val + (max_val - min_val) * rand();
    end
    
    % A. Reachable Workspace: Get the XYZ position
    T = forward_kinematics(q_rand);
    pos = T(1:3, 4);
    reachable_points(:, i) = pos;
    
    % B. Calculate Yoshikawa Manipulability
    J = jacobian2(q_rand); 
    
    % Store the manipulability measure for this specific point
    w_values(i) = abs(det(J)); 
end

% 3. Dynamic Thresholding (The Base-MATLAB Fix!)
% Sort all manipulability scores from lowest to highest
sorted_w = sort(w_values, 'ascend');

% Find the exact array index that corresponds to the 85th percentile (top 15%)
threshold_index = floor(0.85 * num_samples);

% Extract the numerical threshold value at that index
threshold = sorted_w(threshold_index);

% Print the threshold so you can see the actual Jacobian math working!
disp(['Dynamically set threshold at w = ', num2str(threshold)]);

% Filter the points: keep only the ones that score higher than the threshold
dexterous_indices = w_values > threshold;
dexterous_points = reachable_points(:, dexterous_indices);
dex_count = size(dexterous_points, 2);

disp(['Calculation complete. Found ', num2str(dex_count), ' highly dexterous points.']);

%% 4. Visualization
figure('Name', 'Method 1 Workspace Analysis', 'Color', 'w', 'Position', [100, 100, 800, 600]);

% Plot the Reachable Workspace (Light Blue, semi-transparent background cloud)
scatter3(reachable_points(1,:), reachable_points(2,:), reachable_points(3,:), ...
    5, [0.2 0.5 0.9], 'filled', 'MarkerFaceAlpha', 0.1);
hold on;

% Plot the Dexterous Workspace (Solid Red core)
scatter3(dexterous_points(1,:), dexterous_points(2,:), dexterous_points(3,:), ...
    15, 'r', 'filled', 'MarkerFaceAlpha', 0.6);

% Formatting for the Report
title('Method 1 Reachable vs. Dexterous Workspace: ABB IRB 120');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
legend('Reachable Workspace', 'Dexterous Workspace', 'Location', 'best');
axis equal; grid on; view(45, 30);