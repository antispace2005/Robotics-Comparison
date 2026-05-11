function T_out = forward_kinematics(q)
    DH = dh_parameters();
    T = eye(4); % Identity matrix
    
    % Dynamically check how many joints were passed in
    num_joints = length(q); 
    
    for i = 1:num_joints
        theta = q(i) + DH(i,1); % joint variable
        d     = DH(i,2);
        a     = DH(i,3);
        alpha = DH(i,4);
        
        Ti = dh_transform(theta, d, a, alpha);
        T = T * Ti; % accumulate transformations
    end
    
    T_out = T; % Returns T06 if q has 6 elements, or T03 if q has 3 elements
end