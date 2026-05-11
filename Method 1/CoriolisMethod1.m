function V = coriolis_centrifugal(q, dq)
    n = 6;
    delta = 1e-6; % Microscopic nudge
    
    % 1. Get the base Mass Matrix
    M_base = inertia_matrix(q);
    
    % 2. Calculate the 3D array of partial derivatives (dM/dq)
    dM_dq = zeros(n, n, n);
    for k = 1:n
        q_nudge = q;
        q_nudge(k) = q_nudge(k) + delta; % Nudge joint k
        
        M_nudge = inertia_matrix(q_nudge);
        
        % Calculate the slope (derivative)
        dM_dq(:,:,k) = (M_nudge - M_base) / delta; 
    end
    
    % 3. Calculate V_i using your exact image formula
    V = zeros(n, 1);
    for i = 1:n
        for j = 1:n
            for k = 1:n
                % dM_ij / dq_k
                term1 = dM_dq(i, j, k); 
                % dM_jk / dq_i
                term2 = dM_dq(j, k, i); 
                
                % The formula from the image
                christoffel_term = term1 - 0.5 * term2;
                
                % Add to the total velocity torque for joint i
                V(i) = V(i) + christoffel_term * dq(j) * dq(k);
            end
        end
    end
end