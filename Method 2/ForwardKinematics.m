function toolPosition = ForwardKinematics(robot, jointAngles)
    % ForwardKinematics - Computes the end-effector position using forward kinematics
    %
    % Syntax:
    %   toolPosition = ForwardKinematics(robot, jointAngles)
    %
    % Input:
    %   robot        - rigidBodyTree object
    %   jointAngles  - 1xN or Nx1 vector of joint angles in radians
    %
    % Output:
    %   toolPosition - 3x1 vector [x; y; z] representing the end-effector position
    
    % Get the end-effector body name (last body in the tree)
    endEffectorName = robot.BodyNames{end};
    
    % Convert joint angles vector to configuration structure
    q = homeConfiguration(robot);
    
    for i = 1:length(jointAngles)
        q(i).JointPosition = jointAngles(i);
    end
    
    % Compute the homogeneous transformation matrix from base to end-effector
    T = getTransform(robot, q, endEffectorName);
    
    % Extract the position from the transformation matrix (last column, first 3 rows)
    toolPosition = T(1:3, 4);
end
