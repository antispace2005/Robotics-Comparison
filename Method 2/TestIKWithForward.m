function [solutions, fkPositions, positionErrors] = TestIKWithForward(robot, targetPosition)
%TestIKWithForward Solve IK and verify each solution using forward kinematics.
%
%   [solutions, fkPositions, positionErrors] = TestIKWithForward(robot, targetPosition)
%
%   Inputs:
%       robot          - rigidBodyTree object
%       targetPosition - 1x3 or 3x1 desired end-effector position
%
%   Outputs:
%       solutions      - NxM matrix of IK joint solutions
%       fkPositions    - Nx3 matrix of forward-kinematics tool positions
%       positionErrors - Nx1 vector of Euclidean position errors

    targetPosition = targetPosition(:).';

    % Get multiple IK solutions
    solutions = InverseKinematicsMultiple(robot, targetPosition);

    % If no solutions were found, return empty outputs
    if isempty(solutions)
        fkPositions = zeros(0, 3);
        positionErrors = zeros(0, 1);
        fprintf('No IK solutions were found for target [%.4f %.4f %.4f].\n', targetPosition);
        return;
    end

    nSolutions = size(solutions, 1);
    fkPositions = zeros(nSolutions, 3);
    positionErrors = zeros(nSolutions, 1);

    fprintf('Target position: [%.4f %.4f %.4f]\n', targetPosition);
    fprintf('Checking %d IK solution(s) with forward kinematics...\n\n', nSolutions);

    for i = 1:nSolutions
        q = solutions(i, :);
        fkPos = ForwardKinematics(robot, q);
        fkPositions(i, :) = fkPos(:).';
        positionErrors(i) = norm(fkPositions(i, :) - targetPosition);

        fprintf('Solution %d:\n', i);
        fprintf('  Joint angles: %s\n', mat2str(q, 4));
        fprintf('  FK position : [%.4f %.4f %.4f]\n', fkPositions(i, 1), fkPositions(i, 2), fkPositions(i, 3));
        fprintf('  Error       : %.6f\n\n', positionErrors(i));
    end

    % Optional display
    if nSolutions > 0
        figure;
        hold on;
        grid on;
        axis equal;
        plot3(targetPosition(1), targetPosition(2), targetPosition(3), 'ro', 'MarkerSize', 10, 'LineWidth', 2);
        plot3(fkPositions(:,1), fkPositions(:,2), fkPositions(:,3), 'bx', 'MarkerSize', 10, 'LineWidth', 2);
        legend('Target', 'FK of IK solutions');
        xlabel('X'); ylabel('Y'); zlabel('Z');
        title('IK solutions verified by Forward Kinematics');
    end
end
