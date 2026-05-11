function VisualizeWorkspace(reachablePositions, dexterousPositions)
%VisualizeWorkspace Plot reachable and dexterous workspace points.
%
%   VisualizeWorkspace(reachablePositions)
%   VisualizeWorkspace(reachablePositions, dexterousPositions)
%
%   Inputs:
%       reachablePositions - N-by-3 matrix of reachable workspace points
%       dexterousPositions  - M-by-3 matrix of dexterous workspace points

    if nargin < 2
        dexterousPositions = [];
    end

    figure('Name', 'Workspace Visualization', 'Color', 'w');

    subplot(1, 3, 1);
    scatter3(reachablePositions(:,1), reachablePositions(:,2), reachablePositions(:,3), 8, reachablePositions(:,3), 'filled');
    hold on;
    if ~isempty(dexterousPositions)
        scatter3(dexterousPositions(:,1), dexterousPositions(:,2), dexterousPositions(:,3), 10, 'r', 'filled');
        legend('Reachable', 'Dexterous', 'Location', 'best');
    else
        legend('Reachable', 'Location', 'best');
    end
    title('3D Workspace');
    xlabel('X'); ylabel('Y'); zlabel('Z');
    grid on; axis equal; view(3);

    subplot(1, 3, 2);
    scatter(reachablePositions(:,1), reachablePositions(:,2), 8, reachablePositions(:,3), 'filled');
    hold on;
    if ~isempty(dexterousPositions)
        scatter(dexterousPositions(:,1), dexterousPositions(:,2), 10, 'r', 'filled');
    end
    title('Top View (X-Y)');
    xlabel('X'); ylabel('Y');
    grid on; axis equal;

    subplot(1, 3, 3);
    scatter(reachablePositions(:,1), reachablePositions(:,3), 8, reachablePositions(:,2), 'filled');
    hold on;
    if ~isempty(dexterousPositions)
        scatter(dexterousPositions(:,1), dexterousPositions(:,3), 10, 'r', 'filled');
    end
    title('Side View (X-Z)');
    xlabel('X'); ylabel('Z');
    grid on; axis equal;
end
