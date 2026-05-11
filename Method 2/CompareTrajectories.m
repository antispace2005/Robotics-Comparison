function CompareTrajectories(t, q_cubic, q_quintic)
%CompareTrajectories  Compare cubic vs quintic polynomial trajectories
%
%   CompareTrajectories(t, q_cubic, q_quintic)

    figure('Name', 'Trajectory Comparison', 'NumberTitle', 'off');

    ndof = size(q_cubic, 2);

    for i = 1:min(ndof, 3)
        subplot(1, min(ndof, 3), i);
        plot(t, q_cubic(:, i), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Cubic');
        hold on;
        plot(t, q_quintic(:, i), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Quintic');
        grid on;
        xlabel('Time (s)');
        ylabel('Position (rad)');
        title(sprintf('Joint %d', i));
        legend();
    end
end
