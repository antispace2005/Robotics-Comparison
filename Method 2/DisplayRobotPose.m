function DisplayRobotPose(robot, jointAngles)
%DisplayRobotPose Display a rigidBodyTree robot at the given joint angles.
%
%   DisplayRobotPose(robot, jointAngles)
%
%   Inputs:
%       robot        - rigidBodyTree object
%       jointAngles  - Joint configuration as a numeric vector or a
%                      configuration structure array

    if isnumeric(jointAngles)
        fmt = 'struct';
        if isprop(robot, 'DataFormat') && ~isempty(robot.DataFormat)
            fmt = robot.DataFormat;
        end

        if strcmp(fmt, 'row')
            jointAngles = jointAngles(:)';
        elseif strcmp(fmt, 'column')
            jointAngles = jointAngles(:);
        else
            q = homeConfiguration(robot);
            jointAngles = jointAngles(:);
            if numel(jointAngles) ~= numel(q)
                error('Expected %d joint values, but got %d.', numel(q), numel(jointAngles));
            end
            for i = 1:numel(q)
                q(i).JointPosition = jointAngles(i);
            end
            jointAngles = q;
        end
    end

    figure;
    show(robot, jointAngles, 'Visuals', 'on', 'Frames', 'off');
    title('Robot Pose');
    view(3);
    grid on;
    axis equal;
end
