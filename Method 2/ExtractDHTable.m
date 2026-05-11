function [dhTable, bodyNames, jointNames, dhParams] = ExtractDHTable(robot)
%ExtractDHTable  Extract Denavit-Hartenberg parameters from robot
%
%   [dhTable, bodyNames, jointNames, dhParams] = ExtractDHTable(robot)
%
%   Outputs:
%       dhTable   - table with columns: Body, Joint, Type, a, alpha, d, theta, Limits
%       bodyNames - cell array of body names
%       jointNames- cell array of joint names
%       dhParams  - struct array with DH parameters for each joint

    nBodies = numel(robot.Bodies);
    bodyNames = {};
    jointNames = {};
    dhParams = struct([]);

    % Get home configuration for extracting transforms
    homeConfig = homeConfiguration(robot);

    a_vals = [];
    alpha_vals = [];
    d_vals = [];
    theta_vals = [];
    joint_type = {};
    joint_limits = {};

    for i = 1:nBodies
        body = robot.Bodies{i};
        jnt = body.Joint;
        
        bodyNames{i} = body.Name;
        jointNames{i} = jnt.Name;
        joint_type{i} = jnt.Type;

        % Extract D-H parameters by getting transform from parent to this body
        % Use home configuration to get the fixed/base transforms
        if i == 1
            % First body: transform from base
            try
                fixedTform = getTransform(robot, homeConfig, body.Name, 'base');
            catch
                fixedTform = eye(4);
            end
        else
            % Other bodies: transform from parent
            parentBody = robot.Bodies{i-1};
            try
                fixedTform = getTransform(robot, homeConfig, body.Name, parentBody.Name);
            catch
                fixedTform = eye(4);
            end
        end
        
        % Extract translation and rotation
        dh_d = fixedTform(3, 4);
        dh_a = fixedTform(1, 4);
        
        % Extract alpha from rotation matrix (rotation about x-axis)
        R = fixedTform(1:3, 1:3);
        dh_alpha = atan2(R(2,3), R(3,3));
        
        % For revolute joint, theta is the variable; for fixed, extract from rotation
        if strcmp(jnt.Type, 'revolute') || strcmp(jnt.Type, 'prismatic')
            dh_theta = 0; % Variable parameter
            if strcmp(jnt.Type, 'revolute')
                % Try to extract offset from Home position
                homeConfig = homeConfiguration(robot);
                if i <= numel(homeConfig)
                    if isstruct(homeConfig)
                        dh_theta = homeConfig(i).JointPosition;
                    else
                        dh_theta = homeConfig(i);
                    end
                end
            end
        else
            dh_theta = atan2(R(2,1), R(1,1));
        end

        a_vals(i) = dh_a;
        alpha_vals(i) = dh_alpha;
        d_vals(i) = dh_d;
        theta_vals(i) = dh_theta;

        % Get joint limits
        if isprop(jnt, 'PositionLimits') && ~isempty(jnt.PositionLimits)
            limits = jnt.PositionLimits;
            joint_limits{i} = sprintf('[%.2f, %.2f]', limits(1), limits(2));
        else
            joint_limits{i} = 'N/A';
        end

        % Store in struct
        dhParams(i).BodyName = body.Name;
        dhParams(i).JointName = jnt.Name;
        dhParams(i).Type = jnt.Type;
        dhParams(i).a = dh_a;
        dhParams(i).alpha = dh_alpha;
        dhParams(i).d = dh_d;
        dhParams(i).theta = dh_theta;
        dhParams(i).Limits = joint_limits{i};
    end

    % Create table
    dhTable = table(...
        bodyNames(:), ...
        jointNames(:), ...
        joint_type(:), ...
        a_vals(:), ...
        rad2deg(alpha_vals(:)), ...
        d_vals(:), ...
        rad2deg(theta_vals(:)), ...
        joint_limits(:), ...
        'VariableNames', {'Body', 'Joint', 'Type', 'a(m)', 'alpha(deg)', 'd(m)', 'theta(deg)', 'Limits'} ...
    );

    % Display
    fprintf('\n========== DENAVIT-HARTENBERG TABLE ==========\n\n');
    disp(dhTable);
    fprintf('\n============================================\n\n');
end
