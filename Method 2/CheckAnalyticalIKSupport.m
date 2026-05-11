function CheckAnalyticalIKSupport(robot)
%CheckAnalyticalIKSupport  Display available analytical IK kinematic groups
%
%   CheckAnalyticalIKSupport(robot)
%
%   Displays which kinematic groups support closed-form inverse kinematics.

    try
        aik = analyticalInverseKinematics(robot);
        fprintf('\n=== Analytical IK Support ===\n');
        fprintf('Robot: %s\n', robot.BodyNames{1});
        fprintf('Available kinematic groups:\n\n');
        opts = showdetails(aik);
        
        if ~isempty(opts)
            fprintf('\nTo use a specific group, call:\n');
            fprintf('  [solutions, aikObj, ikFunc] = AnalyticalInverseKinematics(robot, targetPose, baseName, eeBodyName);\n\n');
            fprintf('Example:\n');
            if numel(opts) >= 1
                fprintf('  [solutions, aikObj, ikFunc] = AnalyticalInverseKinematics(robot, targetPose, ''%s'', ''%s'');\n', ...
                    opts(1).KinematicGroup.BaseName, opts(1).KinematicGroup.EndEffectorBodyName);
            end
        end
    catch ME
        fprintf('Error: Could not create analytical IK solver.\n');
        fprintf('Message: %s\n', ME.message);
        fprintf('This robot may not support closed-form IK.\n');
    end
end
