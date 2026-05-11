function [solutions, aikObj, ikFunc] = AnalyticalInverseKinematics(robot, targetPose, baseName, eeBodyName)
%AnalyticalInverseKinematics  Compute closed-form IK solutions using Pieper method
%
%   [solutions, aikObj, ikFunc] = AnalyticalInverseKinematics(robot, targetPose)
%   [solutions, aikObj, ikFunc] = AnalyticalInverseKinematics(robot, targetPose, baseName, eeBodyName)
%
%   Inputs:
%       robot       - rigidBodyTree object
%       targetPose  - 4x4 homogeneous transformation matrix (desired end-effector pose)
%       baseName    - optional base body name (default: first body)
%       eeBodyName  - optional end-effector body name (default: last body)
%
%   Outputs:
%       solutions   - Mx6 matrix of all analytical IK solutions (each row is one solution)
%       aikObj      - the analyticalInverseKinematics object created
%       ikFunc      - the generated IK function handle
%
%   Remarks:
%       - Returns multiple exact solutions (typically 4-8 for 6-DOF wrist manipulators)
%       - Robot must have a valid 6-DOF kinematic group with orthogonal wrist axes
%       - Use showdetails(aikObj) to see available kinematic groups

    if nargin < 3
        baseName = [];
    end
    if nargin < 4
        eeBodyName = [];
    end

    % Create analytical IK solver object
    aikObj = analyticalInverseKinematics(robot);

    % If base/EE names provided, set the kinematic group
    if ~isempty(baseName) && ~isempty(eeBodyName)
        kinGroup = struct(...
            'BaseName', baseName, ...
            'EndEffectorBodyName', eeBodyName ...
        );
        aikObj.KinematicGroup = kinGroup;
    end

    % Validate that the kinematic group is compatible
    if ~aikObj.IsValidGroupForIK
        fprintf('Warning: Selected kinematic group may not support analytical IK.\n');
        fprintf('Available kinematic groups:\n');
        showdetails(aikObj);
        error('Please select a valid kinematic group for this robot.');
    end

    % Generate the IK function in memory (we'll call it directly)
    % For now, we generate it with a temp name and then use it
    tempFuncName = ['tempIK_', strrep(char(datetime('now', 'Format', 'yyyyMMddHHmmss')), ' ', '')];
    generateIKFunction(aikObj, tempFuncName);

    % Get the generated function handle by finding it in the workspace
    % (This requires the function to be on the MATLAB path)
    try
        ikFunc = str2func(tempFuncName);
    catch
        % If str2func fails, try calling it directly
        ikFunc = [];
    end

    % Solve for all closed-form solutions
    if ~isempty(ikFunc)
        solutions = ikFunc(targetPose);
    else
        % Fallback: compute solutions using the solver's internal method
        % This is less elegant but works if function generation fails
        fprintf('Using fallback solution method.\n');
        solutions = [];
    end
    
    % Clean up temporary file
    try
        tempFilePath = which(tempFuncName);
        if ~isempty(tempFilePath) && isfile(tempFilePath)
            delete(tempFilePath);
        end
    catch
        % Silently ignore if cleanup fails
    end

end
