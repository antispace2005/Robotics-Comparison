function [J, isSingular, manipulability, condJ, V_task, qdot_inv, sv] = JacobianAnalysis(robot, q, qdot, V_desired, singularityThreshold)
%JacobianAnalysis  Compute Jacobian, singularity, manipulability, and velocity maps
%
%   [J, isSingular, manipulability, condJ, V_task, qdot_inv, sv] = JacobianAnalysis(robot, q)
%   [J, isSingular, manipulability, condJ, V_task, qdot_inv, sv] = JacobianAnalysis(robot, q, qdot, V_desired, singularityThreshold)
%
%   Inputs:
%       robot    - rigidBodyTree
%       q        - joint configuration (numeric vector or configuration struct)
%       qdot     - optional joint velocity vector (same format as q when numeric)
%       V_desired- optional desired task-space velocity [wx;wy;wz;vx;vy;vz]
%       singularityThreshold - optional small positive threshold (default 1e-6)
%
%   Outputs:
%       J            - 6xN geometric Jacobian (angular; linear)
%       isSingular   - logical flag (true if manipulability < threshold)
%       manipulability - Yoshikawa manipulability measure (sqrt(det(J*J')))
%       condJ        - condition number of J
%       V_task       - 6x1 task-space velocity (if qdot provided)
%       qdot_inv     - Nx1 joint velocities to achieve V_desired (if provided)
%       sv           - singular values of J

    if nargin < 5 || isempty(singularityThreshold)
        singularityThreshold = 1e-6;
    end

    % Normalize q into the correct input format for robotics functions
    homeCfg = homeConfiguration(robot);
    isStructCfg = isstruct(homeCfg);

    if isnumeric(q)
        if isStructCfg
            cfg = homeCfg;
            qvec = q(:)';
            if numel(qvec) ~= numel(cfg)
                error('Expected %d joint values, got %d.', numel(cfg), numel(qvec));
            end
            for i = 1:numel(cfg)
                cfg(i).JointPosition = qvec(i);
            end
        else
            if isprop(robot, 'DataFormat') && ~isempty(robot.DataFormat) && strcmp(robot.DataFormat, 'row')
                cfg = q(:)';
            else
                cfg = q(:);
            end
        end
    else
        cfg = q; % assume already configuration struct or appropriate format
    end

    eeName = robot.BodyNames{end};
    J = geometricJacobian(robot, cfg, eeName);

    % Manipulability measures
    if size(J,1) == size(J,2)
        manipulability = abs(det(J));
    else
        JJt = J * J';
        % For non-square J, use sqrt(det(J*J')) as Yoshikawa measure
        manipulability = sqrt(max(0, det(JJt)));
    end

    % Singular values and condition number
    sv = svd(J);
    if any(sv == 0)
        condJ = Inf;
    else
        condJ = sv(1) / sv(end);
    end

    isSingular = manipulability < singularityThreshold;

    % Forward velocity mapping (if qdot supplied)
    if nargin >= 3 && ~isempty(qdot)
        if isnumeric(qdot)
            if ~isStructCfg
                % numeric input expected in vector form matching DataFormat
                if isprop(robot, 'DataFormat') && ~isempty(robot.DataFormat) && strcmp(robot.DataFormat, 'row')
                    qdotVec = qdot(:)';
                else
                    qdotVec = qdot(:);
                end
            else
                qdotVec = qdot(:)';
            end
        else
            % if qdot passed as struct, extract JointPosition
            qdotVec = [qdot.JointPosition];
        end
        V_task = J * qdotVec(:);
    else
        V_task = [];
    end

    % Inverse velocity mapping (if V_desired supplied)
    if nargin >= 4 && ~isempty(V_desired)
        V_desired = V_desired(:);
        qdot_inv = pinv(J) * V_desired;
    else
        qdot_inv = [];
    end
end
