robot = loadrobot('abbIrb120', 'DataFormat', 'struct');
robot.Gravity = [0; 0; -9.81]; % Ensure gravity matches Method 1 exactly

% 2. Define the Test State
q = [pi/6; pi/4; 0; pi/3; -pi/4; 0];

% 3. Calculate using RST
G_rst = GravityVector(robot, q);

% 4. Display for Report
disp(' METHOD 2: TOOLBOX GRAVITY VECTOR G(q)             ');
disp('Output Gravity Torque Vector G(q) [Nm]:');
for i = 1:6
    fprintf('   Joint %d: %12.4f\n', i, G_rst(i));
end


function G = GravityVector(robot, q)
%GravityVector  Compute the gravity torque vector.
%
%   G = GravityVector(robot, q)
%
%   Inputs:
%       robot - rigidBodyTree object
%       q     - joint configuration (numeric vector or configuration struct)
%
%   Output:
%       G - gravity vector

    qVec = getJointVector(robot, q);
    
    % Dynamics functions require DataFormat to be 'column' or 'row', not 'struct'
    origDataFormat = robot.DataFormat;
    if strcmp(origDataFormat, 'struct')
        robot.DataFormat = 'column';
    end
    
    G = gravityTorque(robot, qVec);
    
    % Restore original DataFormat
    robot.DataFormat = origDataFormat;
end

function qVec = getJointVector(robot, q)
    homeCfg = homeConfiguration(robot);
    if isstruct(homeCfg)
        if isnumeric(q)
            q = q(:).';
            if numel(q) ~= numel(homeCfg)
                error('Expected %d joint values, got %d.', numel(homeCfg), numel(q));
            end
            qVec = q(:);
        else
            qVec = [q.JointPosition]';
        end
    else
        qVec = q(:);
    end
end