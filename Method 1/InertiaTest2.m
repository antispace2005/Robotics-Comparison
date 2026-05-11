% =========================================================
% REPORT SCRIPT: Method 2 (RST Mass-Inertia Matrix)
% =========================================================
clc; clear; format shortG;

% 1. Load the Robot
robot = loadrobot('abbIrb120', 'DataFormat', 'column');

% 2. Define q
q = [pi/6, pi/4, 0, pi/3, -pi/4, 0];

% 3. Calculate using the Robotics System Toolbox
M_rst = InertiaMatrix(robot, q);

% 4. Display for Report

disp('   METHOD 2: TOOLBOX INERTIA MATRIX M(q)           ');
disp(M_rst);

% --- HELPER FUNCTIONS ---
function M = InertiaMatrix(robot, q)
    qVec = getJointVector(robot, q);
    
    origDataFormat = robot.DataFormat;
    if strcmp(origDataFormat, 'struct')
        robot.DataFormat = 'column';
    end
    
    M = massMatrix(robot, qVec);
    robot.DataFormat = origDataFormat;
end

function qVec = getJointVector(robot, q)
    homeCfg = homeConfiguration(robot);
    if isstruct(homeCfg)
        if isnumeric(q)
            q = q(:).';
            qVec = q(:);
        else
            qVec = [q.JointPosition]';
        end
    else
        qVec = q(:);
    end
end