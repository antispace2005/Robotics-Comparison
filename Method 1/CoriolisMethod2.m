% =========================================================
% MAIN SCRIPT TO TEST FRIEND's FUNCTION
% =========================================================
clc; clear;

% 1. Load the Robot Model (The rigidBodyTree)
% If you have your URDF file, use: robot = importrobot('your_file.urdf');
% Otherwise, MATLAB has the IRB 120 built-in! Let's use that for testing:
robot = loadrobot('abbIrb120', 'DataFormat', 'column');

% 2. Define the State of the Robot
% Let's use your exact test case position from earlier:
q = [pi/6; pi/4; 0; pi/3; -pi/4; 0];

% 3. Define the Velocities (qdot)
% Let's pretend the base, shoulder, and elbow are all spinning at 1 rad/s
qdot = [1; 1; 1; 0; 0; 0]; 

% 4. RUN THE FUNCTION
C = CoriolisCentrifugal(robot, q, qdot);

% 5. Display the Results
disp('========================================');
disp('Coriolis & Centrifugal Torque Vector (C), Method 2');
disp(C);

% =========================================================
% YOUR FRIEND'S FUNCTIONS (Paste these at the bottom of the script)
% =========================================================
function C = CoriolisCentrifugal(robot, q, qdot)
    qVec = getJointVector(robot, q);
    qdot = qdot(:);
    C = velocityProduct(robot, qVec, qdot);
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