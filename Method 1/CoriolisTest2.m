% =========================================================
% REPORT SCRIPT: Method 2 (RST Coriolis/Centrifugal)
% =========================================================
clc; clear; format shortG;

% 1. Load the Robot
robot = loadrobot('abbIrb120', 'DataFormat', 'column');

% 2. Define the Test State
q    = [pi/6; pi/4; 0; pi/3; -pi/4; 0];
qdot = [1.5; -1.0; 0.5; 2.0; 0; 0];

% 3. Calculate using RST (Recursive Newton-Euler)
C = CoriolisCentrifugal(robot, q, qdot);

% 4. Display for Report
disp(' METHOD 2: RST CORIOLIS & CENTRIFUGAL TERMS   ');

disp('Output Torque Vector C(q, dq) [Nm]:');
for i = 1:6
    fprintf('   Joint %d: %12.4f\n', i, C(i));
end

% --- HELPER FUNCTIONS ---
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