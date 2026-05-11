clc; clear;

% Define joint angles (in radians)
q = [pi/2 pi/4 0 0 0 0];

T = forward_kinematics(q)

% Extract position
position = T(1:3,4)
display(position)