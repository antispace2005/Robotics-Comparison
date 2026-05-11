clc; clear;

q = [0.3 -0.4 0.2 0.5 -0.3 0.1];
qdot = [0.2 0.1 0.15 0.1 0.05 0.2];

J = jacobian(q);

xdot = J * qdot';

disp("End-effector velocity (task space):");
disp(xdot);

linear_velocity = xdot(1:3);
angular_velocity = xdot(4:6);

qdot1 = [1 0 0 0 0 0]';
qdot2 = [0 1 0 0 0 0]';

xdot1 = J * qdot1;
xdot2 = J * qdot2;

