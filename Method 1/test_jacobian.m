clc; clear;

q = [0.3 -0.4 0.2 0.5 -0.3 0.1];

J = jacobian(q);

disp("Jacobian:");
disp(J)

q1_vals = linspace(-pi, pi, 50);
det_vals = zeros(size(q1_vals));

for i = 1:length(q1_vals)
    q = [q1_vals(i) 0 0 0 0 0];
    J = jacobian(q);
    det_vals(i) = det(J);
end

plot(q1_vals, det_vals);
title('Singularity Analysis');

