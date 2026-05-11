% =========================================================
% REPORT SCRIPT: Method 1 (Analytical Mass-Inertia Matrix)
% =========================================================
clc; clear; format shortG;

% 1. qe
q = [pi/6, pi/4, 0, pi/3, -pi/4, 0];

% 2. Calculate using your Analytical Method
M = inertia_matrix(q);

% 3. Display for Report
disp('   METHOD 1: ANALYTICAL INERTIA MATRIX M(q)        ');
disp(M);