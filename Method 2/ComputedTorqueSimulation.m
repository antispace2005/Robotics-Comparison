function history = ComputedTorqueSimulation()
%ComputedTorqueSimulation  Simple simulation loop for computed-torque control.
%
%   This simulates joint-space tracking for the ABB IRB 120 using:
%       tau = M(q)*(qdd_d + Kd*edot + Kp*e) + C(q,qdot)*qdot + g(q)
%
%   The robot is advanced using forward dynamics and simple Euler integration.
%
%   Output:
%       history - struct with time, q, qdot, qd, qdotd, tau, and error logs

    clc; close all;

    robot = initrobot();
    robot.DataFormat = 'column';
    nJoints = numel(homeConfiguration(robot));

    % Simulation settings
    dt = 0.01;
    Tf = 8;
    t = 0:dt:Tf;
    N = numel(t);

    % Controller gains
    Kp = diag([80 80 70 50 30 20]);
    Kd = diag([20 20 18 12 8 5]);

    % Initial conditions
    q = zeros(nJoints, 1);
    qdot = zeros(nJoints, 1);

    % Preallocate logs
    qLog = zeros(N, nJoints);
    qdotLog = zeros(N, nJoints);
    qdLog = zeros(N, nJoints);
    qdotdLog = zeros(N, nJoints);
    qddotdLog = zeros(N, nJoints);
    tauLog = zeros(N, nJoints);
    eLog = zeros(N, nJoints);
    edotLog = zeros(N, nJoints);

    % Desired trajectory: smooth multi-joint sinusoid around a safe offset
    qOffset = [0.0; -0.6; 0.6; 0.0; 0.4; 0.0];
    amp = [0.25; 0.20; 0.15; 0.30; 0.20; 0.25];
    freq = [0.20; 0.18; 0.16; 0.22; 0.15; 0.25];

    fprintf('Running computed-torque simulation...\n');

    for k = 1:N
        tk = t(k);

        % Desired joint trajectory and derivatives
        qd = qOffset + amp .* sin(2*pi*freq*tk);
        qdotd = amp .* (2*pi*freq) .* cos(2*pi*freq*tk);
        qddotd = -amp .* (2*pi*freq).^2 .* sin(2*pi*freq*tk);

        % Control torque
        [tau, e, edot] = ComputedTorqueController(robot, q, qdot, qd, qdotd, qddotd, Kp, Kd);

        % Plant dynamics
        qddot = forwardDynamics(robot, q, qdot, tau);

        % Euler integration
        qdot = qdot + qddot * dt;
        q = q + qdot * dt;

        % Log
        qLog(k, :) = q';
        qdotLog(k, :) = qdot';
        qdLog(k, :) = qd';
        qdotdLog(k, :) = qdotd';
        qddotdLog(k, :) = qddotd';
        tauLog(k, :) = tau';
        eLog(k, :) = e';
        edotLog(k, :) = edot';
    end

    % Package history
    history = struct();
    history.time = t(:);
    history.q = qLog;
    history.qdot = qdotLog;
    history.qd = qdLog;
    history.qdotd = qdotdLog;
    history.qddotd = qddotdLog;
    history.tau = tauLog;
    history.e = eLog;
    history.edot = edotLog;

    % Print summary
    finalError = vecnorm(eLog(end, :));
    rmsError = sqrt(mean(sum(eLog.^2, 2)));
    fprintf('Final tracking error norm: %.6f rad\n', finalError);
    fprintf('RMS tracking error norm:   %.6f rad\n', rmsError);

    % Plots
    figure('Name', 'Computed Torque Simulation', 'Color', 'w');

    subplot(3,1,1);
    plot(t, qdLog, '--', 'LineWidth', 1.2); hold on;
    plot(t, qLog, '-', 'LineWidth', 1.4);
    grid on;
    xlabel('Time (s)'); ylabel('Joint Angle (rad)');
    title('Joint Tracking');
    legend('q_{d1}','q_{d2}','q_{d3}','q_{d4}','q_{d5}','q_{d6}', ...
           'q_1','q_2','q_3','q_4','q_5','q_6', 'Location', 'eastoutside');

    subplot(3,1,2);
    plot(t, eLog, 'LineWidth', 1.2);
    grid on;
    xlabel('Time (s)'); ylabel('Error (rad)');
    title('Tracking Error');
    legend('e_1','e_2','e_3','e_4','e_5','e_6', 'Location', 'eastoutside');

    subplot(3,1,3);
    plot(t, tauLog, 'LineWidth', 1.2);
    grid on;
    xlabel('Time (s)'); ylabel('Torque (N·m)');
    title('Control Torques');
    legend('\tau_1','\tau_2','\tau_3','\tau_4','\tau_5','\tau_6', 'Location', 'eastoutside');

end
