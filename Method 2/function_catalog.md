# Method 2 Function Catalog

Compiled from the MATLAB files in Method 2. This file lists the formal inputs and outputs for every function definition found in the folder.

## Initialization / Core Kinematics

- `initrobot()`
  - Outputs: `robot`

- `ForwardKinematics(robot, jointAngles)`
  - Inputs: `robot`, `jointAngles`
  - Outputs: `toolPosition`

- `InverseKinematics(robot, targetPosition, initialGuess)`
  - Inputs: `robot`, `targetPosition`, `initialGuess`
  - Outputs: `jointAngles`, `configSol`, `solInfo`

- `InverseKinematicsDown(robot, targetPosition, initialGuess)`
  - Inputs: `robot`, `targetPosition`, `initialGuess`
  - Outputs: `jointAngles`, `configSol`, `solInfo`

- `InverseKinematicsMultiple(robot, targetPosition, initialGuesses, tolerance)`
  - Inputs: `robot`, `targetPosition`, `initialGuesses`, `tolerance`
  - Outputs: `solutions`, `solutionConfigs`, `solutionInfo`

- `AnalyticalInverseKinematics(robot, targetPose, baseName, eeBodyName)`
  - Inputs: `robot`, `targetPose`, `baseName`, `eeBodyName`
  - Outputs: `solutions`, `aikObj`, `ikFunc`

- `DisplayRobotPose(robot, jointAngles)`
  - Inputs: `robot`, `jointAngles`

- `TestIKWithForward(robot, targetPosition)`
  - Inputs: `robot`, `targetPosition`
  - Outputs: `solutions`, `fkPositions`, `positionErrors`

## Workspace / Geometry

- `ExtractDHTable(robot)`
  - Inputs: `robot`
  - Outputs: `dhTable`, `bodyNames`, `jointNames`, `dhParams`

- `ReachableWorkspace(robot, numSamples, checkCollisions)`
  - Inputs: `robot`, `numSamples`, `checkCollisions`
  - Outputs: `positions`, `jointSamples`, `collisionFree`

- `DexterousWorkspace(robot, numSamples, manipulabilityThreshold)`
  - Inputs: `robot`, `numSamples`, `manipulabilityThreshold`
  - Outputs: `dexterousPositions`, `dexterousJointSamples`, `manipulabilityValues`, `dexterousMask`, `allPositions`, `allJointSamples`

- `VisualizeWorkspace(reachablePositions, dexterousPositions)`
  - Inputs: `reachablePositions`, `dexterousPositions`

- `CheckAnalyticalIKSupport(robot)`
  - Inputs: `robot`

- `CompareIKMethods(robot, targetPosition)`
  - Inputs: `robot`, `targetPosition`

## Trajectory Planning

- `PolynomialTrajectory(q0, qf, t0, tf, vmax, amax, order)`
  - Inputs: `q0`, `qf`, `t0`, `tf`, `vmax`, `amax`, `order`
  - Outputs: `q`, `qd`, `qdd`, `t`

- `CubicPolynomialTrajectory(wayPoints, timePoints, sampleRate, varargin)`
  - Inputs: `wayPoints`, `timePoints`, `sampleRate`, `varargin`
  - Outputs: `q`, `qd`, `qdd`, `pp`, `t`

- `QuinticPolynomialTrajectory(wayPoints, timePoints, sampleRate, varargin)`
  - Inputs: `wayPoints`, `timePoints`, `sampleRate`, `varargin`
  - Outputs: `q`, `qd`, `qdd`, `pp`, `t`

- `PolynomialTrajectoryAdvanced(robot, waypoints, times, varargin)`
  - Inputs: `robot`, `waypoints`, `times`, `varargin`
  - Outputs: `q_traj`, `qd_traj`, `qdd_traj`, `t`, `pp`

- `JointSpaceTrajectory(waypoints, timepoints, order)`
  - Inputs: `waypoints`, `timepoints`, `order`
  - Outputs: `q_traj`, `qd_traj`, `qdd_traj`, `t_traj`

- `CartesianTrajectory(robot, start_pos, end_pos, duration, num_samples)`
  - Inputs: `robot`, `start_pos`, `end_pos`, `duration`, `num_samples`
  - Outputs: `q_traj`, `cartesian_pos`, `t_traj`

- `TaskSpacePolynomialTrajectory(robot, waypoints3D, times, varargin)`
  - Inputs: `robot`, `waypoints3D`, `times`, `varargin`
  - Outputs: `q_traj`, `pos_traj`, `orient_traj`, `t`

- `PlotTrajectory(t, q, qd, qdd, joint_names)`
  - Inputs: `t`, `q`, `qd`, `qdd`, `joint_names`

- `CompareTrajectories(t, q_cubic, q_quintic)`
  - Inputs: `t`, `q_cubic`, `q_quintic`

- `TestTrajectoryPlanning()`
  - No formal inputs or outputs
  - Local helper functions inside this file:
    - `test_cubic_2waypoint(robot)`
    - `test_quintic_3waypoint(robot)`
    - `test_cubic_vs_quintic(robot)`
    - `test_multisegment_trajectory(robot)`
    - `test_trajectory_validation(robot)`
    - `test_performance_analysis(robot)`

## Dynamics

- `InertiaMatrix(robot, q)`
  - Inputs: `robot`, `q`
  - Outputs: `M`

- `GravityVector(robot, q)`
  - Inputs: `robot`, `q`
  - Outputs: `G`

- `CoriolisCentrifugal(robot, q, qdot)`
  - Inputs: `robot`, `q`, `qdot`
  - Outputs: `C`

- `DynamicsModel(robot, q, qdot, qddot)`
  - Inputs: `robot`, `q`, `qdot`, `qddot`
  - Outputs: `M`, `C`, `G`, `tau`, `bias`

- `DynamicsDemo(robot, q, qdot, qddot)`
  - Inputs: `robot`, `q`, `qdot`, `qddot`

- `ComputedTorqueController(robot, q, qdot, qd, qdotd, qddotd, Kp, Kd)`
  - Inputs: `robot`, `q`, `qdot`, `qd`, `qdotd`, `qddotd`, `Kp`, `Kd`
  - Outputs: `tau`, `e`, `edot`, `M`, `C`, `G`

- `ComputedTorqueSimulation()`
  - Outputs: `history`

- `TestDynamics(robot)`
  - Inputs: `robot`

- `JacobianAnalysis(robot, q, qdot, V_desired, singularityThreshold)`
  - Inputs: `robot`, `q`, `qdot`, `V_desired`, `singularityThreshold`
  - Outputs: `J`, `isSingular`, `manipulability`, `condJ`, `V_task`, `qdot_inv`, `sv`

## Project / Analysis Helpers

- `calculateFK(robot, q)`
  - Inputs: `robot`, `q`
  - Outputs: `T`, `position`, `orientation_rpy`

- `calculateIK(robot, T_target, q_guess)`
  - Inputs: `robot`, `T_target`, `q_guess`
  - Outputs: `q_sol`, `success`, `solInfo`

- `analyzeWorkspace(robot, numSamples)`
  - Inputs: `robot`, `numSamples`

- `analyzeJacobian(robot, q, qdot, V_desired)`
  - Inputs: `robot`, `q`, `qdot`, `V_desired`
  - Outputs: `J`, `isSingular`, `manipulability`, `V_task`, `qdot_inv`

## Local Helpers

- `makeConfigLikeHome(homeConfig, qVec)`
  - Inputs: `homeConfig`, `qVec`
  - Outputs: `q`

- `getJointVector(robot, q)`
  - Inputs: `robot`, `q`
  - Outputs: `qVec`

- `normalizeGain(G, n)`
  - Inputs: `G`, `n`
  - Outputs: `G`

- `iif(condition, trueVal, falseVal)`
  - Inputs: `condition`, `trueVal`, `falseVal`
  - Outputs: `result`

## Notes

- `Final.m` is a script, so it does not define a formal input/output signature.
- `TrajectoryDemo.m`, `RunDynamicsTests.m`, `temp.m`, and `RoboticsProjectMethod 2.m` are script entry points or mixed script/function files.
- `CartesianTrajectoryTest.m` contains local function definitions with signatures:
  - `CartesianTrajectory(robot, start_pos, end_pos, duration, num_samples, traj_type)`
  - `InverseKinematics(robot, targetPosition, initialGuess)`
