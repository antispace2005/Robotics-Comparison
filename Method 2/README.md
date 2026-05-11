# ABB IRB 120 Robotics Toolkit

A comprehensive MATLAB toolbox for forward kinematics, inverse kinematics, workspace analysis, dynamics modeling, and trajectory planning for the **ABB IRB 120** 6-DOF industrial robot.

**📚 Complete Documentation:**
- [README.md](README.md) - Main reference (this file)
- See **Trajectory Planning** section below for MATLAB's `polynomialTrajectory` integration

## Quick Start

```matlab
% Initialize the robot
robot = initrobot();

% Compute forward kinematics
q = [0 0 0 0 0 0];  % Joint angles in radians
pos = ForwardKinematics(robot, q);

% Solve inverse kinematics
target = [0.5; 0.3; 0.4];  % Target position [x y z]
q_ik = InverseKinematics(robot, target);

% Generate a smooth 3D trajectory using MATLAB's polynomialTrajectory
waypoints = [[0.4; 0.2; 0.5]', [0.5; 0.3; 0.5]', target'];
times = [0, 2, 4];
pp = piecewisePolynomial(times, waypoints);
trajObj = polynomialTrajectory(pp, 'SampleRate', 100);
[position, ~, velocity] = trajObj();

% Convert trajectory to joint space
nPoints = size(position, 1);
q_traj = zeros(nPoints, 6);
for i = 1:nPoints
    q_traj(i, :) = InverseKinematics(robot, position(i, :)');
end

% Visualize
plot3(position(:,1), position(:,2), position(:,3), 'b-', 'LineWidth', 2);
hold on; plot3(waypoints(:,1), waypoints(:,2), waypoints(:,3), 'ro');
xlabel('X'); ylabel('Y'); zlabel('Z'); title('3D Trajectory');
```

---

## Core Functions

### Robot Initialization

#### `initrobot()` - Load Robot Model
Loads the ABB IRB 120 robot model from the URDF file with proper mesh path configuration.

**Usage:**
```matlab
robot = initrobot();
show(robot);  % Visualize the robot
showdetails(robot);  % Display robot properties
```

**Outputs:**
- `robot` - rigidBodyTree object representing the ABB IRB 120

---

## Kinematics Functions

### `ForwardKinematics(robot, jointAngles)` - End-Effector Position Computation
Computes the 3D position of the end-effector (tool) given joint angles using forward kinematics.

**Usage:**
```matlab
q = [0.5, 0.2, -0.3, 0.1, 0.05, 0.0];  % Joint angles in radians
toolPos = ForwardKinematics(robot, q);
% Returns: toolPos = [x; y; z] (3x1 vector)
```

**Inputs:**
- `robot` - rigidBodyTree object
- `jointAngles` - 1×N or N×1 vector of joint angles in radians

**Outputs:**
- `toolPosition` - 3×1 vector [x; y; z] representing end-effector position

---

### `InverseKinematics(robot, targetPosition, initialGuess)` - Single IK Solution
Solves inverse kinematics for a desired end-effector position, returning a single best solution.

**Usage:**
```matlab
target = [0.4; 0.3; 0.5];  % Desired position [x; y; z]
q_solution = InverseKinematics(robot, target);

% With custom initial guess
q_init = [0, 0, 0, 0, 0, 0];
q_solution = InverseKinematics(robot, target, q_init);

% Get detailed solution info
[q_solution, configStruct, solInfo] = InverseKinematics(robot, target);
```

**Inputs:**
- `robot` - rigidBodyTree object
- `targetPosition` - 1×3 or 3×1 desired end-effector position [x y z]
- `initialGuess` - optional starting configuration (vector or struct, default: home)

**Outputs:**
- `jointAngles` - N×1 vector of joint angles in radians
- `configSol` - configuration structure from solver
- `solInfo` - solver information (status, iterations, residual error)

---

### `InverseKinematicsMultiple(robot, targetPosition, initialGuesses, tolerance)` - Multiple IK Solutions
Finds multiple distinct IK solutions using different seed configurations. Essential for path planning around singularities.

**Usage:**
```matlab
target = [0.4; 0.3; 0.5];
solutions = InverseKinematicsMultiple(robot, target);
% Returns: solutions = [6×N matrix where each row is one solution]

% With custom seeds and tolerance
seeds = {[0 0 0 0 0 0], [pi/2 0 0 0 0 0], [0 pi/2 0 0 0 0]};
[solutions, configs, info] = InverseKinematicsMultiple(robot, target, seeds, 0.01);
```

**Inputs:**
- `robot` - rigidBodyTree object
- `targetPosition` - 1×3 or 3×1 desired position [x y z]
- `initialGuesses` - optional cell array of seed configurations
- `tolerance` - uniqueness threshold in radians (default: 1e-3)

**Outputs:**
- `solutions` - M×6 matrix of unique IK solutions (each row is one solution)
- `solutionConfigs` - 1×M cell array of configuration structs
- `solutionInfo` - 1×M cell array of solver info structs

---

### `AnalyticalInverseKinematics(robot, targetPose, baseName, eeBodyName)` - Closed-Form IK
Computes all exact analytical IK solutions using the Pieper method for 6-DOF manipulators.

**Usage:**
```matlab
% Create target pose (4×4 homogeneous transformation)
targetPose = [0.707  -0.707   0   0.4;
              0.707   0.707   0   0.3;
              0        0      1   0.5;
              0        0      0   1];

solutions = AnalyticalInverseKinematics(robot, targetPose);
% Returns: solutions = [M×6 matrix of all analytical solutions]

% Get additional details
[solutions, aikObj, ikFunc] = AnalyticalInverseKinematics(robot, targetPose);
```

**Inputs:**
- `robot` - rigidBodyTree object
- `targetPose` - 4×4 homogeneous transformation matrix
- `baseName` - optional base body name (default: first body)
- `eeBodyName` - optional end-effector body name (default: last body)

**Outputs:**
- `solutions` - M×6 matrix of all analytical IK solutions
- `aikObj` - analyticalInverseKinematics object (reusable)
- `ikFunc` - generated IK function handle for fast recomputation

---

## Workspace Analysis

### `ReachableWorkspace(robot, numSamples, checkCollisions)` - Workspace Sampling
Maps the robot's reachable workspace by random joint sampling and forward kinematics. Optionally filters self-colliding configurations.

**Usage:**
```matlab
% Generate 5000 random samples with collision checking (default)
[positions, jointSamples, collisionFree] = ReachableWorkspace(robot, 5000);
% positions = [M×3 matrix of end-effector positions]

% Generate samples without collision checking
[positions, jointSamples] = ReachableWorkspace(robot, 5000, false);

% Visualize the workspace
scatter3(positions(:,1), positions(:,2), positions(:,3), 1, collisionFree);
xlabel('X'); ylabel('Y'); zlabel('Z');
title('Reachable Workspace');
```

**Inputs:**
- `robot` - rigidBodyTree object
- `numSamples` - number of random samples (default: 5000)
- `checkCollisions` - logical flag to enable collision checking (default: true)

**Outputs:**
- `positions` - M×3 matrix of end-effector positions
- `jointSamples` - M×N matrix of sampled joint configurations
- `collisionFree` - M×1 logical array indicating collision-free samples

---

### `DexterousWorkspace(robot, numSamples, manipulabilityThreshold)` - Manipulation Capability Workspace
Filters the reachable workspace to regions where the robot has good manipulation capability (high Jacobian manipulability).

**Usage:**
```matlab
% Find workspace where manipulability > 0.01
[dexPositions, dexJoints, manipValues] = DexterousWorkspace(robot, 5000, 0.01);

% Compare with reachable workspace
[reachPos, ~] = ReachableWorkspace(robot, 5000);
figure;
scatter3(reachPos(:,1), reachPos(:,2), reachPos(:,3), 1, 'b.', 'DisplayName', 'Reachable');
hold on;
scatter3(dexPositions(:,1), dexPositions(:,2), dexPositions(:,3), 1, 'r.', 'DisplayName', 'Dexterous');
legend; xlabel('X'); ylabel('Y'); zlabel('Z');
```

**Inputs:**
- `robot` - rigidBodyTree object
- `numSamples` - number of samples (default: 5000)
- `manipulabilityThreshold` - minimum manipulability threshold (default: 0.01)

**Outputs:**
- `dexPositions` - M×3 matrix of dexterous workspace positions (M ≤ numSamples)
- `dexJoints` - M×N matrix of configurations with good manipulability
- `manipValues` - M×1 vector of manipulability measures

---

### `VisualizeWorkspace(reachablePositions, dexterousPositions)` - 3D Workspace Visualization
Creates comprehensive 3D and 2D projection plots of reachable and dexterous workspace points.

**Usage:**
```matlab
[positions, joints] = ReachableWorkspace(robot, 10000, false);
[dexPositions, dexJoints, ~] = DexterousWorkspace(robot, 5000, 0.01);
VisualizeWorkspace(positions, dexPositions);
```

**Inputs:**
- `reachablePositions` - N×3 matrix of reachable workspace points
- `dexterousPositions` - M×3 matrix of dexterous workspace points (optional)

**Outputs:**
- Creates interactive 3D figure with reachable and dexterous points

---

## Jacobian & Singularity Analysis

### `JacobianAnalysis(robot, q, qdot, V_desired, singularityThreshold)` - Jacobian and Singularity Detection
Computes the geometric Jacobian, detects singularities, and maps between task-space and joint-space velocities.

**Usage:**
```matlab
q = [0, 0, 0, 0, 0, 0];

% Basic Jacobian computation
[J, isSingular, manipulability, condJ] = JacobianAnalysis(robot, q);
fprintf('Manipulability: %.4f\n', manipulability);
fprintf('Is singular: %d\n', isSingular);

% Velocity mapping: given joint velocities, compute task-space velocity
qdot = [0.1, 0.2, -0.1, 0.05, 0.02, 0.01];
[J, ~, ~, ~, V_task] = JacobianAnalysis(robot, q, qdot);
% V_task = [angular_velocity; linear_velocity] (6×1)

% Inverse mapping: given desired task-space velocity, compute joint velocities
V_desired = [0; 0; 0; 0.5; 0; 0];  % 0.5 m/s in X direction
[J, ~, ~, ~, ~, qdot_cmd] = JacobianAnalysis(robot, q, [], V_desired);
```

**Inputs:**
- `robot` - rigidBodyTree object
- `q` - joint configuration (numeric vector or struct)
- `qdot` - optional joint velocity vector
- `V_desired` - optional desired task-space velocity [ωx; ωy; ωz; vx; vy; vz]
- `singularityThreshold` - manipulability threshold (default: 1e-6)

**Outputs:**
- `J` - 6×N geometric Jacobian matrix
- `isSingular` - logical flag (true if singular)
- `manipulability` - Yoshikawa manipulability measure = √(det(J·J^T))
- `condJ` - condition number of J
- `V_task` - 6×1 task-space velocity (if qdot provided)
- `qdot_inv` - N×1 joint velocities for V_desired (if provided)
- `sv` - singular values of J

---

### `ExtractDHTable(robot)` - Denavit-Hartenberg Parameters
Extracts D-H parameters and transformation matrices from the robot structure.

**Usage:**
```matlab
[dhParams, transforms] = ExtractDHTable(robot);
disp('D-H Parameters:');
disp(dhParams);
```

**Outputs:**
- `dhParams` - table with columns: Link, a, alpha, d, theta
- `transforms` - cell array of transformation matrices between joints

---

## Dynamics Functions

### `DynamicsModel(robot, q, qdot, qddot)` - Full Inverse Dynamics
Computes all dynamics terms: inertia matrix, Coriolis/centrifugal effects, gravity, and total torque.

**Usage:**
```matlab
q = [0, 0, 0, 0, 0, 0];          % Joint positions
qdot = [0, 0, 0, 0, 0, 0];       % Joint velocities
qddot = [0.1, 0.2, 0, 0.05, 0, 0];  % Joint accelerations

[M, C, G, tau, bias] = DynamicsModel(robot, q, qdot, qddot);

% tau = M*qddot + C + G  (total joint torque required)
% bias = C + G  (bias torque from Coriolis, centrifugal, and gravity)
```

**Inputs:**
- `robot` - rigidBodyTree object
- `q` - joint configuration (numeric vector or struct)
- `qdot` - optional joint velocity (default: zeros)
- `qddot` - optional joint acceleration (default: zeros)

**Outputs:**
- `M` - 6×6 inertia (mass) matrix
- `C` - 6×1 Coriolis and centrifugal effects vector
- `G` - 6×1 gravity vector
- `tau` - 6×1 total joint torque = M·qddot + C + G
- `bias` - 6×1 bias torque = C + G

---

### `InertiaMatrix(robot, q)` - Inertia Matrix
Computes the inertia (mass) matrix M(q) for the given configuration.

**Usage:**
```matlab
q = [0, 0, 0, 0, 0, 0];
M = InertiaMatrix(robot, q);
% M is a 6×6 symmetric positive-definite matrix
eig_vals = eig(M);
fprintf('Minimum inertia eigenvalue: %.4f\n', min(eig_vals));
```

---

### `CoriolisCentrifugal(robot, q, qdot)` - Coriolis and Centrifugal Effects
Computes the Coriolis and centrifugal torque vector.

**Usage:**
```matlab
q = [0, 0, 0, 0, 0, 0];
qdot = [0.1, 0.2, 0, 0, 0.05, 0];
C = CoriolisCentrifugal(robot, q, qdot);
% C is a 6×1 vector
```

---

### `GravityVector(robot, q)` - Gravity Torque
Computes the gravity torque at the given configuration.

**Usage:**
```matlab
q = [0, 0, 0, 0, 0, 0];
G = GravityVector(robot, q);
% G is a 6×1 vector representing torques needed to support the robot against gravity
```

---

## Trajectory Planning

MATLAB's Robotics System Toolbox provides two primary polynomial trajectory generation functions: **cubic** and **quintic**. Both use built-in functions (R2019a+) for reliable, optimized trajectory planning.

### `CubicPolynomialTrajectory` - 3rd-Order Polynomial Trajectories
Generates smooth cubic polynomial trajectories with zero velocity boundary conditions. Continuous acceleration but discontinuous jerk at waypoints.

**Features:**
- 3rd-order polynomial interpolation through waypoints
- Zero velocity at start and end points
- Continuous acceleration profiles
- Fast computation
- Best for: Point-to-point trajectories, simple multi-waypoint paths

**Usage:**
```matlab
robot = initrobot();

% Define waypoints (3 DOF x N waypoints)
wayPoints = [0.4, 0.5; 0.2, 0.3; 0.5, 0.5];  % [x1,x2; y1,y2; z1,z2]
timePoints = [0, 3];  % 3-second trajectory

% Generate cubic trajectory
[position, velocity, acceleration, pp, t] = CubicPolynomialTrajectory(wayPoints, timePoints, 100);
% Returns: 100 samples of position (m x 3), velocity, acceleration

% Convert to joint space
q_traj = zeros(size(position, 1), 6);
for i = 1:size(position, 1)
    q_traj(i, :) = InverseKinematics(robot, position(i, :)');
end

% Visualize
figure;
subplot(2,1,1);
plot3(position(:,1), position(:,2), position(:,3), 'b-', 'LineWidth', 2);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('Cubic Trajectory: Cartesian Space'); grid on; axis equal;

subplot(2,1,2);
plot(t, q_traj);
xlabel('Time (s)'); ylabel('Joint Angle (rad)');
title('Cubic Trajectory: Joint Space');
legend('q1', 'q2', 'q3', 'q4', 'q5', 'q6');
grid on;
```

### `QuinticPolynomialTrajectory` - 5th-Order Polynomial Trajectories
Generates smooth quintic polynomial trajectories with optional velocity and acceleration boundary conditions. Continuous jerk at waypoints.

**Features:**
- 5th-order polynomial interpolation through waypoints
- Optional velocity/acceleration boundary conditions (default: zero)
- Continuous acceleration AND jerk profiles
- Smoother motion profiles than cubic
- Best for: Multi-waypoint paths, precise tracking, reduced vibration

**Usage:**
```matlab
robot = initrobot();

% Define waypoints (3 DOF x N waypoints)
wayPoints = [0.40, 0.48, 0.50; 0.15, 0.30, 0.30; 0.50, 0.52, 0.50];
timePoints = [0, 1.5, 3];

% Generate quintic trajectory (simple: zero boundary conditions)
[position, velocity, acceleration, pp, t] = QuinticPolynomialTrajectory(wayPoints, timePoints, 100);

% With custom velocity constraints
vel_bc = [0, 0.1, 0; 0, 0.2, 0; 0, 0, 0];  % Specify velocity at each waypoint
[position, velocity, acceleration, pp, t] = QuinticPolynomialTrajectory(...
    wayPoints, timePoints, 100, ...
    'VelocityBoundaryCondition', vel_bc);

% With acceleration constraints too
acc_bc = [0, 0.05, 0; 0, 0.1, 0; 0, 0, 0];
[position, velocity, acceleration, pp, t] = QuinticPolynomialTrajectory(...
    wayPoints, timePoints, 100, ...
    'VelocityBoundaryCondition', vel_bc, ...
    'AccelerationBoundaryCondition', acc_bc);

% Convert to joint space
q_traj = zeros(size(position, 1), 6);
for i = 1:size(position, 1)
    q_traj(i, :) = InverseKinematics(robot, position(i, :)');
end

figure;
plot(t, vecnorm(velocity, 2, 2), 'b-', 'LineWidth', 2);
xlabel('Time (s)'); ylabel('Speed (m/s)');
title('Quintic Velocity Profile');
grid on;
```

### Cubic vs Quintic Comparison

| Aspect | Cubic | Quintic |
|--------|-------|---------|
| **Order** | 3rd-order | 5th-order |
| **Continuity** | Position, velocity, acceleration | Position, velocity, acceleration, jerk |
| **Discontinuities** | Jerk discontinuities at waypoints | All smooth |
| **Computation Speed** | Faster | Slightly slower |
| **Smoothness** | Good | Excellent |
| **Best Use** | Simple point-to-point | Precise multi-waypoint paths |
| **Motor Wear** | Moderate | Low (smoother) |

### Complete Multi-Waypoint Example

```matlab
robot = initrobot();

% 6-waypoint circular arc
theta = linspace(0, pi/2, 6)';
radius = 0.1;
center = [0.45, 0.35, 0.5];
wayPoints = [center(1) + radius*cos(theta), ...
             center(2) + radius*sin(theta), ...
             center(3)*ones(size(theta))]';
timePoints = (0:5)' * 0.7;  % 0.7 sec between waypoints

% Use quintic for smooth multi-segment trajectory
[position, velocity, acceleration, pp, t] = QuinticPolynomialTrajectory(...
    wayPoints, timePoints, 250);  % 250 samples total

% Convert to joint space
q_traj = zeros(size(position, 1), 6);
for i = 1:size(position, 1)
    q_traj(i, :) = InverseKinematics(robot, position(i, :)');
end

% Analysis
fprintf('Arc length: %.4f m\n', sum(vecnorm(diff(position), 2, 2)));
fprintf('Max velocity: %.4f m/s\n', max(vecnorm(velocity, 2, 2)));
fprintf('Max acceleration: %.4f m/s²\n', max(vecnorm(acceleration, 2, 2)));

figure;
plot3(position(:,1), position(:,2), position(:,3), 'b-', 'LineWidth', 2);
hold on;
plot3(wayPoints(1,:), wayPoints(2,:), wayPoints(3,:), 'ro', 'MarkerSize', 8);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('6-Waypoint Circular Arc');
grid on; axis equal;
```

### Testing Trajectory Planning

Run the comprehensive test suite:
```matlab
TestTrajectoryPlanning  % 6 test cases comparing cubic, quintic, and performance
```

**Test Cases:**
1. Cubic polynomial - 2-waypoint trajectory
2. Quintic polynomial - 3-waypoint trajectory
3. Cubic vs quintic comparison (velocity, acceleration)
4. Multi-waypoint trajectory (6 waypoints)
5. IK-FK round-trip validation
6. Performance analysis (computation time)

---

% Create linear path with intermediate waypoints
waypoints = [start_pos'; end_pos'];
times = [0, 3];


## Visualization & Testing

### `DisplayRobotPose(robot, jointAngles)` - Robot Configuration Visualization
Visualizes the robot at a specific joint configuration.

**Usage:**
```matlab
q = [0, 0, 0, 0, 0, 0];
DisplayRobotPose(robot, q);
axis equal;
xlabel('X'); ylabel('Y'); zlabel('Z');
title('Robot at Configuration');

% Show multiple poses
figure; hold on;
for angle = linspace(0, pi/2, 5)
    DisplayRobotPose(robot, [angle, 0, 0, 0, 0, 0]);
end
```

---

### `TestIKWithForward(robot, targetPosition)` - IK Verification
Solves IK and verifies each solution using forward kinematics to ensure accuracy.

**Usage:**
```matlab
target = [0.4; 0.3; 0.5];
[solutions, fkPositions, positionErrors] = TestIKWithForward(robot, target);

fprintf('Number of IK solutions: %d\n', size(solutions, 1));
fprintf('Max position error: %.6f\n', max(positionErrors));

% Create figure showing target and IK solutions
figure;
plot3(target(1), target(2), target(3), 'ro', 'MarkerSize', 10, 'LineWidth', 2);
hold on;
plot3(fkPositions(:,1), fkPositions(:,2), fkPositions(:,3), 'bx', 'MarkerSize', 8);
legend('Target', 'IK Solutions'); 
xlabel('X'); ylabel('Y'); zlabel('Z');
```

**Outputs:**
- `solutions` - M×6 matrix of IK solutions
- `fkPositions` - M×3 FK validation of each solution
- `positionErrors` - M×1 Euclidean errors

---

## Demo Scripts

### `TrajectoryDemo` - Complete Trajectory Planning Example
Demonstrates trajectory generation using cubic and quintic polynomials:

```matlab
TrajectoryDemo
% Shows: 1. Cubic polynomial trajectories
%        2. Quintic polynomial trajectories  
%        3. Trajectory visualization and validation
%        4. Joint space conversion via IK
```

---

### `DynamicsDemo` - Dynamics Computation Example
Demonstrates forward and inverse dynamics:

```matlab
DynamicsDemo
% Shows: Inertia matrix, Coriolis/centrifugal, gravity effects,
%        torque computation for given motion
```

---

### `RunDynamicsTests` - Comprehensive Dynamics Testing
Runs all 8 dynamics tests:
1. Static equilibrium
2. Home configuration
3. Velocity effects
4. Acceleration effects
5. Random configurations
6. Matrix properties
7. Energy balance
8. Torque decomposition

```matlab
RunDynamicsTests(robot)
% Displays detailed test results with pass/fail status
```

---

## Trajectory Planning: Comparison & Selection Guide

### When to Use MATLAB's `polynomialTrajectory`

MATLAB's `polynomialTrajectory` object is the **recommended primary method** for all trajectory planning:

**Advantages:**
- ✅ Multi-waypoint support (not limited to 2 points)
- ✅ Built-in velocity and acceleration constraints
- ✅ Smooth piecewise polynomial interpolation
- ✅ Multiple interpolation methods (cubic, makima, etc.)
- ✅ Tested and validated in production environments
- ✅ Full MATLAB Robotics Toolbox support

**Supported Scenarios:**
| Scenario | Method | Example |
|----------|--------|---------|
| Point-to-point 3D motion | `polynomialTrajectory` + IK | 2 Cartesian waypoints |
| Multi-waypoint paths | `polynomialTrajectory` + IK | 5+ 3D waypoints |
| Joint-space motion | `PolynomialTrajectory` (custom) | Direct joint angles |
| Velocity-constrained | `polynomialTrajectory` | Specify velocity at waypoints |

### Helper Functions for Direct Joint-Space Trajectories

For simple joint-space trajectories without complex constraints:

- **`PolynomialTrajectory(q0, qf, t0, tf, order)`** - Point-to-point cubic/quintic
- **`JointSpaceTrajectory(robot, waypoints, timeSegments)`** - Multi-waypoint in joint space
- **`CartesianTrajectory(robot, startPos, endPos, duration, numPoints)`** - Linear 3D motion with IK
- **`PlotTrajectory(q, qd, qdd, t)`** - Joint trajectory visualization
- **`CompareTrajectories(q0, qf, t0, tf)`** - Compare cubic vs quintic

### Task 4: Determine workspace reach
```matlab
[positions, joints] = ReachableWorkspace(robot, 10000);
[dexPositions, ~, ~] = DexterousWorkspace(robot, 10000, 0.01);

fprintf('Reachable: %d points\n', size(positions, 1));
fprintf('Dexterous: %d points\n', size(dexPositions, 1));

VisualizeWorkspace(robot, positions, joints);
```

---

## File Organization

```
Robotics/
├── README.md                              (this file)
├── initrobot.m                            (robot loading)
│
├── ─── KINEMATICS & WORKSPACE ────────────────────
├── ForwardKinematics.m
├── InverseKinematics.m
├── InverseKinematicsMultiple.m
├── AnalyticalInverseKinematics.m
├── DisplayRobotPose.m
├── ReachableWorkspace.m
├── DexterousWorkspace.m
├── VisualizeWorkspace.m
├── JacobianAnalysis.m
├── ExtractDHTable.m
│
├── ─── DYNAMICS ───────────────────────────────────
├── DynamicsModel.m
├── InertiaMatrix.m
├── CoriolisCentrifugal.m
├── GravityVector.m
│
├── ─── TRAJECTORY PLANNING ────────────────────────
├── PolynomialTrajectory.m                 (joint-space helper: point-to-point)
├── JointSpaceTrajectory.m                 (joint-space helper: multi-waypoint)
├── CartesianTrajectory.m                  (joint-space helper: linear 3D)
├── PlotTrajectory.m                       (visualization)
├── CompareTrajectories.m                  (comparison tool)
├── (PRIMARY: use MATLAB's polynomialTrajectory for trajectory planning)
│
├── ─── TESTING & DEMO SCRIPTS ─────────────────────
├── TrajectoryDemo.m                       (trajectory examples)
├── DynamicsDemo.m                         (dynamics computation)
├── RunDynamicsTests.m                     (comprehensive dynamics tests)
├── TestIKWithForward.m                    (IK validation)
├── TestDynamics.m                         (dynamics verification)
│
└── ABB-ird-120/                           (robot URDF and meshes)
    ├── abbIrb120.urdf
    └── meshes/
        └── irb120_3_58/
            ├── collision/
            └── visual/
```

---

## Requirements

- **MATLAB R2019b or later**
- **MATLAB R2023a or later** (for `polynomialTrajectory` object)
- **Robotics System Toolbox**
- **Optional:** Optimization Toolbox (for IK solver acceleration)

---

## Key Concepts

### Configuration Format
- **Struct format** (default): `config.JointPosition` contains [q1, q2, ..., q6]
- **Numeric format**: Direct vector [q1, q2, ..., q6]
- Functions handle both automatically

### Coordinate Systems
- End-effector frame: Tool flange of ABB IRB 120
- Base frame: Fixed at robot base
- All positions: [x, y, z] in meters
- All angles: radians

### Jacobian Singularities
- **Manipulability** = √(det(J·J^T)) ∈ [0, 1]
- **Singular** when manipulability < 1e-6
- **Wrist singularity**: θ5 = 0° or 180° (last joint aligned with second joint)

### Dynamics Convention
- Torque equation: **τ = M(q)·q̈ + C(q,q̇) + G(q)**
- M is always positive definite
- C includes both Coriolis and centrifugal terms

---

## Troubleshooting

### "Could not load mesh" error
Solution: Ensure working directory is set correctly. The URDF path is relative.
```matlab
cd 'c:\Users\Administrator\Desktop\Robotics'
robot = initrobot();
```

### IK solver not converging
Solution: Try multiple initial guesses using `InverseKinematicsMultiple` or provide better initial guess
```matlab
[q, config, info] = InverseKinematics(robot, target, betterGuess);
if ~strcmp(info.Status, 'success')
    fprintf('IK failed: %s\n', info.Status);
end
```

### Trajectory shows discontinuity
Solution: Use quintic (order=5) instead of cubic for smooth acceleration
```matlab
[q, qd, qdd, t] = PolynomialTrajectory(q0, qf, 0, 2, [], [], 5);  % ✓ quintic
```

---

## Performance Tips

1. **Batch IK solutions**: Use `InverseKinematicsMultiple` instead of calling `InverseKinematics` repeatedly
2. **Precompute trajectories**: Generate full trajectory before execution
3. **Cache Jacobians**: Reuse `JacobianAnalysis` output for multiple operations
4. **Workspace sampling**: 5000-10000 samples sufficient for visualization

---

## Citations & References

- ABB IRB 120 specifications: [www.abb.com](https://www.abb.com)
- MATLAB Robotics System Toolbox documentation
- Yoshikawa, T. (1985). "Manipulability of robotic mechanisms"

---

## Version History

- **v1.0** (Apr 2026): Initial release with kinematics, dynamics, and trajectory planning

---

## Contact & Support

For issues or contributions, please refer to your organization's support channels.

