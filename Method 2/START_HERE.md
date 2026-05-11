# ABB IRB 120 Robotics Toolkit - START HERE

Welcome to the comprehensive robotics toolkit for the ABB IRB 120 6-DOF industrial robot!

## 📚 Documentation Structure

```
START HERE (you are here)
    ├─ README.md                    [Complete API Reference]
    ├─ FILE_REFERENCE.md            [File Navigation Guide]
    └─ TRAJECTORY_PLANNING_GUIDE.md [Trajectory Deep Dive]
```

## 🎯 Quick Navigation

**I want to...**
- [ ] **Learn what this toolkit does** → [README.md - Introduction](#readme)
- [ ] **Find a specific function** → [FILE_REFERENCE.md](FILE_REFERENCE.md)
- [ ] **Understand trajectory planning** → [TRAJECTORY_PLANNING_GUIDE.md](TRAJECTORY_PLANNING_GUIDE.md)
- [ ] **See working examples** → [Run Demo Scripts](#demos)
- [ ] **Start coding** → [Quick Start Example](#quick-start)

---

## ⚡ Quick Start (5 Minutes)

### 1. Load the Robot
```matlab
cd 'c:\Users\Administrator\Desktop\Robotics'  % Set working directory
robot = initrobot();                            % Load ABB IRB 120
show(robot);                                    % Visualize
```

### 2. Compute Forward Kinematics
```matlab
q = [0, 0, 0, 0, 0, 0];  % Joint angles in radians
pos = ForwardKinematics(robot, q);
fprintf('End-effector position: [%.3f %.3f %.3f]\n', pos);
```

### 3. Solve Inverse Kinematics
```matlab
target = [0.4; 0.3; 0.5];           % Target [x; y; z] in meters
q_solution = InverseKinematics(robot, target);
fprintf('Joint angles: %s\n', mat2str(q_solution, 3));
```

### 4. Generate a Trajectory
```matlab
q0 = [0, 0, 0, 0, 0, 0];           % Start
qf = q_solution;                     % End (from IK)
[q, qd, qdd, t] = PolynomialTrajectory(q0, qf, 0, 2, [], [], 5);
% q = N×6 position trajectory
% qd = N×6 velocity trajectory  
% qdd = N×6 acceleration trajectory
% t = N×1 time vector
```

### 5. Visualize the Trajectory
```matlab
PlotTrajectory(q, qd, qdd, t);
```

**Done!** You've created and visualized a smooth 2-second trajectory. ✓

---

## 🚀 Next Steps

### For Motion Planning
1. Read: [README.md - Trajectory Planning Section](README.md#trajectory-planning)
2. Learn: [TRAJECTORY_PLANNING_GUIDE.md](TRAJECTORY_PLANNING_GUIDE.md)
3. Run: `AdvancedTrajectoryDemo` for advanced examples

### For Robot Analysis
1. Read: [README.md - Kinematics Section](README.md#kinematics-functions)
2. Try: [README.md - Workspace Analysis](README.md#workspace-analysis)
3. Explore: `JacobianAnalysis()` for singularities

### For Dynamics
1. Read: [README.md - Dynamics Functions](README.md#dynamics-functions)
2. Run: `DynamicsDemo` to see dynamics in action
3. Test: `RunDynamicsTests()` to verify accuracy

---

## 🎯 Common Tasks

### Task: Move robot to home position
```matlab
robot = initrobot();
q_home = [0 0 0 0 0 0];
q_current = [0.2 0.1 -0.1 0 0 0];
[q_traj, ~, ~, t] = PolynomialTrajectory(q_current, q_home, 0, 1, [], [], 5);
% Execute trajectory on robot
```

### Task: Reach a 3D target point
```matlab
target = [0.4; 0.3; 0.5];                              % [x; y; z]
q_target = InverseKinematics(robot, target);
[q_traj, ~, ~, t] = PolynomialTrajectory(q_home, q_target, 0, 2, [], [], 5);
```

### Task: Follow a 3D path
```matlab
% If MATLAB R2023a+:
waypoints3D = [0.4 0.2 0.5; 0.5 0.3 0.5; 0.4 0.5 0.5];
times = [0, 2, 4];
[q_traj, pos_traj, ~, t] = TaskSpacePolynomialTrajectory(robot, waypoints3D, times);

% Otherwise:
[q_traj, pos_traj, t] = CartesianTrajectory(robot, waypoints3D(1,:)', waypoints3D(end,:)', 2);
```

### Task: Check if robot can reach a point
```matlab
target = [0.4; 0.3; 0.5];
try
    q = InverseKinematics(robot, target);
    fprintf('✓ Reachable!\n');
catch
    fprintf('✗ Unreachable\n');
end
```

### Task: Analyze robot singularities
```matlab
q = [0, 0, 0, 0, 0, 0];
[J, isSingular, manipulability] = JacobianAnalysis(robot, q);
fprintf('Manipulability: %.4f\n', manipulability);
fprintf('Singular: %d\n', isSingular);
```

---

## 🎬 Running Demo Scripts

All demos are self-contained and educational:

```matlab
% Basic trajectory examples (~5 min)
TrajectoryDemo

% Advanced trajectory examples (~10 min)
AdvancedTrajectoryDemo

% Dynamics computation example
DynamicsDemo

% Comprehensive dynamics testing (~2 min)
RunDynamicsTests(robot)
```

---

## 📖 Complete Function List

| Function | Purpose | Typical Use |
|----------|---------|------------|
| `initrobot()` | Load robot | Always first |
| `ForwardKinematics()` | Compute position | Verify IK |
| `InverseKinematics()` | Solve single IK | Point-to-point |
| `InverseKinematicsMultiple()` | Find all solutions | Collision avoidance |
| `AnalyticalInverseKinematics()` | Closed-form IK | Fast offline planning |
| `PolynomialTrajectory()` | Simple motion | Default trajectory |
| `PolynomialTrajectoryAdvanced()` | Multi-waypoint splines | Complex paths |
| `CartesianTrajectory()` | 3D linear motion | Tool operation |
| `TaskSpacePolynomialTrajectory()` | Advanced 3D (R2023a+) | Sophisticated paths |
| `JacobianAnalysis()` | Singularities | Motion analysis |
| `DynamicsModel()` | Compute torques | Control, simulation |
| `ReachableWorkspace()` | Sample workspace | Capability analysis |
| `DexterousWorkspace()` | High-dexterity region | Manipulation planning |

*See [FILE_REFERENCE.md](FILE_REFERENCE.md) for complete list of all 29 functions*

---

## 🏗️ Architecture Overview

```
┌─────────────────────────────────────────────┐
│  Your Robotics Application                  │
│  (trajectory planning, control, etc)        │
└─────────────┬───────────────────────────────┘
              │
              ↓
    ┌─────────────────────────┐
    │  ABB IRB 120 Toolkit    │
    │  (29 functions)         │
    └────┬────────┬───────┬───┘
         │        │       │
    ┌────▼─┐ ┌────▼──┐ ┌──▼───┐
    │Kinem │ │Dynamics│ │Traj  │
    │atics │ │        │ │Planni│
    └────┬─┘ └────┬───┘ └──┬───┘
         │        │       │
         └────┬───┴───┬───┘
              │       │
         ┌────▼───────▼────────┐
         │ MATLAB Robotics     │
         │ System Toolbox      │
         │ (R2019b+ required)  │
         └────────────────────┘
```

---

## 🔧 Requirements

**Minimum:**
- MATLAB R2019b or later
- Robotics System Toolbox

**Optional (for advanced features):**
- Curve Fitting Toolbox (for MAKIMA interpolation)
- Optimization Toolbox (speeds up IK)
- MATLAB R2023a+ (for `polynomialTrajectory`)

**Check installation:**
```matlab
ver robotics  % Should show Robotics System Toolbox
```

---

## 📂 File Organization

```
Robotics/
├── 📚 Documentation
│   ├── README.md (complete reference)
│   ├── FILE_REFERENCE.md (this guide)
│   └── TRAJECTORY_PLANNING_GUIDE.md
│
├── 🔧 Functions (29 total)
│   ├── Core: initrobot.m
│   ├── Kinematics: FK, IK (3 versions)
│   ├── Workspace: Reachable, dexterous, visualization
│   ├── Jacobian: Analysis, D-H extraction
│   ├── Dynamics: Model, inertia, Coriolis, gravity
│   ├── Trajectory: 5 methods + visualization
│   └── Testing: IK validation, dynamics tests
│
├── 🎬 Demos (4 scripts)
│   ├── TrajectoryDemo.m (basic)
│   ├── AdvancedTrajectoryDemo.m (advanced)
│   ├── DynamicsDemo.m
│   └── RunDynamicsTests.m
│
└── 🤖 Robot Model
    └── ABB-ird-120/ (URDF + meshes)
```

---

## 💡 Tips & Tricks

### Tip 1: Always set working directory
```matlab
cd 'c:\Users\Administrator\Desktop\Robotics'
robot = initrobot();
```

### Tip 2: Use quintic trajectories for smooth motion
```matlab
% Good (smooth acceleration)
[q,qd,qdd,t] = PolynomialTrajectory(q0, qf, 0, 2, [], [], 5);  % ← 5 = quintic

% Avoid (jerky at start/end)
[q,qd,qdd,t] = PolynomialTrajectory(q0, qf, 0, 2, [], [], 3);  % ← 3 = cubic
```

### Tip 3: Verify IK solutions
```matlab
q_solution = InverseKinematics(robot, target);
pos_check = ForwardKinematics(robot, q_solution);
error = norm(pos_check - target);
fprintf('Position error: %.6f m\n', error);  % Should be < 1e-5
```

### Tip 4: Find multiple IK solutions
```matlab
% For path planning avoiding obstacles:
[all_solutions, ~, ~] = InverseKinematicsMultiple(robot, target);
fprintf('Found %d solutions\n', size(all_solutions, 1));
```

### Tip 5: Analyze robot limitations
```matlab
[pos, joints] = ReachableWorkspace(robot, 10000);
fprintf('Workspace volume: ~%.1f m³\n', volume_estimate(pos));
```

---

## 🆘 Troubleshooting

| Problem | Solution |
|---------|----------|
| "Robot not found" | Set working directory first: `cd 'c:\...Robotics'` |
| "IK has no solution" | Check if target is reachable: `ReachableWorkspace()` |
| "Trajectory is jerky" | Use quintic (order=5) instead of cubic |
| "Function not found" | Make sure you're in Robotics directory |
| "MATLAB R2023a feature error" | Use `CartesianTrajectory()` instead of `TaskSpacePolynomialTrajectory()` |

---

## 📞 Getting Help

1. **For API questions:** See [README.md](README.md)
2. **For function details:** See [FILE_REFERENCE.md](FILE_REFERENCE.md)
3. **For trajectory methods:** See [TRAJECTORY_PLANNING_GUIDE.md](TRAJECTORY_PLANNING_GUIDE.md)
4. **For examples:** Run `TrajectoryDemo` or `AdvancedTrajectoryDemo`
5. **For MATLAB errors:** Check MATLAB documentation: `doc robotics`

---

## 📊 Toolkit Capabilities at a Glance

✅ **Forward Kinematics** - Compute end-effector position from joint angles  
✅ **Inverse Kinematics** - Solve for joint angles given target position  
✅ **Multiple IK Solutions** - Find all kinematically valid configurations  
✅ **Analytical IK** - Closed-form solutions using Pieper method  
✅ **Workspace Analysis** - Reachable and dexterous workspace  
✅ **Singularity Detection** - Jacobian-based analysis  
✅ **Dynamics Modeling** - Inertia, Coriolis, gravity, torques  
✅ **Trajectory Planning** - 5 different trajectory methods  
✅ **Path Visualization** - Publication-quality plots  
✅ **Validation Tools** - Testing and verification functions  

---

## 🎓 Learning Resources

- **MATLAB Robotics Toolbox Documentation:** `doc robotics`
- **Our Toolkit Examples:** `TrajectoryDemo`, `AdvancedTrajectoryDemo`, `DynamicsDemo`
- **ABB IRB 120 Specs:** [www.abb.com](https://www.abb.com)
- **Robotics Theory:** See README.md references

---

## 🚀 Next Actions

### Immediate (Next 5 minutes)
1. [ ] Run `TrajectoryDemo` to see examples
2. [ ] Try `[q,~,~,t] = PolynomialTrajectory([0 0 0 0 0 0], [0.5 0.3 -0.2 0 0 0], 0, 2, [], [], 5);`
3. [ ] Plot result: `PlotTrajectory(q, ~, ~, t);`

### Short-term (Next hour)
4. [ ] Read [README.md - Kinematics](README.md#kinematics-functions)
5. [ ] Try `InverseKinematics()` with different targets
6. [ ] Experiment with `PolynomialTrajectoryAdvanced()` for multi-waypoint motion

### Medium-term (Next day)
7. [ ] Explore [TRAJECTORY_PLANNING_GUIDE.md](TRAJECTORY_PLANNING_GUIDE.md)
8. [ ] Run `AdvancedTrajectoryDemo` for advanced examples
9. [ ] Learn about workspace analysis with `ReachableWorkspace()`

### Long-term (This week)
10. [ ] Understand dynamics with `DynamicsModel()`
11. [ ] Study singularities with `JacobianAnalysis()`
12. [ ] Integrate into your application

---

## 📝 Version Info

- **Toolkit Version:** 1.0 (April 2026)
- **MATLAB Requirement:** R2019b or later
- **Robotics Toolbox:** R2019b or later
- **Total Functions:** 29
- **Code Lines:** ~2,055
- **Documentation Pages:** 3

---

**Welcome to the ABB IRB 120 Robotics Toolkit! Start with the Quick Start above, then explore the resources that interest you. Happy coding! 🤖**

