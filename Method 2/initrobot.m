function robot = initrobot()
%initrobot  Initialize the robot model for dynamics computations.   
    robot = importrobot('ABB-ird-120\abbIrb120.urdf');
    robot.Gravity = [0 0 -9.81];
end
