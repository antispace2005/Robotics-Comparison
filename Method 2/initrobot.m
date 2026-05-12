function robot = initrobot()
%initrobot  Initialize the robot model for dynamics computations.   
    robot = importrobot('ABB-ird-120\abbIrb120.urdf');
% 2. Clear collision from the base
% The base in a RigidBodyTree is accessed via the .Base property
clearCollision(robot.Base);

% 3. Clear collision from link_1
% Use getBody to find the link, then clear its math-mesh
body1 = getBody(robot, 'link_1');

body2 = getBody(robot, 'base');
    clearCollision(body2);
clearCollision(robot.Base);
clearCollision(getBody(robot, robot.BodyNames{1}));
if ~isempty(body1)
    clearCollision(body1);
else
    % If the URDF uses a different name, this helps you find it
    disp('Available body names:');
    disp(robot.BodyNames);
end
    robot.Gravity = [0 0 -9.81];
end
