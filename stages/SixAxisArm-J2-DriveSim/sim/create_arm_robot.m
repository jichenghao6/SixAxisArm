function [robot, layout] = create_arm_robot(includeFixedFingers, detailFolder)
%CREATE_ARM_ROBOT Kinematics, CAD mass data and display geometry.
projectFolder = fileparts(fileparts(mfilename('fullpath')));
layout = jsondecode(fileread(fullfile(projectFolder, 'arm-layout.json')));
if nargin < 2
    detailFolder = '';
end
if isempty(detailFolder)
    massFile = fullfile(projectFolder, 'cad', 'mass-properties.json');
else
    massFile = fullfile(detailFolder, 'rigid-group-mass.json');
end
properties = jsondecode(fileread(massFile));

robot = rigidBodyTree('DataFormat', 'column');
robot.BaseName = 'World';
robot.Gravity = [0 0 -9.81];
addLink(robot, layout, properties, 'Base', robot.BaseName, ...
    'BaseWeld', [], [0 0 0], [], detailFolder, 'Base');
for index = 1:numel(layout.Joints)
    spec = layout.Joints(index);
    parent = layout.Links(strcmp({layout.Links.Name}, spec.Parent));
    child = layout.Links(strcmp({layout.Links.Name}, spec.Child));
    axis = zeros(1, 3);
    axis(spec.Axis + 1) = 1;
    addLink(robot, layout, properties, spec.Child, spec.Parent, spec.Name, ...
        axis, child.Origin - parent.Origin, deg2rad(spec.LimitsDeg(:)'), detailFolder, spec.Child);
end
if includeFixedFingers
    for index = 1:size(layout.Fingers, 1)
        name = "Finger" + index;
        addLink(robot, layout, properties, 'Finger', 'ToolCarrier', ...
            char(name + "Weld"), [], layout.Fingers(index, :), [], detailFolder, char(name));
    end
end
end

function addLink(robot, layout, properties, linkName, parentName, jointName, ...
        axis, offset, limits, detailFolder, bodyName)
massName = linkName;
if ~isempty(detailFolder) && strcmp(linkName, 'Finger')
    jawNames = {'JawLeft','JawRight'};
    massName = jawNames{str2double(bodyName(end))};
end
link = layout.Links(strcmp({layout.Links.Name}, linkName));
mass = properties(strcmp({properties.Name}, massName));
assert(isscalar(link) && isscalar(mass), 'Missing CAD data for %s.', linkName);
body = rigidBody(bodyName);
body.Mass = mass.MassKg;
body.CenterOfMass = mass.CenterM(:)';
% Move the CAD tensor from the center of mass to the rigidBody frame origin.
atCenter = reshape(mass.InertiaKgM2, 3, 3)';
assert(all(eig((atCenter + atCenter')/2) > 0), 'Invalid inertia for %s.', linkName);
center = body.CenterOfMass(:);
tensor = atCenter + body.Mass*(dot(center, center)*eye(3)-center*center');
body.Inertia = [tensor(1,1), tensor(2,2), tensor(3,3), ...
    tensor(2,3), tensor(1,3), tensor(1,2)];

if isempty(axis)
    joint = rigidBodyJoint(jointName, 'fixed');
else
    joint = rigidBodyJoint(jointName, 'revolute');
    joint.JointAxis = axis;
    joint.PositionLimits = limits;
end
setFixedTransform(joint, trvec2tform(offset(:)'));
body.Joint = joint;

if ~isempty(detailFolder)
    mesh = fullfile(detailFolder, 'group_mesh', [massName '.stl']);
    addVisual(body, 'Mesh', mesh);
    addBody(robot, body, parentName);
    return;
end

shapes = link.Shapes;
if isstruct(shapes)
    shapes = num2cell(shapes);
end
for index = 1:numel(shapes)
    shape = shapes{index};
    transform = trvec2tform(shape.Center(:)');
    if strcmp(shape.Kind, 'Cylinder')
        if shape.Axis == 0
            transform = transform * axang2tform([0 1 0 pi/2]);
        elseif shape.Axis == 1
            transform = transform * axang2tform([1 0 0 -pi/2]);
        end
    end
    addVisual(body, shape.Kind, shape.Size(:)', transform);
end
addBody(robot, body, parentName);
end
