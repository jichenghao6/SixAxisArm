function model = build_pick_place(useDetailedCad)
%BUILD_PICK_PLACE Build a force-actuated robot and a free, contact-driven cube.
if nargin < 1
    useDetailedCad = false;
end
folder = fileparts(mfilename('fullpath'));
model = 'SixAxisPickPlace';
detailFolder = '';
if useDetailedCad
    detailFolder = fullfile(fileparts(folder), 'detail');
    folder = fullfile(detailFolder, 'sim');
    if ~isfolder(folder)
        mkdir(folder);
    end
    model = 'SixAxisPickPlace_Detail';
end
[robot, layout] = create_arm_robot(false, detailFolder);
robotWithFingers = create_arm_robot(true, detailFolder);
finger = layout.Links(strcmp({layout.Links.Name}, 'Finger'));
fingerShape = finger.Shapes;
padCenter = mean(layout.Fingers, 1) + fingerShape.Center(:)';
plan = plan_pick_place(robot, padCenter);

if bdIsLoaded(model)
    error('Close %s before rebuilding it.', model);
end
oldFolder = cd(folder);
folderCleanup = onCleanup(@() cd(oldFolder)); %#ok<NASGU>
smimport(robot, 'ModelName', model);
load_system('nesl_utility');
library = libraries();
config = find_system(model, 'SearchDepth', 1, 'MaskType', 'Mechanism Configuration');
assert(isscalar(config), 'Expected one mechanism configuration.');
set_param(config{1}, 'UniformGravity', 'Constant', 'GravityVector', '[0 0 -9.81]');
set_param(model, 'StopTime', num2str(plan.StopTime), 'Solver', 'ode15s', ...
    'MaxStep', '0.010', 'RelTol', '3e-4', 'AbsTol', '1e-6', ...
    'SaveTime', 'on', 'ReturnWorkspaceOutputs', 'on');

workspace = get_param(model, 'ModelWorkspace');
assignin(workspace, 'pickPlacePlan', plan);
assignin(workspace, 'useDetailedCad', useDetailedCad);
assignin(workspace, 'jawCommand', timeseries(plan.JawForce, plan.Time));
addArmControl(model, layout, plan, library, robotWithFingers);
armTip = exposeToolCarrierFrame(model);
world = add_block(library.World, [model '/WorkcellWorld'], ...
    'Position', [60 1000 125 1040]);
worldPorts = get_param(world, 'PortHandles');

tableMount = rigidTransform(model, library, 'TableMount', [0.20 0.12 -0.025], 0, [180 980 245 1020]);
connect(model, worldPorts.RConn, tableMount.LConn);
table = brick(model, library, 'Table', [0.70 0.58 0.05], 10, ...
    '[0.26 0.32 0.38]', [320 980 390 1020]);
connect(model, tableMount.RConn, table.Frame);
surfaceOrigin = rigidTransform(model, library, 'TableSurfaceOrigin', ...
    [0.20 0.12 plan.TableHeight], 0, [180 910 245 950]);
connect(model, worldPorts.RConn, surfaceOrigin.LConn);
surface = add_block(library.Grid, [model '/TableSurface'], 'Position', [320 910 390 950], ...
    'XGridVector', '[-0.35 0.35]', 'YGridVector', '[-0.29 0.29]', ...
    'ZHeights', 'zeros(2)', 'GraphicType', 'None');
surfaceGeometry = attachGeometry(model, surface, surfaceOrigin.RConn);

workOrigin = rigidTransform(model, library, 'InitialCubeCenter', plan.Pick, 0, [180 1060 245 1100]);
connect(model, worldPorts.RConn, workOrigin.LConn);
cubeJoint = add_block(library.Free, [model '/FreeCube6DOF'], 'Position', [320 1060 385 1100]);
cubePorts = get_param(cubeJoint, 'PortHandles');
connect(model, workOrigin.RConn, cubePorts.LConn);
cube = brick(model, library, 'Cube40mm120g', repmat(plan.CubeSide, 1, 3), ...
    plan.CubeMass, '[0.10 0.75 0.90]', [470 1060 550 1100]);
connect(model, cubePorts.RConn, cube.Frame);

coordinates = 'xyz';
for index = 1:3
    coordinate = coordinates(index);
    output = enableOutput(cubeJoint, ['P' coordinate 'SensePosition']);
    record(model, library, output, ['cube_d' coordinate], 'm', [470 1150+55*index]);
end
half = plan.CubeSide/2;
[x, y, z] = ndgrid([-half half]);
cubeCorners = pointCloud(model, library, 'CubeCorners', [x(:) y(:) z(:)], ...
    cubePorts.RConn, [520 1120 600 1160]);
addContact(model, library, 'TableContact', surfaceGeometry, cubeCorners, ...
    [0.40 0.32], 'table_normal', [690 1000]);

fingerSize = fingerShape.Size(:)';
fingerMass = prod(fingerSize)*finger.Density;
if useDetailedCad
    detailProperties = jsondecode(fileread(fullfile(detailFolder, 'rigid-group-mass.json')));
    jawNames = {'JawLeft','JawRight'};
end
for index = 1:2
    prefix = ['Jaw' num2str(index)];
    row = 1350 + 205*index;
    mount = rigidTransform(model, library, [prefix 'Mount'], layout.Fingers(index,:), ...
        90*sign(layout.Fingers(index,2)), [180 row 245 row+40]);
    connect(model, armTip, mount.LConn);
    slide = add_block(library.Slide, [model '/' prefix 'Prismatic'], ...
        'Position', [320 row 385 row+40]);
    set_param(slide, 'SpringStiffness', '140', 'DampingCoefficient', '16', ...
        'PositionTargetSpecify', 'on', 'LowerLimitSpecify', 'on', ...
        'LowerLimitBound', '-0.001', 'UpperLimitSpecify', 'on', 'UpperLimitBound', '0.024');
    slidePorts = get_param(slide, 'PortHandles');
    connect(model, mount.RConn, slidePorts.LConn);
    padMount = rigidTransform(model, library, [prefix 'PadCenter'], ...
        [fingerShape.Center(1) 0 0], 0, [440 row 505 row+40]);
    connect(model, slidePorts.RConn, padMount.LConn);
    if useDetailedCad
        weld = rigidTransform(model, library, [prefix 'CADFrame'], [0 0 0], ...
            -90*sign(layout.Fingers(index,2)), [430 row-43 500 row-8]);
        connect(model, slidePorts.RConn, weld.LConn);
        jaw = detailProperties(strcmp({detailProperties.Name}, jawNames{index}));
        addDetailedFinger(model, library, weld.RConn, detailFolder, jaw, [535 row-43 610 row-8]);
    else
        pad = brick(model, library, [prefix 'ContactPad'], fingerSize([1 3 2]), ...
            fingerMass, '[0.70 0.74 0.78]', [550 row 620 row+40]);
        connect(model, padMount.RConn, pad.Frame);
    end
    forcePort = enableInput(slide, 'TorqueActuationMode', 'InputTorque');
    command = timeSource(model, [prefix 'ForceCommand'], 'jawCommand', [60 row+80]);
    drive(model, library, command, forcePort, [prefix 'Force'], 'N', [180 row+80]);
    jawPosition = enableOutput(slide, 'SensePosition');
    record(model, library, jawPosition, ['jaw_' num2str(index)], 'm', [450 row+65]);
    measurePadCenter(model, library, prefix, armTip, padMount.RConn, [980 row]);
    % Four points on the inward-facing pad surface provide distributed contact.
    padLengthSamples = fingerSize(1)*[0.04 0.33];
    if useDetailedCad
        % CAD rubber ribs at 25 and 41 mm from the jaw carriage origin.
        padLengthSamples = [0.025 0.041] - fingerShape.Center(1);
    end
    [x, y] = ndgrid(padLengthSamples, fingerSize(3)*[-0.35 0.35]);
    points = [x(:), y(:), repmat(fingerSize(2)/2, numel(x), 1)];
    padPoints = pointCloud(model, library, [prefix 'ContactPoints'], points, ...
        padMount.RConn, [550 row+46 620 row+80]);
    addContact(model, library, [prefix 'CubeContact'], cube.Geometry, padPoints, ...
        [0.65 0.52], ['jaw_normal_' num2str(index)], [690 row]);
end

save_system(model, fullfile(folder, [model '.slx']));
end

function armTip = exposeToolCarrierFrame(model)
% smimport aligns revolute primitives with Z. The body frame is inside ToolCarrier.
carrier = [model '/ToolCarrier'];
reference = get_param([carrier '/ReferenceFrame'], 'PortHandles');
port = add_block('built-in/PMIOPort', [carrier '/JawMountFrame'], ...
    'Side', 'Right', 'Position', [285 195 310 215]);
physicalPort = get_param(port, 'PortHandles');
connect(carrier, reference.RConn, [physicalPort.LConn physicalPort.RConn]);
ports = get_param(carrier, 'PortHandles');
armTip = ports.RConn;
assert(isscalar(armTip), 'The tool carrier must expose one jaw mounting frame.');
end

function addArmControl(model, layout, plan, library, robotWithFingers)
% Feedforward inverse dynamics and measured angle/rate feedback drive each motor.
kp = [100 170 130 40 42 24];
kd = [2.8 4.5 3.0 0.65 0.75 0.40];
torqueLimit = [8 12 9 4 4 2.5];
q = plan.Angles;
dq = zeros(size(q));
ddq = zeros(size(q));
for index = 1:size(q, 2)
    dq(:,index) = gradient(q(:,index), plan.Time);
    ddq(:,index) = gradient(dq(:,index), plan.Time);
end
ff = zeros(size(q));
for index = 1:height(q)
    ff(index,:) = inverseDynamics(robotWithFingers, q(index,:)', dq(index,:)', ddq(index,:)')';
end
workspace = get_param(model, 'ModelWorkspace');
assignin(workspace, 'armTorqueLimits', torqueLimit);
assignin(workspace, 'armDesiredRates', dq);
for index = 1:6
    name = layout.Joints(index).Name;
    joint = [model '/' name];
    dialog = fieldnames(get_param(joint, 'DialogParameters'));
    prefix = erase(dialog{find(endsWith(dialog, 'TorqueActuationMode'), 1)}, 'TorqueActuationMode');
    set_param(joint, [prefix 'PositionTargetSpecify'], 'on', ...
        [prefix 'PositionTargetValue'], num2str(q(1,index), 16), [prefix 'PositionTargetValueUnits'], 'rad');
    torque = enableInput(joint, [prefix 'TorqueActuationMode'], 'InputTorque');
    measuredPosition = enableOutput(joint, [prefix 'SensePosition']);
    measuredVelocity = enableOutput(joint, [prefix 'SenseVelocity']);
    row = 80 + 140*index;
    position = record(model, library, measuredPosition, ['arm_q' num2str(index)], 'rad', [1020 row]);
    velocity = record(model, library, measuredVelocity, ['arm_dq' num2str(index)], 'rad/s', [1020 row+42]);
    p = add_block('simulink/Math Operations/Gain', [model '/' name '_Kp'], ...
        'Gain', num2str(kp(index)), 'Position', [1200 row 1245 row+25]);
    d = add_block('simulink/Math Operations/Gain', [model '/' name '_Kd'], ...
        'Gain', num2str(kd(index)), 'Position', [1200 row+42 1245 row+67]);
    pp = get_param(p, 'PortHandles');
    dp = get_param(d, 'PortHandles');
    connect(model, position, pp.Inport);
    connect(model, velocity, dp.Inport);
    dataName = ['arm_reference_' num2str(index)];
    reference = ff(:,index) + kp(index)*q(:,index) + kd(index)*dq(:,index);
    assignin(workspace, dataName, timeseries(reference, plan.Time));
    command = timeSource(model, [name '_Reference'], dataName, [1200 row-44]);
    sum = add_block('simulink/Math Operations/Sum', [model '/' name '_FeedbackSum'], ...
        'Inputs', '+--', 'IconShape', 'rectangular', 'Position', [1320 row 1350 row+65]);
    sumPorts = get_param(sum, 'PortHandles');
    connect(model, command, sumPorts.Inport(1));
    connect(model, pp.Outport, sumPorts.Inport(2));
    connect(model, dp.Outport, sumPorts.Inport(3));
    saturation = add_block('simulink/Discontinuities/Saturation', [model '/' name '_TorqueLimit'], ...
        'UpperLimit', num2str(torqueLimit(index)), 'LowerLimit', num2str(-torqueLimit(index)), ...
        'Position', [1400 row 1445 row+32]);
    saturationPorts = get_param(saturation, 'PortHandles');
    connect(model, sumPorts.Outport, saturationPorts.Inport);
    output = recordSignal(model, saturationPorts.Outport, ['arm_tau' num2str(index)], [1490 row+40]);
    drive(model, library, output, torque, [name '_TorqueInput'], 'N*m', [1490 row]);
end
end

function addDetailedFinger(model, library, frame, detailFolder, properties, position)
tensor = reshape(properties.InertiaKgM2, 3, 3)';
mesh = fullfile(detailFolder, 'group_mesh', [properties.Name '.stl']);
block = add_block(library.FileSolid, [model '/' properties.Name '_CAD'], ...
    'Position', position, 'ExtGeomFileName', mesh, 'UnitType', 'Custom', 'ExtGeomFileUnits', 'm', ...
    'InertiaType', 'Custom', 'Mass', num2str(properties.MassKg, 16), ...
    'CenterOfMass', mat2str(properties.CenterM(:)', 16), 'MomentsOfInertia', mat2str(diag(tensor)', 16), ...
    'ProductsOfInertia', mat2str([tensor(2,3) tensor(1,3) tensor(1,2)], 16), ...
    'GraphicDiffuseColor', '[0.50 0.56 0.63]');
ports = get_param(block, 'PortHandles');
connect(model, frame, ports.RConn);
end

function addContact(model, library, name, baseGeometry, followerGeometry, friction, signal, location)
block = add_block(library.Contact, [model '/' name], ...
    'Position', [location location+[85 38]], ...
    'NormalStiffness', '2.5e4', 'NormalDamping', '18', ...
    'NormalTransitionRegionWidth', '1e-4', ...
    'FrictionType', 'SmoothStickSlip', ...
    'CoefficientOfStaticFriction', num2str(friction(1)), ...
    'CoefficientOfDynamicFriction', num2str(friction(2)), ...
    'FrictionalCriticalVelocity', '0.002');
ports = get_param(block, 'PortHandles');
connect(model, baseGeometry, ports.LConn);
connect(model, followerGeometry, ports.RConn);
normal = enableOutput(block, 'SenseNormalForceMagnitude');
record(model, library, normal, signal, 'N', location+[145 6]);
end

function measurePadCenter(model, library, name, carrier, pad, position)
sensor = add_block(library.Sensor, [model '/' name 'CenterRelativeToCarrier'], ...
    'MeasurementFrame', 'Base', 'Position', [position position+[65 38]]);
ports = get_param(sensor, 'PortHandles');
connect(model, carrier, ports.LConn);
connect(model, pad, ports.RConn);
center = enableOutput(sensor, 'SenseXYZ');
signal = ['center_' lower(name)];
record(model, library, center, signal, 'm', position+[95 0]);
end

function geometry = pointCloud(model, library, name, points, frame, position)
block = add_block(library.Cloud, [model '/' name], 'Position', position, ...
    'CoordinatesMatrix', mat2str(points, 12), 'GraphicType', 'None');
geometry = attachGeometry(model, block, frame);
end

function geometry = attachGeometry(model, block, frame)
ports = get_param(block, 'PortHandles');
assert(isscalar(ports.LConn) && isscalar(ports.RConn), 'Geometry block has unexpected ports.');
connect(model, frame, ports.LConn);
geometry = ports.RConn;
end

function value = brick(model, library, name, dimensions, mass, color, position)
block = add_block(library.Brick, [model '/' name], 'Position', position, ...
    'BrickDimensions', mat2str(dimensions, 12), 'BasedOnType', 'Mass', ...
    'Mass', num2str(mass, 12), 'GraphicDiffuseColor', color);
before = get_param(block, 'PortHandles');
value.Frame = before.RConn;
set_param(block, 'ExportEntireGeometry', 'on');
after = get_param(block, 'PortHandles');
value.Geometry = setdiff([after.LConn after.RConn], [before.LConn before.RConn]);
assert(isscalar(value.Geometry), 'Geometry port is missing on %s.', name);
end

function ports = rigidTransform(model, library, name, translation, xRotation, position)
block = add_block(library.Transform, [model '/' name], 'Position', position, ...
    'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', mat2str(translation, 12));
if xRotation ~= 0
    set_param(block, 'RotationMethod', 'StandardAxis', ...
        'RotationStandardAxis', '+X', 'RotationAngle', num2str(xRotation));
end
ports = get_param(block, 'PortHandles');
end

function output = enableOutput(block, selector)
before = get_param(block, 'PortHandles');
set_param(block, selector, 'on');
after = get_param(block, 'PortHandles');
output = setdiff([after.LConn after.RConn], [before.LConn before.RConn]);
assert(isscalar(output), 'Could not identify output %s.', selector);
end

function input = enableInput(block, selector, value)
before = get_param(block, 'PortHandles');
set_param(block, selector, value);
after = get_param(block, 'PortHandles');
input = setdiff(after.LConn, before.LConn);
assert(isscalar(input), 'Could not identify input %s.', selector);
end

function output = record(model, library, source, signal, unit, position)
converter = add_block(library.ToSimulink, [model '/Convert_' signal], ...
    'Unit', unit, 'Position', [position position+[65 26]]);
ports = get_param(converter, 'PortHandles');
connect(model, source, ports.LConn);
output = recordSignal(model, ports.Outport, signal, position+[90 0]);
end

function output = recordSignal(model, source, signal, position)
sink = add_block('simulink/Sinks/To Workspace', [model '/Log_' signal], ...
    'VariableName', signal, 'SaveFormat', 'Timeseries', 'Position', [position position+[100 26]]);
ports = get_param(sink, 'PortHandles');
connect(model, source, ports.Inport);
output = source;
end

function output = timeSource(model, name, data, position)
source = add_block('simulink/Sources/From Workspace', [model '/' name], ...
    'VariableName', data, 'OutputAfterFinalValue', 'Holding final value', ...
    'Position', [position position+[92 26]]);
ports = get_param(source, 'PortHandles');
output = ports.Outport;
end

function drive(model, library, source, destination, name, unit, position)
block = add_block(library.ToPhysical, [model '/' name], ...
    'Unit', unit, 'Position', [position position+[67 26]]);
ports = get_param(block, 'PortHandles');
connect(model, source, ports.Inport);
connect(model, ports.RConn, destination);
end

function connect(model, from, to)
add_line(model, from, to, 'autorouting', 'on');
end

function library = libraries()
names = {'World','Transform','Free','Slide','Brick','Contact','Cloud','Grid','Sensor', ...
    'FileSolid','ToSimulink','ToPhysical'};
patterns = {'^World Frame$','^Rigid\s+Transform$','^6-DOF Joint$', ...
    '^Prismatic\s+Joint$','^Brick Solid$','^Spatial\s+Contact Force$', ...
    '^Point\s+Cloud$','^Grid\s+Surface$','^Transform\s+Sensor$','^File\s+Solid$', ...
    '^PS-Simulink\s+Converter$','^Simulink-PS\s+Converter$'};
for index = 1:numel(names)
    root = 'sm_lib';
    if index >= 11
        root = 'nesl_utility';
    end
    sources = find_system(root, 'SearchDepth', 3, 'RegExp', 'on', 'Name', patterns{index});
    assert(isscalar(sources), 'Expected one library block named %s.', names{index});
    library.(names{index}) = sources{1};
end
end
