function modelFile = build_full_drive()
% Extend the validated J2 model with five geared axes and a single gripper drive.
folder = fileparts(mfilename('fullpath'));
project = fileparts(folder);
previous = fullfile(fileparts(project), 'SixAxisArm-J2-DriveSim', 'detail');
params = jsondecode(fileread(fullfile(project, 'drive-parameters.json')));
base = 'SixAxisPickPlace_J2Powered';
model = 'SixAxisPickPlace_FullDrive';
modelFile = fullfile(folder, [model '.slx']);
assert(~bdIsLoaded(base) && ~bdIsLoaded(model), 'Close both pick-and-place models before building.');
load_system(fullfile(previous, 'sim', [base '.slx']));
save_system(base, modelFile);
if bdIsLoaded(base)
    close_system(base, 0);
end
load_system(modelFile);
relinkMeshes(model, fullfile(previous, 'group_mesh'));
load_system('fl_lib');
load_system('nesl_utility');
ws = get_param(model, 'ModelWorkspace');
plan = getVariable(ws, 'pickPlacePlan');
rates = getVariable(ws, 'armDesiredRates');
controller = fileread(fullfile(folder, 'drive_envelope.m'));
assignin(ws, 'fdMotorSpeedsRpm', params.MotorSpeedsRpm(:)');
assignin(ws, 'fdSpeedTorqueFractions', params.SpeedTorqueFractions(:)');
for k = 1:numel(params.Axes)
    axis = params.Axes(k);
    j = axis.JointIndex;
    tag = ['fd_J' num2str(j)];
    point = [3060 120+360*(k-1)];
    inertia = axis.InputInertiaKgM2*axis.Ratio^2;
    spec = [1/axis.Ratio axis.Efficiency axis.PeakMotorTorqueNm params.SampleTimeS ...
        axis.LagS axis.OutputLimitNm axis.BreakawayNm axis.CoulombNm ...
        axis.BreakawaySpeedRadS axis.ViscousNmPerRadS 0];
    old = getVariable(ws, ['arm_reference_' num2str(j)]);
    assignin(ws, ['arm_reference_' num2str(j)], timeseries( ...
        old.Data(:)+inertia*gradient(rates(:,j),plan.Time), plan.Time));
    joint = [model '/' axis.Block];
    jointPorts = ports(joint);
    delete_block([joint '_TorqueInput']);
    [move, fixed, command] = outputNetwork(model, tag, spec, inertia, false, point);
    actual = connectInterface(model, tag, jointPorts.RConn(end), jointPorts.LConn(end), ...
        move, fixed, false, point+[440 0]);
    record(model, actual, [tag '_jointTorque'], point+[760 175]);
    speed = ports([model '/Convert_arm_dq' num2str(j)]);
    request = ports([joint '_TorqueLimit']);
    addController(model, ws, controller, tag, spec, speed.Outport, request.Outport, command, point);
end
addGripper(model, ws, controller, params, [3060 2030]);
save_system(model, modelFile);
close_system(model, 0);
end

function relinkMeshes(model, folder)
blocks = find_system(model, 'LookUnderMasks', 'all', 'FollowLinks', 'off', 'Type', 'Block');
found = 0;
for k = 1:numel(blocks)
    block = blocks{k};
    if ~isfield(get_param(block, 'DialogParameters'), 'ExtGeomFileName')
        continue
    end
    [~, name, ext] = fileparts(get_param(block, 'ExtGeomFileName'));
    mesh = fullfile(folder, [name ext]);
    assert(isfile(mesh), 'Missing mesh %s.', mesh);
    set_param(block, 'ExtGeomFileName', mesh);
    found = found+1;
end
assert(found==9, 'Expected nine rigid-group meshes in the inherited model.');
end

function addGripper(model, ws, controller, params, point)
g = params.Gripper;
advance = g.LeadPerJawMPerTurn/(2*pi);
mass = g.CombinedScrewAndMotorInertiaKgM2/advance^2;
spec = [advance g.Efficiency g.PeakMotorTorqueNm params.SampleTimeS g.LagS ...
    g.TotalForceLimitN g.BreakawayN g.CoulombN g.BreakawaySpeedMS g.ViscousNsPerM ...
    g.ActiveVelocityDampingNsPerM];
tag = 'fd_Grip';
[move, fixed, command] = outputNetwork(model, tag, spec, mass, true, point);
sensor = libraryBlock('fl_lib','Ideal Translational Motion Sensor',model, ...
    [tag '_ScrewSensor'],point+[-505 45]);
set_param(sensor,'reference','foundation.enum.MeasurementReference.absolute','position_port','false');
sensorPorts = ports(sensor);
assert(isscalar(sensorPorts.RConn),'Expected only the velocity output on the screw sensor.');
connect(model, move, sensorPorts.LConn(1));
speed = fromPhysical(model,[tag '_ScrewOutputVelocity'],sensorPorts.RConn(1),'m/s',point+[-340 45]);
for j = 1:2
    jaw = sprintf('Jaw%d', j);
    joint = [model '/' jaw 'Prismatic'];
    p = ports(joint);
    delete_block([model '/' jaw 'Force']);
    set_param(joint, 'SpringStiffness', '0', 'DampingCoefficient', '0', 'SenseVelocity', 'on');
    updated = ports(joint);
    speedPort = setdiff(updated.RConn, p.RConn);
    assert(isscalar(speedPort), 'Cannot identify the speed port for %s.', jaw);
    branch = [tag '_' jaw];
    jawNode = addScrewNut(model,branch,move,g,point+[300 52+180*(j-1)]);
    actual = connectInterface(model, [tag '_' jaw], speedPort, p.LConn(end), ...
        jawNode, fixed, true, point+[565 180*(j-1)]);
    record(model, actual, [tag '_' jaw 'Force'], point+[760 175+180*(j-1)]);
end
plan = getVariable(ws, 'pickPlacePlan');
t = plan.Time;
rel0 = plan.ReleaseWindow(1) + 0.10;
rel1 = plan.ReleaseWindow(2) + 0.35;
rel2 = plan.ReleaseWindow(2) + 0.55;
openUp = min(max((t - rel0) / 0.15, 0), 1);
openDown = min(max((t - rel1) / max(rel2 - rel1, 1e-4), 0), 1);
openPulse = g.ActiveOpenForceEachN * (openUp.^3.*(10-15*openUp+6*openUp.^2) - openDown.^3.*(10-15*openDown+6*openDown.^2));
cmdEach = plan.JawForce(:) - openPulse;
assignin(ws, 'jawCommand', timeseries(cmdEach, t));
ref = ports([model '/Jaw1ForceCommand']);
delete_block([model '/Jaw2ForceCommand']);
request = add_block('simulink/Math Operations/Gain', [model '/' tag '_TotalThrustRequest'], ...
    'Gain', '2', 'Position', [point+[-340 104] point+[-278 131]]);
p = ports(request);
connect(model, ref.Outport, p.Inport);
addController(model, ws, controller, tag, spec, speed, p.Outport, command, point);
end

function jaw = addScrewNut(model,tag,screw,grip,point)
% The two compliant nut branches share the same screw position and force source.
spring = libraryBlock('fl_lib','Translational Spring',model,[tag '_NutStiffness'],point);
damper = libraryBlock('fl_lib','Translational Damper',model,[tag '_NutDamping'],point+[0 41]);
set_param(spring,'spr_rate',num2str(grip.EachScrewNutStiffnessNPerM,16));
set_param(damper,'D',num2str(grip.EachScrewNutDampingNsPerM,16));
s = ports(spring);
d = ports(damper);
connect(model,screw,s.LConn(1));
connect(model,screw,d.LConn(1));
jaw = s.RConn(1);
connect(model,jaw,d.RConn(1));
end

function [move, fixed, signal] = outputNetwork(model, tag, spec, inertia, linear, point)
if linear
    sourceName = 'Ideal Force Source';
    referenceName = 'Mechanical Translational Reference';
    inertiaName = 'Mass';
    frictionName = 'Translational Friction';
    inertiaParam = 'mass';
    breakaway = 'brkwy_frc';
    coulomb = 'Col_frc';
    unit = 'N';
else
    sourceName = 'Ideal Torque Source';
    referenceName = 'Mechanical Rotational Reference';
    inertiaName = 'Inertia';
    frictionName = 'Rotational Friction';
    inertiaParam = 'inertia';
    breakaway = 'brkwy_trq';
    coulomb = 'Col_trq';
    unit = 'N*m';
end
source = libraryBlock('fl_lib', sourceName, model, [tag '_ControlledEffort'], point+[220 123]);
reference = libraryBlock('fl_lib', referenceName, model, [tag '_Housing'], point+[490 196]);
rotor = libraryBlock('fl_lib', inertiaName, model, [tag '_ReflectedInertia'], point+[540 119]);
friction = libraryBlock('fl_lib', frictionName, model, [tag '_Friction'], point+[540 153]);
set_param(rotor, inertiaParam, num2str(inertia,16));
set_param(friction, breakaway, num2str(spec(7),16), coulomb, num2str(spec(8),16), ...
    'brkwy_vel', num2str(spec(9),16), 'visc_coef', num2str(spec(10),16));
s = ports(source);
r = ports(reference);
i = ports(rotor);
f = ports(friction);
move = s.LConn(1);
fixed = s.RConn(2);
connect(model, move, f.LConn(1));
connect(model, move, onlyPhysical(i));
connect(model, fixed, f.RConn(1));
connect(model, fixed, onlyPhysical(r));
converter = libraryBlock('nesl_utility','Simulink-PS Converter',model,[tag '_EffortToPhysical'],point+[220 79]);
set_param(converter,'Unit',unit);
c = ports(converter);
connect(model, c.RConn(1), s.RConn(1));
signal = c.Inport(1);
end

function actual = connectInterface(model,tag,speed,effort,move,fixed,linear,point)
if linear
    name = 'Translational Multibody Interface';
    unit = 'N';
else
    name = 'Rotational Multibody Interface';
    unit = 'N*m';
end
interface = libraryBlock('fl_lib',name,model,[tag '_JointInterface'],point+[0 58]);
p = ports(interface);
connect(model,speed,p.RConn(1));
connect(model,p.LConn(1),effort);
connect(model,move,p.RConn(2));
connect(model,fixed,p.LConn(2));
actual = fromPhysical(model,[tag '_MeasuredEffort'],p.LConn(1),unit,point+[174 172]);
end

function addController(model,ws,controller,tag,spec,speed,request,command,point)
var = [tag '_spec'];
assignin(ws,var,spec);
chartPath = [model '/' tag '_MotorEnvelope'];
add_block('simulink/User-Defined Functions/MATLAB Function',chartPath, ...
    'Position',[point point+[180 185]]);
root = sfroot;
chart = root.find('-isa','Stateflow.EMChart','Path',chartPath);
chart.Script = controller;
p = ports(chartPath);
sampled = [speed request];
samplers = {'simulink/Discrete/Unit Delay','simulink/Discrete/Zero-Order Hold'};
for k = 1:numel(sampled)
    hold = add_block(samplers{k},[model '/' tag '_Sample' num2str(k)], ...
        'SampleTime',num2str(spec(4),16),'Position',[point+[-145 31*k] point+[-76 31*k+25]]);
    h = ports(hold);
    connect(model,sampled(k),h.Inport);
    connect(model,h.Outport,p.Inport(k));
end
vars = {var 'fdMotorSpeedsRpm' 'fdSpeedTorqueFractions'};
for k = 1:numel(vars)
    c = add_block('simulink/Sources/Constant',[model '/' tag '_Config' num2str(k)], ...
        'Value',vars{k},'Position',[point+[-172 73+32*k] point+[-76 95+32*k]]);
    b = ports(c);
    connect(model,b.Outport,p.Inport(k+2));
end
connect(model,p.Outport(1),command);
labels = {'effort','motorTorque','limit','limited','rpm'};
for k = 1:numel(labels)
    record(model,p.Outport(k),[tag '_' labels{k}],point+[760 24*k]);
end
end

function output = fromPhysical(model,tag,source,unit,point)
block = libraryBlock('nesl_utility','PS-Simulink Converter',model,tag,point);
set_param(block,'Unit',unit);
p = ports(block);
connect(model,source,p.LConn(1));
output = p.Outport(1);
end

function path = libraryBlock(lib,title,model,name,point)
pattern = ['^' strrep(title,' ','\s+') '$'];
source = find_system(lib,'SearchDepth',5,'RegExp','on','Name',pattern);
assert(isscalar(source),'Expected one %s in %s, found %d.',title,lib,numel(source));
path = [model '/' name];
add_block(source{1},path,'Position',[point point+[105 38]]);
end

function h = onlyPhysical(p)
h = [p.LConn p.RConn];
assert(isscalar(h),'Expected a single conserving port.');
end

function p = ports(block)
p = get_param(block,'PortHandles');
end

function connect(model, a, b)
add_line(model,a,b,'autorouting','on');
end

function record(model, source, label, point)
sink = add_block('simulink/Sinks/To Workspace',[model '/Log_' label], ...
    'VariableName',label,'SaveFormat','Timeseries','Position',[point point+[154 22]]);
p = ports(sink);
connect(model,source,p.Inport(1));
end
