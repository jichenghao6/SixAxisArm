function measure_j2_loads()
%MEASURE_J2_LOADS Record six-component loads on each joint's fixed side.
project = fileparts(fileparts(mfilename('fullpath')));
folder = fullfile(project, 'output', 'j2-strength');
if ~isfolder(folder)
    mkdir(folder);
end
original = fullfile(project, 'detail', 'sim', 'SixAxisPickPlace_IntegratedJ2.slx');
copy = fullfile(folder, 'SixAxisPickPlace_J2Loads.slx');
model = 'SixAxisPickPlace_J2Loads';
assert(~bdIsLoaded(model), 'Close %s before rebuilding the load model.', model);
copyfile(original, copy, 'f');
load_system(copy);
cleanup = onCleanup(@() close_system(model, 0)); %#ok<NASGU>

layout = jsondecode(fileread(fullfile(project, 'arm-layout.json')));
install = jsondecode(fileread(fullfile(project, 'source', 'integration-layout.json')));
load_system('sm_lib');
load_system('nesl_utility');
converter = find_system('nesl_utility', 'SearchDepth', 3, 'RegExp', 'on', ...
    'Name', '^PS-Simulink\s+Converter$');
sensorSource = find_system('sm_lib', 'SearchDepth', 3, 'RegExp', 'on', 'Name', '^Transform\s+Sensor$');
assert(isscalar(converter) && isscalar(sensorSource), 'Sensor library blocks are unavailable.');
world = get_param([model '/WorkcellWorld'], 'PortHandles');
for i = 1:2
    joint = [model '/' layout.Joints(i).Name];
    ports = get_param(joint, 'PortHandles');
    base = ports.LConn(1);
    set_param(joint, 'CompositeWrenchDir', 'FollowerOnBase', 'CompositeWrenchFrame', 'BaseFrame');
    label = sprintf('j%d', i);
    row = 1000 + 170*i;
    record(model, converter{1}, enable(joint, 'SenseTotalForce'), [label '_force'], 'N', row);
    record(model, converter{1}, enable(joint, 'SenseTotalTorque'), [label '_moment'], 'N*m', row+33);
    sensor = add_block(sensorSource{1}, ...
        [model '/' label '_BaseFrameSensor'], 'Position', [1745 row 1820 row+110]);
    frame = get_param(sensor, 'PortHandles');
    add_line(model, world.RConn, frame.LConn(1), 'autorouting', 'on');
    add_line(model, base, frame.RConn(1), 'autorouting', 'on');
    record(model, converter{1}, enable(sensor, 'SenseR'), [label '_rotation'], '1', row+66);
    record(model, converter{1}, enable(sensor, 'SenseXYZ'), [label '_position'], 'm', row+99);
end
save_system(model);
out = sim(model, 'ReturnWorkspaceOutputs', 'on');
baseline = readtable(fullfile(project, 'detail', 'sim', 'pick_place_trace.csv'));
time = baseline.Time_s;
assert(out.tout(end) >= time(end)-1e-8, 'The instrumented simulation ended early.');
angles = [sample(out.arm_q1, time) sample(out.arm_q2, time)];
speed = sample(out.arm_dq2, time);
command = [sample(out.arm_tau1, time) sample(out.arm_tau2, time)];
cubeOrigin = [baseline.CubeX_m(1) baseline.CubeY_m(1) baseline.CubeZ_m(1)];
cube = cubeOrigin + [sample(out.cube_dx, time) sample(out.cube_dy, time) sample(out.cube_dz, time)];
assert(max(abs(cube - [baseline.CubeX_m baseline.CubeY_m baseline.CubeZ_m]), [], 'all') < .001, ...
    'Instrumenting the model changed the cube motion.');
assert(max(abs(command(:,2)-baseline.J2_Nm)) < .03, ...
    'Instrumenting the model changed the J2 torque.');

wrench = zeros(numel(time), 12);
for i = 1:2
    label = sprintf('j%d', i);
    force = sample(out.get([label '_force']), time);
    moment = sample(out.get([label '_moment']), time);
    matrices = sample(out.get([label '_rotation']), time);
    position = sample(out.get([label '_position']), time);
    assert(max(abs(moment(:,3)+command(:,i))) < 1e-4, ...
        'Sensor torque sign or drive axis differs from the commanded torque.');
    for k = 1:numel(time)
        rotation = reshape(matrices(k,:), 3, 3);
        yaw = angles(k,1);
        yawRotation = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
        if i == 1
            expected = install.YawOrigin(:);
            basis = yawRotation;
        else
            expected = yawRotation*install.ShoulderOrigin(:);
            basis = yawRotation*install.ModuleToArmRotation;
        end
        assert(norm(rotation(:,3)-basis(:,3)) < 1e-6 && norm(position(k,:)'-expected) < 1e-6, ...
            'The measured base frame does not match the CAD joint axis and origin.');
        worldForce = rotation*force(k,:)';
        worldMoment = rotation*moment(k,:)';
        wrench(k,6*i-5:6*i) = [basis'*worldForce; basis'*worldMoment]';
    end
end
assert(wrench(1,3) < 0 && wrench(1,8) > 0, 'Initial forces are inconsistent with gravity.');
names = {'Time_s','J1_angle_rad','J2_angle_rad','J2_speed_rad_s','J2_command_Nm', ...
    'J1_Fx_N','J1_Fy_N','J1_Fz_N','J1_Mx_Nm','J1_My_Nm','J1_Mz_Nm', ...
    'J2_Fx_N','J2_Fy_N','J2_Fz_N','J2_Mx_Nm','J2_My_Nm','J2_Mz_Nm'};
writetable(array2table([time angles speed command(:,2) wrench], 'VariableNames', names), ...
    fullfile(folder, 'j2_joint_wrenches.csv'));
fprintf('Wrote %d load samples in the J1 rotating frame and the fixed J2 module frame.\n', length(time));
end

function port = enable(block, parameter)
before = get_param(block, 'PortHandles');
set_param(block, parameter, 'on');
after = get_param(block, 'PortHandles');
port = setdiff([after.LConn after.RConn], [before.LConn before.RConn]);
assert(isscalar(port), 'Could not identify sensing port %s.', parameter);
end

function record(model, converter, port, signal, unit, row)
block = add_block(converter, [model '/Convert_' signal], 'Unit', unit, ...
    'Position', [1870 row 1935 row+26]);
sink = add_block('simulink/Sinks/To Workspace', [model '/Log_' signal], ...
    'VariableName', signal, 'SaveFormat', 'Timeseries', 'Position', [1965 row 2070 row+26]);
a = get_param(block, 'PortHandles');
b = get_param(sink, 'PortHandles');
add_line(model, port, a.LConn, 'autorouting', 'on');
add_line(model, a.Outport, b.Inport, 'autorouting', 'on');
end

function value = sample(signal, time)
[sourceTime, uniqueRows] = unique(signal.Time(:), 'last');
raw = signal.Data;
if ~signal.IsTimeFirst
    raw = permute(raw, [ndims(raw) 1:ndims(raw)-1]);
end
raw = reshape(raw, numel(signal.Time), []);
value = interp1(sourceTime, raw(uniqueRows,:), time, 'linear');
assert(all(isfinite(value), 'all'), 'Incomplete or invalid sensor samples.');
end
