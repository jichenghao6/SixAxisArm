function report = run_pick_place_check(modelFile)
%RUN_PICK_PLACE_CHECK Run the frictional pick-and-place and a frictionless control.
sourceFolder = fileparts(mfilename('fullpath'));
if nargin < 1
    modelFile = fullfile(sourceFolder, 'SixAxisPickPlace.slx');
end
[folder, model] = fileparts(modelFile);
load_system(modelFile);
if strcmp(model, 'SixAxisPickPlace_IntegratedJ2')
    repoRoot = fileparts(fileparts(fileparts(fileparts(folder))));
    addpath(fullfile(repoRoot, 'tools'));
    rebind_model_meshes(model, fullfile(fileparts(folder), 'group_mesh'));
end
workspace = get_param(model, 'ModelWorkspace');
plan = getVariable(workspace, 'pickPlacePlan');
limits = getVariable(workspace, 'armTorqueLimits');

input = Simulink.SimulationInput(model);
output = sim(input);
trace = readTrace(output, plan);
detailFolder = '';
if strcmp(model, 'SixAxisPickPlace_IntegratedJ2')
    detailFolder = fileparts(folder);
end
[robot, layout] = create_arm_robot(false, detailFolder);
finger = layout.Links(strcmp({layout.Links.Name}, 'Finger'));
padCenter = mean(layout.Fingers, 1) + finger.Shapes.Center(:)';
padPositions = zeros(height(trace.Cube), 3);
for index = 1:height(trace.Cube)
    tool = getTransform(robot, trace.Angles(index,:)', 'ToolCarrier');
    point = tool*[padCenter 1]';
    padPositions(index,:) = point(1:3)';
end
trackingError = vecnorm(padPositions-plan.PadPosition, 2, 2);
mountError = zeros(height(trace.Cube), 2);
for index = 1:2
    closedAxis = sign(layout.Fingers(index,2));
    center = layout.Fingers(index,:) + finger.Shapes.Center(:)';
    expected = center + [zeros(height(trace.Cube),1), ...
        -closedAxis*trace.JawTravel(:,index), zeros(height(trace.Cube),1)];
    measured = sampleVector(output.get(['center_jaw' num2str(index)]), plan.Time);
    assert(size(measured,2) == 3, 'Missing pad center coordinates.');
    mountError(:,index) = vecnorm(measured-expected, 2, 2);
end
lowerLimit = deg2rad(reshape(arrayfun(@(joint) joint.LimitsDeg(1), layout.Joints), 1, []));
upperLimit = deg2rad(reshape(arrayfun(@(joint) joint.LimitsDeg(2), layout.Joints), 1, []));

% Remove only pad friction, leaving identical geometry, force and trajectories.
frictionless = setBlockParameter(input, [model '/Jaw1CubeContact'], 'FrictionType', 'None');
frictionless = setBlockParameter(frictionless, [model '/Jaw2CubeContact'], 'FrictionType', 'None');
control = readTrace(sim(frictionless), plan);

steadyGrip = plan.Time >= 2.35 & plan.Time <= 2.60;
transfer = plan.Time >= plan.TransferWindow(1)+0.15 & plan.Time <= plan.TransferWindow(2)-0.15;
afterRelease = plan.Time >= plan.StopTime-0.25;
rest = median(trace.Cube(afterRelease,:), 1);
report.LiftMillimeters = 1000*(min(trace.Cube(transfer,3)) - plan.Pick(3));
report.HorizontalTransferMillimeters = 1000*norm(rest(1:2)-plan.Pick(1:2));
report.FinalErrorMillimeters = 1000*norm(rest(1:2)-plan.Place(1:2));
report.NormalGripNewtons = median(trace.Contact(steadyGrip,1:2), 1);
report.MaxPadErrorMillimeters = 1000*max(trackingError);
report.MaxMountErrorMillimeters = 1000*max(mountError, [], 'all');
report.MaxTorqueNm = max(abs(trace.Torque), [], 1);
report.FrictionlessLiftMillimeters = 1000*max(control.Cube(:,3)-plan.Pick(3));
disp(report);

assert(all(isfinite([trace.Cube trace.Contact trace.Angles trace.Rates trace.Torque]), 'all'), ...
    'Simulation returned nonfinite values.');
assert(all(report.NormalGripNewtons > 2), 'Both fingers must exert a real pinch force.');
assert(report.MaxMountErrorMillimeters < 0.1, 'A finger is offset from its carrier mount.');
assert(report.LiftMillimeters > 75 && max(trace.Contact(transfer,3)) < 0.10, ...
    'The cube was not carried clear of the table.');
assert(min(trace.Contact(transfer,1:2), [], 'all') > 2, ...
    'A finger lost the cube during transfer.');
assert(report.HorizontalTransferMillimeters > 75 && report.FinalErrorMillimeters < 12, ...
    'The cube did not reach the placement area.');
assert(abs(rest(3)-plan.Place(3)) < 0.002 && ...
    abs(median(trace.Contact(afterRelease,3))-plan.CubeMass*9.81) < 0.25 && ...
    max(trace.Contact(afterRelease,1:2), [], 'all') < 0.05, ...
    'After release, the cube must rest on the table without finger support.');
assert(report.MaxPadErrorMillimeters < 4 && all(report.MaxTorqueNm <= limits+1e-8), ...
    'Trajectory tracking or drive limits failed.');
assert(all(trace.Angles >= lowerLimit-0.002 & trace.Angles <= upperLimit+0.002, 'all'), ...
    'A joint exceeded the configured angular limits.');
assert(report.FrictionlessLiftMillimeters < 10, ...
    'The cube lifted even with pad friction disabled.');

data = array2table([plan.Time trace.Cube trace.Contact trace.JawTravel ...
    control.Cube(:,3) plan.PadPosition padPositions 1000*trackingError 1000*mountError ...
    rad2deg(trace.Angles) rad2deg(trace.Rates) trace.Torque], ...
    'VariableNames', [{'Time_s','CubeX_m','CubeY_m','CubeZ_m','Jaw1Normal_N', ...
    'Jaw2Normal_N','TableNormal_N','Jaw1Travel_m','Jaw2Travel_m','FrictionlessCubeZ_m', ...
    'ReferencePadX_m','ReferencePadY_m','ReferencePadZ_m','ActualPadX_m','ActualPadY_m', ...
    'ActualPadZ_m','PadError_mm','Jaw1MountError_mm','Jaw2MountError_mm'}, cellstr(compose('J%d_deg', 1:6)), ...
    cellstr(compose('J%d_deg_per_s', 1:6)), cellstr(compose('J%d_Nm', 1:6))]);
writetable(data, fullfile(folder, 'pick_place_trace.csv'));
plotResults(folder, plan, trace, control);
fprintf('Physical pick-and-place and frictionless validation passed through %.2f s.\n', plan.StopTime);
end

function trace = readTrace(output, plan)
assert(output.tout(end) >= plan.StopTime-1e-8, 'Simulation ended early.');
trace.Cube = plan.Pick + [sample(output.cube_dx, plan.Time), ...
    sample(output.cube_dy, plan.Time), sample(output.cube_dz, plan.Time)];
trace.Contact = [sample(output.jaw_normal_1, plan.Time), ...
    sample(output.jaw_normal_2, plan.Time), sample(output.table_normal, plan.Time)];
trace.JawTravel = [sample(output.jaw_1, plan.Time), sample(output.jaw_2, plan.Time)];
trace.Angles = zeros(numel(plan.Time), 6);
trace.Rates = trace.Angles;
trace.Torque = trace.Angles;
for index = 1:6
    trace.Angles(:,index) = sample(output.get(['arm_q' num2str(index)]), plan.Time);
    trace.Rates(:,index) = sample(output.get(['arm_dq' num2str(index)]), plan.Time);
    trace.Torque(:,index) = sample(output.get(['arm_tau' num2str(index)]), plan.Time);
end
end

function values = sample(signal, time)
values = sum(sampleVector(signal, time), 2);
end

function values = sampleVector(signal, time)
[sourceTime, indices] = unique(signal.Time(:), 'last');
raw = signal.Data;
if ~signal.IsTimeFirst
    raw = permute(raw, [ndims(raw) 1:ndims(raw)-1]);
end
raw = reshape(raw, numel(signal.Time), []);
values = interp1(sourceTime, raw(indices,:), time, 'linear', 'extrap');
end

function plotResults(folder, plan, trace, control)
figureHandle = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 980 740]);
cleanup = onCleanup(@() close(figureHandle)); %#ok<NASGU>
tiles = tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tiles, 'Six-axis robot: physical pick and place', 'FontWeight', 'bold');

nexttile;
plot(plan.Time, 1000*trace.Cube(:,3), 'LineWidth', 2, 'Color', [0.05 0.43 0.71]);
hold on;
plot(plan.Time, 1000*control.Cube(:,3), '--', 'LineWidth', 1.5, 'Color', [0.65 0.22 0.11]);
ylabel('Cube center Z (mm)');
legend('Pad friction enabled', 'Pad friction disabled', 'Location', 'northwest');
grid on;

nexttile;
plot(plan.Time, 1000*trace.Cube(:,2), 'LineWidth', 2, 'Color', [0.05 0.43 0.71]);
hold on;
yline(1000*plan.Place(2), '--', 'Target', 'LineWidth', 1.2);
ylabel('Cube center Y (mm)');
grid on;

nexttile;
plot(plan.Time, trace.Contact, 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Normal force (N)');
legend('Finger 1', 'Finger 2', 'Table', 'Location', 'northwest');
grid on;
exportgraphics(figureHandle, fullfile(folder, 'pick_place_validation.png'), 'Resolution', 140);
end
