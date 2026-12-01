function run_c2_multipose_sim()
% Milestone C2 (Phase 2): Full 7-axis ElectricalSim closed-loop validation of 8 Python-planned multi-pose tasks.
% Uses SixAxisPickPlace_Electrical.slx (24V DC bus + 15mF cap + all 7 commercial drive saturation curves + quantized encoders).

simDir = fileparts(mfilename('fullpath'));
stageDir = fileparts(simDir);
stagesDir = fileparts(stageDir);
j2Dir = fullfile(stagesDir, 'SixAxisArm-J2-DriveSim');
fullDir = fullfile(stagesDir, 'SixAxisArm-FullDriveSim');
elDir = fullfile(stagesDir, 'SixAxisArm-ElectricalSim');
outDir = fullfile(stageDir, 'output');
if ~isfolder(outDir), mkdir(outDir); end

origDir = pwd;
cd(simDir);
addpath(fullfile(j2Dir, 'sim'));
addpath(fullfile(elDir, 'sim'));
cleanupPath = onCleanup(@() cleanupAll(origDir, j2Dir, elDir)); %#ok<NASGU>

modelFile = fullfile(elDir, 'sim', 'SixAxisPickPlace_Electrical.slx');
[~, model] = fileparts(modelFile);
if bdIsLoaded(model), close_system(model, 0); end
load_system(modelFile);
cleanupModel = onCleanup(@() safeCloseModel(model)); %#ok<NASGU>
addpath(fullfile(fileparts(stagesDir), 'tools'));
rebind_model_meshes(model, fullfile(j2Dir, 'detail', 'group_mesh'));

ws = get_param(model, 'ModelWorkspace');
basePlan = getVariable(ws, 'pickPlacePlan');
p = jsondecode(fileread(fullfile(j2Dir, 'output', 'drive_parameters.json')));
fd = jsondecode(fileread(fullfile(fullDir, 'drive-parameters.json')));
el = jsondecode(fileread(fullfile(elDir, 'electrical-parameters.json')));
defaultSetup = getVariable(ws, 'j2DriveSetup');
[robot, layout] = create_arm_robot(false, fullfile(j2Dir, 'detail'));
pad = layout.Links(strcmp({layout.Links.Name}, 'Finger'));
toolPoint = mean(layout.Fingers, 1) + pad.Shapes.Center(:)';

jointTargetParam = cell(1, 6);
kp = zeros(1, 6);
kd = zeros(1, 6);
axInertias = zeros(1, 6);
for j = 1:6
    jointPath = [model '/' layout.Joints(j).Name];
    dialog = fieldnames(get_param(jointPath, 'DialogParameters'));
    prefix = erase(dialog{find(endsWith(dialog, 'TorqueActuationMode'), 1)}, 'TorqueActuationMode');
    jointTargetParam{j} = [prefix 'PositionTargetValue'];
    kp(j) = str2double(get_param([jointPath '_Kp'], 'Gain'));
    kd(j) = str2double(get_param([jointPath '_Kd'], 'Gain'));
end
for k = 1:numel(fd.Axes)
    ax = fd.Axes(k);
    axInertias(ax.JointIndex) = ax.InputInertiaKgM2 * ax.Ratio^2;
end
beltOnlyJ = p.PhysicalOutputReflectedInertiaKgM2 - (p.MotorRotorInertiaKgM2 + p.GearInputInertiaAssumedKgM2) * p.Ratio^2;

ktJ2 = el.DriveTorqueConstantNmPerA(2);
rJ2 = el.EquivalentWindingOhm(2);
openForceN = fd.Gripper.ActiveOpenForceEachN;

planned = jsondecode(fileread(fullfile(stageDir, 'output', 'c2_planned_tasks.json')));
tasks = planned.AcceptedTasks;
if isstruct(tasks), tasks = num2cell(tasks); end
nTasks = numel(tasks);
results = cell(nTasks, 1);

fprintf('[C2 ElectricalSim] Running 7-axis closed-loop + 24V bus verification on %d planned tasks...\n', nTasks);

for i = 1:nTasks
    tk = tasks{i};
    t = tk.Time(:);
    q = tk.Angles;
    dq = zeros(size(q));
    ddq = zeros(size(q));
    for j = 1:6
        dq(:, j) = gradient(q(:, j), t);
        ddq(:, j) = gradient(dq(:, j), t);
    end
    ff = tk.FeedforwardTorqueNm;

    planObj = basePlan;
    planObj.Pick = [tk.PickXY(1), tk.PickXY(2), 0.0201];
    planObj.Place = [tk.PlaceXY(1), tk.PlaceXY(2), 0.0200];
    planObj.CubeMass = tk.MassG / 1000.0;
    planObj.CloseWindow = tk.CloseWindow(:)';
    planObj.LiftWindow = tk.LiftWindow(:)';
    planObj.TransferWindow = tk.TransferWindow(:)';
    planObj.ReleaseWindow = tk.ReleaseWindow(:)';
    planObj.StopTime = tk.StopTime;
    planObj.Time = t;
    planObj.Angles = q;
    planObj.PadPosition = tk.PadPosition;
    planObj.JawForce = tk.JawForce(:);

    ratioTotal = tk.RatioJ2;
    eqInertia2 = (p.MotorRotorInertiaKgM2 + p.GearInputInertiaAssumedKgM2) * ratioTotal^2 + beltOnlyJ;
    axInertias(2) = eqInertia2;
    setup = defaultSetup;
    setup(1) = ratioTotal;
    setup(2) = p.GearEfficiency;

    % Build exact FullDrive/Electrical active jaw open pulse matching build_full_drive.m
    rel0 = planObj.ReleaseWindow(1) + 0.10;
    rel1 = planObj.ReleaseWindow(2) + 0.35;
    rel2 = planObj.ReleaseWindow(2) + 0.55;
    openUp = min(max((t - rel0) / 0.15, 0), 1);
    openDown = min(max((t - rel1) / max(rel2 - rel1, 1e-4), 0), 1);
    openPulse = openForceN * (openUp.^3.*(10 - 15*openUp + 6*openUp.^2) - openDown.^3.*(10 - 15*openDown + 6*openDown.^2));
    jawCmd = planObj.JawForce(:) - openPulse;

    simIn = Simulink.SimulationInput(model);
    simIn = setModelParameter(simIn, 'StopTime', num2str(planObj.StopTime, 16));
    simIn = setVariable(simIn, 'j2DriveSetup', setup, 'Workspace', model);
    simIn = setVariable(simIn, 'j2EquivalentInertia', eqInertia2, 'Workspace', model);
    simIn = setVariable(simIn, 'pickPlacePlan', planObj, 'Workspace', model);
    simIn = setVariable(simIn, 'armDesiredRates', dq, 'Workspace', model);
    simIn = setVariable(simIn, 'jawCommand', timeseries(jawCmd, t), 'Workspace', model);
    simIn = setVariable(simIn, 'elSupply', timeseries(el.NominalSupplyV * [1; 1], [0; planObj.StopTime]), 'Workspace', model);
    simIn = setVariable(simIn, 'elEnableRequest', timeseries(ones(2, 7), [0; planObj.StopTime]), 'Workspace', model);
    simIn = setVariable(simIn, 'elEncoderHealthy', timeseries(ones(2, 7), [0; planObj.StopTime]), 'Workspace', model);
    simIn = setBlockParameter(simIn, [model '/InitialCubeCenter'], 'TranslationCartesianOffset', mat2str(planObj.Pick, 12));
    simIn = setBlockParameter(simIn, [model '/Cube40mm120g'], 'Mass', num2str(planObj.CubeMass, 16));

    for j = 1:6
        ref = ff(:, j) + kp(j) * q(:, j) + kd(j) * dq(:, j) + ddq(:, j) * axInertias(j);
        simIn = setVariable(simIn, ['arm_reference_' num2str(j)], timeseries(ref, t), 'Workspace', model);
        simIn = setBlockParameter(simIn, [model '/' layout.Joints(j).Name], jointTargetParam{j}, num2str(q(1, j), 16));
    end

    tStart = tic;
    out = sim(simIn);
    assert(out.tout(end) >= t(end) - 1e-8, 'Task %s ended early.', tk.Name);

    cube = planObj.Pick + [sampleSig(out.cube_dx, t), sampleSig(out.cube_dy, t), sampleSig(out.cube_dz, t)];
    contact = [sum(sampleSig(out.jaw_normal_1, t), 2), sum(sampleSig(out.jaw_normal_2, t), 2), sum(sampleSig(out.table_normal, t), 2)];
    qAct = zeros(numel(t), 6);
    dqAct = qAct;
    for j = 1:6
        qAct(:, j) = sampleSig(out.get(['arm_q' num2str(j)]), t);
        dqAct(:, j) = sampleSig(out.get(['arm_dq' num2str(j)]), t);
    end
    j2Motor = sampleSig(out.j2_motor_torque, t);
    j6Motor = sampleSig(out.fd_J6_motorTorque, t);
    busV = sampleSig(out.el_bus_V, t);
    feederA = sampleSig(out.el_supply_A, t);
    enableMask = sampleDisc(out.el_driver_enable, t);
    encFault = sampleDisc(out.el_encoder_fault, t);

    pos = zeros(numel(t), 3);
    for k = 1:numel(t)
        tf = getTransform(robot, qAct(k, :)', 'ToolCarrier');
        qpt = tf * [toolPoint 1]';
        pos(k, :) = qpt(1:3)';
    end

    relIdx = find(t >= planObj.ReleaseWindow(1), 1);
    tfRel = getTransform(robot, qAct(relIdx, :)', 'ToolCarrier');
    yTool = tfRel(1:2, 2);
    yawActualDeg = rad2deg(atan2(-yTool(1), yTool(2)));
    yawErrDeg = abs(mod(yawActualDeg - tk.YawPlaceDeg + 180.0, 360.0) - 180.0);

    % Measure steady clamping force once Tr8x2 screw completes 14 mm travel closure into carry
    grip = t >= planObj.LiftWindow(1) + 0.35 & t <= planObj.ReleaseWindow(1) - 0.10;
    transfer = t >= planObj.TransferWindow(1) + 0.15 & t <= planObj.TransferWindow(2) - 0.15;
    rest = t >= planObj.ReleaseWindow(2) + 0.25 & t <= min(planObj.StopTime, planObj.ReleaseWindow(2) + 0.70);
    cEnd = median(cube(rest, :), 1);

    liftMm = 1000.0 * (min(cube(transfer, 3)) - planObj.Pick(3));
    transferMm = 1000.0 * norm(cEnd(1:2) - planObj.Pick(1:2));
    finalXYErrMm = 1000.0 * norm(cEnd(1:2) - planObj.Place(1:2));
    finalZErrMm = 1000.0 * abs(cEnd(3) - planObj.Place(3));
    maxTrackErrMm = 1000.0 * max(vecnorm(pos - planObj.PadPosition, 2, 2));
    gripMedN = median(contact(grip, 1:2), 1);
    rmsMotorNm = sqrt(trapz(t, j2Motor.^2) / (t(end) - t(1)));
    copperW = mean((j2Motor / ktJ2).^2) * rJ2;
    finalTableN = median(contact(rest, 3));
    minBusV = min(busV);
    peakFeederA = max(feederA);
    allEnabled = all(enableMask > 0.5, 'all') && ~any(encFault > 0.5, 'all');

    rmsLimit = 0.185;
    if ratioTotal >= 35, rmsLimit = 0.130; end
    passed = (liftMm > 60.0) && (transferMm > 60.0) && (finalXYErrMm < 3.0) && (finalZErrMm < 2.0) ...
        && (yawErrDeg < 1.5) && (maxTrackErrMm < 3.5) && all(gripMedN > 2.0) ...
        && (max(contact(transfer, 3)) < 0.10) && (min(contact(transfer, 1:2), [], 'all') > 2.0) ...
        && (abs(finalTableN - planObj.CubeMass * 9.81) < 0.25) && (max(contact(rest, 1:2), [], 'all') < 0.05) ...
        && (rmsMotorNm <= rmsLimit) && (minBusV > 22.0) && allEnabled;

    res = struct( ...
        'Name', tk.Name, ...
        'SimModel', 'SixAxisPickPlace_Electrical', ...
        'Track', tk.Track, ...
        'RatioJ2', ratioTotal, ...
        'MassG', tk.MassG, ...
        'PickXY', tk.PickXY, ...
        'PlaceXY', tk.PlaceXY, ...
        'YawPlaceDeg', tk.YawPlaceDeg, ...
        'PolarDetourUsed', tk.PolarDetourUsed, ...
        'MinPlannedTcpRadiusMm', tk.MinTcpRadiusMm, ...
        'LiftMm', round(liftMm, 2), ...
        'TransferMm', round(transferMm, 2), ...
        'FinalXYErrorMm', round(finalXYErrMm, 3), ...
        'FinalZErrorMm', round(finalZErrMm, 3), ...
        'ReleaseYawErrorDeg', round(yawErrDeg, 3), ...
        'MaxToolTrackingErrorMm', round(maxTrackErrMm, 3), ...
        'PredictedJ2MotorRmsNm', tk.PredictedJ2MotorRmsNm, ...
        'ActualJ2MotorRmsNm', round(rmsMotorNm, 4), ...
        'MeanCopperLossW', round(copperW, 4), ...
        'PeakMotorRpm', round(max(abs(dqAct(:, 2))) * ratioTotal * 60 / (2 * pi), 1), ...
        'PeakJ6MotorNm', round(max(abs(j6Motor)), 4), ...
        'MinimumBusV', round(minBusV, 3), ...
        'PeakFeederCurrentA', round(peakFeederA, 3), ...
        'AllChannelsEnabled', allEnabled, ...
        'GripForceEachN', round(gripMedN, 2), ...
        'FinalTableForceN', round(finalTableN, 3), ...
        'CompletedPickPlace', passed, ...
        'SolveTimeS', round(toc(tStart), 1));
    results{i} = res;
    fprintf('  [%d/%d] %-30s | XYerr=%.3fmm YawErr=%.2fdeg BusMin=%.2fV J2RMS=%.4fNm | Pass=%d (%.1fs)\n', ...
        i, nTasks, tk.Name, res.FinalXYErrorMm, res.ReleaseYawErrorDeg, res.MinimumBusV, ...
        res.ActualJ2MotorRmsNm, res.CompletedPickPlace, res.SolveTimeS);
end

summary = struct( ...
    'SimscapeStageModel', 'SixAxisPickPlace_Electrical (Full 7-axis drives + 24V DC bus + 14/10-bit encoders)', ...
    'TotalTasks', nTasks, ...
    'PassedTasks', sum(cellfun(@(x) double(x.CompletedPickPlace), results)), ...
    'RejectedGateTests', {planned.RejectedGateTests}, ...
    'Results', {results});

outFile = fullfile(outDir, 'c2_multipose_sim_results.json');
fid = fopen(outFile, 'w', 'n', 'UTF-8');
assert(fid > 0);
fprintf(fid, '%s\n', jsonencode(summary, 'PrettyPrint', true));
fclose(fid);

assert(summary.PassedTasks == nTasks, 'One or more C2 multi-pose ElectricalSim tasks failed!');
fprintf('[C2 ElectricalSim] ALL %d/%d multi-pose tasks PASSED -> %s\n', summary.PassedTasks, nTasks, outFile);
end

function safeCloseModel(model)
if bdIsLoaded(model), close_system(model, 0); end
end

function cleanupAll(origDir, j2Dir, elDir)
cd(origDir);
rmpath(fullfile(j2Dir, 'sim'));
rmpath(fullfile(elDir, 'sim'));
end

function data = sampleSig(sig, time)
[t, idx] = unique(sig.Time(:), 'last');
raw = sig.Data;
if ~sig.IsTimeFirst, raw = permute(raw, [ndims(raw) 1:ndims(raw)-1]); end
raw = reshape(raw, numel(sig.Time), []);
data = interp1(t, raw(idx, :), time, 'linear', 'extrap');
end

function data = sampleDisc(sig, time)
[t, idx] = unique(sig.Time(:), 'last');
raw = sig.Data;
if ~sig.IsTimeFirst, raw = permute(raw, [ndims(raw) 1:ndims(raw)-1]); end
raw = reshape(raw, numel(sig.Time), []);
data = interp1(t, raw(idx, :), min(t(end), max(t(1), time + 1e-9)), 'previous', 'extrap');
end
