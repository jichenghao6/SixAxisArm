function run_b3_system_sweep()
% Milestone B3: Closed-loop Simscape SystemSim worst-case parameter sweep
% Reads SixAxisPickPlace_System.slx read-only; writes all outputs to SixAxisArm-Robustness/output.

robSimDir = fileparts(mfilename('fullpath'));
robDir = fileparts(robSimDir);
stagesDir = fileparts(robDir);
sysDir = fullfile(stagesDir, 'SixAxisArm-SystemSim');
outDir = fullfile(robDir, 'output');
if ~isfolder(outDir), mkdir(outDir); end

origDir = pwd;
cd(robSimDir);
addpath(fullfile(sysDir, 'sim'));
addpath(fullfile(stagesDir, 'SixAxisArm-ElectricalSim', 'sim'));
addpath(fullfile(stagesDir, 'SixAxisArm-J2-DriveSim', 'sim'));
cleanupState = onCleanup(@() restoreEnv(origDir, sysDir, stagesDir)); %#ok<NASGU>

modelFile = fullfile(sysDir, 'sim', 'SixAxisPickPlace_System.slx');
model = 'SixAxisPickPlace_System';
if bdIsLoaded(model)
    close_system(model, 0);
end
load_system(modelFile);
cleanupObj = onCleanup(@() safeClose(model)); %#ok<NASGU>
addpath(fullfile(fileparts(stagesDir), 'tools'));
rebind_model_meshes(model, fullfile(stagesDir, 'SixAxisArm-J2-DriveSim', 'detail', 'group_mesh'));

ws = get_param(model, 'ModelWorkspace');
plan = getVariable(ws, 'pickPlacePlan');
p = jsondecode(fileread(fullfile(sysDir, 'system-parameters.json')));
baseCmd = getVariable(ws, 'systemCommands');
dt = p.SampleTimeS;

cases = buildCaseList();
nCases = numel(cases);
results = cell(nCases, 1);
rows = struct([]);

tStartAll = tic;
fprintf('[B3] Starting SystemSim sweep (%d scenarios)...\n', nCases);

for k = 1:nCases
    c = cases{k};
    fprintf('  [%02d/%02d] %-32s (mode=%-9s mass=%3dg mu=%.2f Vbus=%.1f lock=%d)... ', ...
        k, nCases, c.Name, c.Mode, c.MassG, c.MuStatic, c.BusV, c.GripLockActive);
    tCase = tic;

    simIn = Simulink.SimulationInput(model);
    if strcmp(c.Mode, 'PowerLoss')
        stopT = p.PowerLossStopTimeS;
        cmdData = baseCmd.Data;
        cmdData(:, 5) = 1;
        simIn = setVariable(simIn, 'systemCommands', timeseries(cmdData, baseCmd.Time), 'Workspace', model);
    else
        stopT = p.NormalStopTimeS;
        simIn = setVariable(simIn, 'systemCommands', baseCmd, 'Workspace', model);
    end
    simIn = setModelParameter(simIn, 'StopTime', num2str(stopT, 16));
    simIn = setBlockParameter(simIn, [model '/Cube40mm120g'], 'Mass', num2str(c.MassG / 1000.0, 16));

    muDyn = round(0.80 * c.MuStatic, 4);
    for jw = 1:2
        blk = sprintf('%s/Jaw%dCubeContact', model, jw);
        simIn = setBlockParameter(simIn, blk, 'CoefficientOfStaticFriction', num2str(c.MuStatic, 12));
        simIn = setBlockParameter(simIn, blk, 'CoefficientOfDynamicFriction', num2str(muDyn, 12));
    end

    simIn = setVariable(simIn, 'elSupply', timeseries(c.BusV * [1; 1], [0; stopT]), 'Workspace', model);
    simIn = setBlockParameter(simIn, [model '/EL_DcLinkCapacitor'], 'vc', num2str(c.BusV, 16));
    simIn = setVariable(simIn, 'sysGripLockCfg', [p.GripperSelfLock.HoldForceN ...
        p.GripperSelfLock.StiffnessNPerM p.GripperSelfLock.DampingNsPerM ...
        p.GripperSelfLock.OpenStopPosM c.GripLockActive], 'Workspace', model);

    out = sim(simIn);
    tr = extractTrace(out, (0:dt:stopT)', plan.Pick);

    if strcmp(c.Mode, 'PowerLoss')
        m = evalPowerLoss(tr, plan, c);
    else
        m = evalNominal(tr, plan, c);
    end
    m.SolveTimeS = round(toc(tCase), 2);
    results{k} = m;
    rows = appendSummaryRow(rows, m);
    fprintf('done (%.1fs) | Pass=%d (%s)\n', m.SolveTimeS, m.Passed, m.StatusNote);
end

payload = struct( ...
    'Timestamp', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')), ...
    'TotalCases', nCases, ...
    'TotalElapsedS', round(toc(tStartAll), 2), ...
    'NominalGravityFfCubeMassG', 120, ...
    'BrownoutBrakeThresholdV', p.BrownoutBrakeV, ...
    'HealthyBusThresholdV', p.HealthyBusV, ...
    'SupportedTableThresholdN', p.SupportedTableNormalN, ...
    'Cases', {results});

jsonFile = fullfile(outDir, 'b3_system_sweep.json');
fid = fopen(jsonFile, 'w', 'n', 'UTF-8');
assert(fid > 0, 'Cannot write b3_system_sweep.json');
fprintf(fid, '%s\n', jsonencode(payload, 'PrettyPrint', true));
fclose(fid);

csvFile = fullfile(outDir, 'b3_system_sweep_summary.csv');
writetable(struct2table(rows), csvFile);
fprintf('[B3] Completed all %d scenarios in %.1f s -> %s\n', nCases, payload.TotalElapsedS, jsonFile);
end

function safeClose(model)
if bdIsLoaded(model)
    close_system(model, 0);
end
end

function restoreEnv(origDir, sysDir, stagesDir)
cd(origDir);
rmpath(fullfile(sysDir, 'sim'));
rmpath(fullfile(stagesDir, 'SixAxisArm-ElectricalSim', 'sim'));
rmpath(fullfile(stagesDir, 'SixAxisArm-J2-DriveSim', 'sim'));
end

function cases = buildCaseList()
% Structured scenario sweep (~20 targeted closed-loop Simscape runs)
spec = {
    % Group, Name, Mode, MassG, MuStatic, BusV, GripLockActive
    'PayloadNominal',   'Nom_50g',           'Nominal',   50,  0.65, 24.0, 1;
    'PayloadNominal',   'Nom_80g',           'Nominal',   80,  0.65, 24.0, 1;
    'PayloadNominal',   'Nom_120g_Anchor',   'Nominal',   120, 0.65, 24.0, 1;
    'PayloadNominal',   'Nom_160g',          'Nominal',   160, 0.65, 24.0, 1;
    'PayloadNominal',   'Nom_200g',          'Nominal',   200, 0.65, 24.0, 1;
    'PayloadNominal',   'Nom_220g',          'Nominal',   220, 0.65, 24.0, 1;

    'PayloadPowerLoss', 'PL_120g_Anchor',    'PowerLoss', 120, 0.65, 24.0, 1;
    'PayloadPowerLoss', 'PL_200g',           'PowerLoss', 200, 0.65, 24.0, 1;
    'PayloadPowerLoss', 'PL_220g',           'PowerLoss', 220, 0.65, 24.0, 1;

    'FrictionNom120g',  'Nom_120g_Mu0p20',   'Nominal',   120, 0.20, 24.0, 1;
    'FrictionNom120g',  'Nom_120g_Mu0p25',   'Nominal',   120, 0.25, 24.0, 1;
    'FrictionNom120g',  'Nom_120g_Mu0p30',   'Nominal',   120, 0.30, 24.0, 1;
    'FrictionNom120g',  'Nom_120g_Mu0p40',   'Nominal',   120, 0.40, 24.0, 1;
    'FrictionNom120g',  'Nom_120g_Mu0p55',   'Nominal',   120, 0.55, 24.0, 1;

    'FrictionNom200g',  'Nom_200g_Mu0p25',   'Nominal',   200, 0.25, 24.0, 1;
    'FrictionNom200g',  'Nom_200g_Mu0p35',   'Nominal',   200, 0.35, 24.0, 1;
    'FrictionNom200g',  'Nom_200g_Mu0p55',   'Nominal',   200, 0.55, 24.0, 1;

    'FrictionPL120g',   'PL_120g_Mu0p25',    'PowerLoss', 120, 0.25, 24.0, 1;
    'FrictionPL120g',   'PL_120g_Mu0p35',    'PowerLoss', 120, 0.35, 24.0, 1;

    'VoltageNominal',   'Nom_22p2V',         'Nominal',   120, 0.65, 22.2, 1;
    'VoltageNominal',   'Nom_22p8V',         'Nominal',   120, 0.65, 22.8, 1;
    'VoltageNominal',   'Nom_25p2V',         'Nominal',   120, 0.65, 25.2, 1;

    'VoltagePowerLoss', 'PL_22p8V',          'PowerLoss', 120, 0.65, 22.8, 1;
    'VoltagePowerLoss', 'PL_25p2V',          'PowerLoss', 120, 0.65, 25.2, 1;

    'ScrewSelfLock',    'PL_GreasedScrew',   'PowerLoss', 120, 0.65, 24.0, 0;
    'CombinedWorst',    'WC_Nom_200g_030_228', 'Nominal',   200, 0.30, 22.8, 1;
    'CombinedWorst',    'WC_PL_200g_030_228',  'PowerLoss', 200, 0.30, 22.8, 1;
};
cases = cell(size(spec, 1), 1);
for i = 1:size(spec, 1)
    cases{i} = struct( ...
        'Group', spec{i, 1}, ...
        'Name', spec{i, 2}, ...
        'Mode', spec{i, 3}, ...
        'MassG', spec{i, 4}, ...
        'MuStatic', spec{i, 5}, ...
        'BusV', spec{i, 6}, ...
        'GripLockActive', spec{i, 7});
end
end

function m = evalNominal(a, p, c)
task = a.UsingTask > 0.5;
carry = a.State == 60 & a.Clock >= p.TransferWindow(1) + 0.12 & a.Clock <= p.TransferWindow(2) - 0.12;
rest = a.Time >= a.Time(end) - 0.25;
endPos = median(a.Cube(rest, :), 1);

cubePeakLiftMm = 1000.0 * max(a.Cube(:, 3) - p.Pick(3));
if any(carry)
    minCarryLiftMm = 1000.0 * (min(a.Cube(carry, 3)) - p.Pick(3));
    minCarryGripN = min(min(a.Contact(carry, 1:2)));
else
    minCarryLiftMm = NaN;
    minCarryGripN = NaN;
end
transferMm = norm(endPos(1:2) - p.Pick(1:2)) * 1000.0;
finalXYErrMm = norm(endPos(1:2) - p.Place(1:2)) * 1000.0;
finalZErrMm = abs(endPos(3) - p.Place(3)) * 1000.0;
finalTableN = median(a.Contact(rest, 3));
expectedWeightN = (c.MassG / 1000.0) * 9.81;

doneIdx = find(a.State == 100, 1);
if isempty(doneIdx), doneT = NaN; else, doneT = a.Time(doneIdx); end

if any(task)
    j2Task = a.Torque(task, 2);
    j2Rms = sqrt(mean(j2Task.^2));
    j2Peak = max(abs(j2Task));
    ref = interp1(p.Time, p.Angles, a.Clock(task), 'linear');
    maxAngErr = max(abs(rad2deg(a.Angle(task, :) - ref)), [], 'all');
else
    j2Rms = sqrt(mean(a.Torque(:, 2).^2));
    j2Peak = max(abs(a.Torque(:, 2)));
    maxAngErr = NaN;
end
minBusV = min(a.Bus);
maxJ2RmsAll = sqrt(mean(a.Torque(:, 2).^2));

passed = (a.State(end) == 100) && isfinite(minCarryLiftMm) && (minCarryLiftMm > 75.0) ...
    && (transferMm > 75.0) && (finalXYErrMm < 12.0) && (finalZErrMm < 2.0) ...
    && isfinite(minCarryGripN) && (minCarryGripN > 2.0) ...
    && (abs(finalTableN - expectedWeightN) < 0.25) ...
    && (max(a.Contact(rest, 1:2), [], 'all') < 0.05) ...
    && all(a.Enabled > 0.5, 'all');

if passed
    note = 'PASS';
elseif a.Fault(end) == 2
    note = 'FAIL_MissedGrip_TableOrContactGate';
elseif a.Fault(end) == 4
    note = 'FAIL_BrownoutOrEncoderTrip';
elseif a.Fault(end) == 5
    note = 'FAIL_ReleaseTableConfirm';
elseif isfinite(minCarryLiftMm) && minCarryLiftMm <= 75.0
    note = 'FAIL_WorkpieceSlipDuringCarry';
else
    note = sprintf('FAIL_State%d_Fault%d', round(a.State(end)), round(a.Fault(end)));
end

m = struct( ...
    'Group', c.Group, 'Name', c.Name, 'Mode', c.Mode, ...
    'MassG', c.MassG, 'MuStatic', c.MuStatic, 'BusV', c.BusV, 'GripLockActive', c.GripLockActive, ...
    'Passed', passed, 'StatusNote', note, ...
    'EndState', round(a.State(end)), 'FaultCode', round(a.Fault(end)), ...
    'CycleDoneTimeS', round(doneT, 3), ...
    'CubePeakLiftMm', round(cubePeakLiftMm, 2), ...
    'MinCarryLiftMm', round(minCarryLiftMm, 2), ...
    'TransferMm', round(transferMm, 2), ...
    'FinalXYErrorMm', round(finalXYErrMm, 3), ...
    'FinalTableForceN', round(finalTableN, 3), ...
    'MinCarryGripN', round(minCarryGripN, 2), ...
    'J2MotorTaskRmsNm', round(j2Rms, 4), ...
    'J2WithinThermalScreen', (j2Rms <= 0.200), ...
    'J2MotorCycleRmsNm', round(maxJ2RmsAll, 4), ...
    'J2MotorPeakNm', round(j2Peak, 4), ...
    'MinBusV', round(minBusV, 3), ...
    'MaxTaskAngleErrDeg', round(maxAngErr, 3), ...
    'CubeDropAfterOpenMm', NaN, 'MaxArmJointDropDeg', NaN, ...
    'MinGripAfterTripN', NaN, 'PeakSelfLockForceN', NaN, ...
    'HoldUpMs', NaN, 'BrakeLeadBeforeDisableMs', NaN, 'AllFourBrakesEngaged', false);
end

function m = evalPowerLoss(a, p, c)
cut = find(a.Cut > 0.5, 1);
trip = find(a.UV > 0.5, 1);
brake2 = find(a.Brake > 0.5, 1);
if isempty(cut), cut = 1; end
if isempty(trip), trip = numel(a.Time); end
if isempty(brake2)
    brakeLeadMs = NaN;
else
    brakeLeadMs = 1000.0 * (a.Time(trip) - a.Time(brake2));
end
holdUpMs = 1000.0 * (a.Time(trip) - a.Time(cut));
allFourBrakes = all([any(a.Brake > 0.5), any(a.Brake3 > 0.5), any(a.Brake4 > 0.5), any(a.Brake5 > 0.5)]);
wasTransporting = (a.State(cut) == 60);
dropMm = 1000.0 * (a.Cube(cut, 3) - min(a.Cube(cut:end, 3)));
minGripAfter = min(min(a.Contact(trip:end, 1:2)));
endGripMin = min(a.Contact(end, 1:2));
payloadHeld = (endGripMin >= 2.0) && (a.Cube(end, 3) > p.Pick(3) + 0.02);
maxArmDropDeg = max(abs(rad2deg(a.Angle(cut:end, :) - a.Angle(cut, :))), [], 'all');
peakSelfLock = max(abs(a.SelfLock(cut:end)));
minBusAfter = min(a.Bus(cut:end));

passed = wasTransporting && allFourBrakes && isfinite(brakeLeadMs) && (brakeLeadMs > 0) ...
    && payloadHeld && (dropMm < 5.0) && (minGripAfter >= 2.0) && (maxArmDropDeg < 2.0);

if passed
    note = 'PASS';
elseif ~payloadHeld || dropMm >= 5.0
    note = sprintf('FAIL_Drop_%.1fmm', dropMm);
else
    note = 'FAIL_InterlockOrDrop';
end

m = struct( ...
    'Group', c.Group, 'Name', c.Name, 'Mode', c.Mode, ...
    'MassG', c.MassG, 'MuStatic', c.MuStatic, 'BusV', c.BusV, 'GripLockActive', c.GripLockActive, ...
    'Passed', passed, 'StatusNote', note, ...
    'EndState', round(a.State(end)), 'FaultCode', round(a.Fault(end)), ...
    'CycleDoneTimeS', NaN, ...
    'CubePeakLiftMm', round(1000.0 * max(a.Cube(:, 3) - p.Pick(3)), 2), ...
    'MinCarryLiftMm', NaN, 'TransferMm', NaN, 'FinalXYErrorMm', NaN, ...
    'FinalTableForceN', round(a.Contact(end, 3), 3), ...
    'MinCarryGripN', NaN, ...
    'J2MotorTaskRmsNm', NaN, ...
    'J2MotorCycleRmsNm', round(sqrt(mean(a.Torque(1:cut, 2).^2)), 4), ...
    'J2MotorPeakNm', round(max(abs(a.Torque(1:cut, 2))), 4), ...
    'MinBusV', round(minBusAfter, 3), ...
    'MaxTaskAngleErrDeg', NaN, ...
    'CubeDropAfterOpenMm', round(dropMm, 3), ...
    'MaxArmJointDropDeg', round(maxArmDropDeg, 3), ...
    'MinGripAfterTripN', round(minGripAfter, 2), ...
    'PeakSelfLockForceN', round(peakSelfLock, 2), ...
    'HoldUpMs', round(holdUpMs, 1), ...
    'BrakeLeadBeforeDisableMs', round(brakeLeadMs, 1), ...
    'AllFourBrakesEngaged', allFourBrakes, ...
    'J2WithinThermalScreen', true);
end

function rows = appendSummaryRow(rows, m)
r = struct( ...
    'Group', string(m.Group), 'Name', string(m.Name), 'Mode', string(m.Mode), ...
    'MassG', m.MassG, 'MuStatic', m.MuStatic, 'BusV', m.BusV, 'GripLockActive', m.GripLockActive, ...
    'Passed', double(m.Passed), 'StatusNote', string(m.StatusNote), ...
    'J2MotorTaskRmsNm', m.J2MotorTaskRmsNm, 'J2WithinThermalScreen', double(m.J2WithinThermalScreen), ...
    'FinalXYErrorMm', m.FinalXYErrorMm, ...
    'MinCarryLiftMm', m.MinCarryLiftMm, 'MinCarryGripN', m.MinCarryGripN, ...
    'MinBusV', m.MinBusV, 'CubeDropAfterOpenMm', m.CubeDropAfterOpenMm, ...
    'MaxArmJointDropDeg', m.MaxArmJointDropDeg, 'PeakSelfLockForceN', m.PeakSelfLockForceN, ...
    'HoldUpMs', m.HoldUpMs, 'BrakeLeadBeforeDisableMs', m.BrakeLeadBeforeDisableMs);
if isempty(rows)
    rows = r;
else
    rows(end + 1) = r;
end
end

function a = extractTrace(o, t, origin)
a.Time = t;
a.State = readSig(o.system_state, t, true);
a.Clock = readSig(o.system_task_clock, t, true);
a.UsingTask = readSig(o.system_using_task_reference, t, true);
a.Fault = readSig(o.system_fault, t, true);
a.Cut = readSig(o.system_supply_disconnected, t, true);
a.UV = readSig(o.el_uvlo, t, true);
a.BrakeRelease = readSig(o.el_brake_release, t, true);
a.Enabled = readSig(o.el_driver_enable, t, true);
a.Brake = readSig(o.j2_brake_engaged, t, true);
a.Brake3 = readSig(o.j3_brake_engaged, t, true);
a.Brake4 = readSig(o.j4_brake_engaged, t, true);
a.Brake5 = readSig(o.j5_brake_engaged, t, true);
a.SelfLock = readSig(o.grip_selflock_N, t, false);
a.Bus = readSig(o.el_bus_V, t, false);
a.Cube = origin + [readSig(o.cube_dx, t, false), readSig(o.cube_dy, t, false), readSig(o.cube_dz, t, false)];
a.Contact = [sum(readSig(o.jaw_normal_1, t, false), 2), sum(readSig(o.jaw_normal_2, t, false), 2), ...
    sum(readSig(o.table_normal, t, false), 2)];
a.Angle = zeros(numel(t), 6);
a.Torque = zeros(numel(t), 7);
for j = 1:7
    if j <= 6
        a.Angle(:, j) = readSig(o.get(['arm_q' num2str(j)]), t, false);
    end
    if j == 2
        sig = o.j2_motor_torque;
    elseif j == 7
        sig = o.fd_Grip_motorTorque;
    else
        sig = o.get(['fd_J' num2str(j) '_motorTorque']);
    end
    a.Torque(:, j) = readSig(sig, t, true);
end
end

function y = readSig(s, t, discrete)
[x, rows] = unique(s.Time(:), 'last');
v = s.Data;
if ~s.IsTimeFirst
    v = permute(v, [ndims(v), 1:ndims(v)-1]);
end
v = reshape(v, numel(s.Time), []);
if discrete
    t = min(x(end), max(x(1), t + 1e-9));
    mode = 'previous';
else
    mode = 'linear';
end
y = interp1(x, v(rows, :), t, mode, 'extrap');
end
