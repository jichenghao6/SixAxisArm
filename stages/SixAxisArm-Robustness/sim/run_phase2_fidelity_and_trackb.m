function report = run_phase2_fidelity_and_trackb()
% Phase 2.2 & 2.3: Track B (40:1 MGL17-G10) SystemSim validation & non-ideal fidelity sensitivity tests.
% Reads SixAxisPickPlace_System.slx read-only; writes output/phase2_fidelity_and_trackb.json.

robSimDir = fileparts(mfilename('fullpath'));
robDir = fileparts(robSimDir);
stagesDir = fileparts(robDir);
sysDir = fullfile(stagesDir, 'SixAxisArm-SystemSim');
elDir = fullfile(stagesDir, 'SixAxisArm-ElectricalSim');
j2Dir = fullfile(stagesDir, 'SixAxisArm-J2-DriveSim');
outDir = fullfile(robDir, 'output');
if ~isfolder(outDir), mkdir(outDir); end

origDir = pwd;
cd(robSimDir);
addpath(fullfile(sysDir, 'sim'));
addpath(fullfile(elDir, 'sim'));
addpath(fullfile(j2Dir, 'sim'));
cleanupState = onCleanup(@() restoreEnv(origDir, sysDir, elDir, j2Dir)); %#ok<NASGU>

modelFile = fullfile(sysDir, 'sim', 'SixAxisPickPlace_System.slx');
model = 'SixAxisPickPlace_System';
if bdIsLoaded(model), close_system(model, 0); end
load_system(modelFile);
cleanupModel = onCleanup(@() safeClose(model)); %#ok<NASGU>
addpath(fullfile(fileparts(stagesDir), 'tools'));
rebind_model_meshes(model, fullfile(j2Dir, 'detail', 'group_mesh'));

ws = get_param(model, 'ModelWorkspace');
plan = getVariable(ws, 'pickPlacePlan');
pSys = jsondecode(fileread(fullfile(sysDir, 'system-parameters.json')));
pJ2 = jsondecode(fileread(fullfile(j2Dir, 'output', 'drive_parameters.json')));
baseCmd = getVariable(ws, 'systemCommands');
baseHome = getVariable(ws, 'systemHome');
baseStart = getVariable(ws, 'systemStart');
baseHomeT = getVariable(ws, 'systemHomeT');
baseHomeRef = getVariable(ws, 'systemHomeRef');
baseTaskRef = getVariable(ws, 'systemTaskRef');
baseSetup = getVariable(ws, 'j2DriveSetup');
oldEqJ = getVariable(ws, 'j2EquivalentInertia');
baseLoadCfg = getVariable(ws, 'elPowerConfig');
dt = pSys.SampleTimeS;

beltOnlyJ = pJ2.PhysicalOutputReflectedInertiaKgM2 - (pJ2.MotorRotorInertiaKgM2 + pJ2.GearInputInertiaAssumedKgM2) * pJ2.Ratio^2;
eqJ40 = (pJ2.MotorRotorInertiaKgM2 + pJ2.GearInputInertiaAssumedKgM2) * 40^2 + beltOnlyJ;
setup40 = baseSetup;
setup40(1) = 40;
setup40(2) = 0.90;

% Recompute J2 acceleration inertial feedforward for 40:1 Track B
tauH = baseHomeT / pSys.HomeMotionS;
dduH = (60*tauH - 180*tauH.^2 + 120*tauH.^3) / pSys.HomeMotionS^2;
ddqHome2 = dduH * (baseHome(2) - baseStart(2));
dqTask2 = gradient(plan.Angles(:, 2), plan.Time);
ddqTask2 = gradient(dqTask2, plan.Time);
homeRef40 = baseHomeRef;
homeRef40(:, 2) = baseHomeRef(:, 2) + (eqJ40 - oldEqJ) * ddqHome2;
taskRef40 = baseTaskRef;
taskRef40(:, 2) = baseTaskRef(:, 2) + (eqJ40 - oldEqJ) * ddqTask2;

fprintf('[Phase 2.3] Running Track B (40:1) & non-ideal fidelity simulations on SystemSim...\n');

    function simIn = makeBaseSim(stopT, massG, ratio40, powerCut)
        simIn = Simulink.SimulationInput(model);
        simIn = setModelParameter(simIn, 'StopTime', num2str(stopT, 16));
        simIn = setBlockParameter(simIn, [model '/Cube40mm120g'], 'Mass', num2str(massG / 1000.0, 16));
        if powerCut
            cdat = baseCmd.Data; cdat(:, 5) = 1;
            simIn = setVariable(simIn, 'systemCommands', timeseries(cdat, baseCmd.Time), 'Workspace', model);
        else
            simIn = setVariable(simIn, 'systemCommands', baseCmd, 'Workspace', model);
        end
        if ratio40
            simIn = setVariable(simIn, 'j2DriveSetup', setup40, 'Workspace', model);
            simIn = setVariable(simIn, 'j2EquivalentInertia', eqJ40, 'Workspace', model);
            simIn = setVariable(simIn, 'systemHomeRef', homeRef40, 'Workspace', model);
            simIn = setVariable(simIn, 'systemTaskRef', taskRef40, 'Workspace', model);
        end
    end

% 1. Track B Nominal 120 g & 200 g
tbNom120 = evalNom(readTrace(sim(makeBaseSim(pSys.NormalStopTimeS, 120, true, false)), (0:dt:pSys.NormalStopTimeS)', plan.Pick), plan, 120);
fprintf('  TrackB_Nominal_120g     | XYerr=%.3fmm J2RMS=%.4fNm Pass=%d\n', tbNom120.FinalXYErrorMm, tbNom120.J2MotorTaskRmsNm, tbNom120.Passed);
tbNom200 = evalNom(readTrace(sim(makeBaseSim(pSys.NormalStopTimeS, 200, true, false)), (0:dt:pSys.NormalStopTimeS)', plan.Pick), plan, 200);
fprintf('  TrackB_Nominal_200g     | XYerr=%.3fmm J2RMS=%.4fNm Pass=%d\n', tbNom200.FinalXYErrorMm, tbNom200.J2MotorTaskRmsNm, tbNom200.Passed);

% 2. Track B PowerLoss 120 g & 200 g
tbPl120 = evalPL(readTrace(sim(makeBaseSim(pSys.PowerLossStopTimeS, 120, true, true)), (0:dt:pSys.PowerLossStopTimeS)', plan.Pick), plan);
fprintf('  TrackB_PowerLoss_120g   | Drop=%.2fmm HoldUp=%.1fms Lead=%.1fms Held=%d\n', tbPl120.CubeDropAfterOpenMm, tbPl120.HoldUpMs, tbPl120.BrakeLeadBeforeDisableMs, tbPl120.PayloadHeldAtEnd);
tbPl200 = evalPL(readTrace(sim(makeBaseSim(pSys.PowerLossStopTimeS, 200, true, true)), (0:dt:pSys.PowerLossStopTimeS)', plan.Pick), plan);
fprintf('  TrackB_PowerLoss_200g   | Drop=%.2fmm HoldUp=%.1fms Lead=%.1fms Held=%d\n', tbPl200.CubeDropAfterOpenMm, tbPl200.HoldUpMs, tbPl200.BrakeLeadBeforeDisableMs, tbPl200.PayloadHeldAtEnd);

% 3. Track B Online Recovery 120 g
recStopT = 16.20;
recTimes = [0; .03; .05; .08; .22; 1.58; 1.74; 6.10; 6.18; 6.35; 6.60; 6.68; 15.10; 15.20; 15.32; 15.60; 15.72; recStopT];
recCmd = zeros(numel(recTimes), 5);
recCmd([4 14], 1) = 1; recCmd([2 6 16], 2) = 1; recCmd([8 11], 4) = 1; recCmd(1:9, 5) = 1;
simRec = makeBaseSim(recStopT, 120, true, false);
simRec = setVariable(simRec, 'systemCommands', timeseries(recCmd, recTimes), 'Workspace', model);
trRec = readTrace(sim(simRec), (0:dt:recStopT)', plan.Pick);
acc = find(trRec.Time >= 6.55 & trRec.Reset > 0.5, 1);
reEn = find(trRec.Time >= trRec.Time(acc) & all(trRec.Enabled > 0.5, 2), 1);
brkOpen = find(trRec.Time >= trRec.Time(acc) & trRec.BrakeRelease > 0.5, 1);
handover = trRec.Time >= trRec.Time(acc) & trRec.Time <= trRec.Time(brkOpen) + 0.06;
tbRec = struct( ...
    'ValidResetAccepted', ~isempty(acc), ...
    'PeakReconnectCurrentA', round(max(trRec.Feeder(trRec.Time >= 6.34 & trRec.Time <= 6.60)), 3), ...
    'PreTorqueLeadMs', round(1000.0 * (trRec.Time(brkOpen) - trRec.Time(reEn)), 2), ...
    'HandoverSagMm', round(1000.0 * (trRec.Cube(acc, 3) - min(trRec.Cube(handover, 3))), 3), ...
    'Rehomed', any(trRec.State == 20 & trRec.Homed > 0.5 & trRec.Time >= 15.10 & trRec.Time < 15.60), ...
    'FreshCycleAccepted', any(trRec.State == 30 & trRec.Time >= 15.60));
fprintf('  TrackB_OnlineRecovery   | Inrush=%.2fA Lead=%.1fms Sag=%.3fmm Rehomed=%d Fresh=%d\n', ...
    tbRec.PeakReconnectCurrentA, tbRec.PreTorqueLeadMs, tbRec.HandoverSagMm, tbRec.Rehomed, tbRec.FreshCycleAccepted);

% 4. Chopper Standby Power Loss (3.5 W/axis idle vs FOC 0.32 W/axis) on 15 mF vs 47 mF
loadChopper = baseLoadCfg; loadChopper(2) = 3.5;
simCh15 = makeBaseSim(pSys.PowerLossStopTimeS, 120, false, true);
simCh15 = setVariable(simCh15, 'elPowerConfig', loadChopper, 'Workspace', model);
ch15 = evalPL(readTrace(sim(simCh15), (0:dt:pSys.PowerLossStopTimeS)', plan.Pick), plan);
fprintf('  ChopperStandby_15mF     | HoldUp=%.1fms Lead=%.1fms Drop=%.2fmm\n', ch15.HoldUpMs, ch15.BrakeLeadBeforeDisableMs, ch15.CubeDropAfterOpenMm);

simCh47 = setBlockParameter(simCh15, [model '/EL_DcLinkCapacitor'], 'c', '0.047');
ch47 = evalPL(readTrace(sim(simCh47), (0:dt:pSys.PowerLossStopTimeS)', plan.Pick), plan);
fprintf('  ChopperStandby_47mF     | HoldUp=%.1fms Lead=%.1fms Drop=%.2fmm\n', ch47.HoldUpMs, ch47.BrakeLeadBeforeDisableMs, ch47.CubeDropAfterOpenMm);

% 5. Slow diode brake release delay (120 ms vs 50 ms TVS)
simDiode = makeBaseSim(pSys.PowerLossStopTimeS, 120, false, true);
s120 = baseSetup; s120(12) = 0.120;
simDiode = setVariable(simDiode, 'j2DriveSetup', s120, 'Workspace', model);
for j = 3:5
    b = pSys.Brakes.(['J' num2str(j)]);
    simDiode = setVariable(simDiode, ['sysBrakeCfg_J' num2str(j)], [0.120 b.MotorRatedNm b.StiffnessNmPerRad b.DampingNmPerRadS 1], 'Workspace', model);
end
diodeRes = evalPL(readTrace(sim(simDiode), (0:dt:pSys.PowerLossStopTimeS)', plan.Pick), plan);
fprintf('  SlowDiodeBrake_120ms    | HoldUp=%.1fms Lead=%.1fms Drop=%.2fmm\n', diodeRes.HoldUpMs, diodeRes.BrakeLeadBeforeDisableMs, diodeRes.CubeDropAfterOpenMm);

% 6. Output-side Gearbox Backlash Envelope (Catalog +/- [0.50, 0.25, 0.50, 0.50, 0.50, 0.25] deg)
[robot, layout] = create_arm_robot(false, fullfile(j2Dir, 'detail'));
pad = layout.Links(strcmp({layout.Links.Name}, 'Finger'));
toolPoint = mean(layout.Fingers, 1) + pad.Shapes.Center(:)';
qPlace = plan.Angles(find(plan.Time >= plan.ReleaseWindow(1), 1), :)';
pNom = getTransform(robot, qPlace, 'ToolCarrier') * [toolPoint 1]'; pNom = pNom(1:3)';
blDeg = [0.50 0.25 0.50 0.50 0.50 0.25];
blRad = deg2rad(blDeg);
wcXY = 0; wcZ = 0;
for mask = 0:63
    s = 2 * bitget(mask, 1:6)' - 1;
    pB = getTransform(robot, qPlace + s .* blRad', 'ToolCarrier') * [toolPoint 1]'; pB = pB(1:3)';
    wcXY = max(wcXY, 1000.0 * norm(pB(1:2) - pNom(1:2)));
    wcZ = max(wcZ, 1000.0 * abs(pB(3) - pNom(3)));
end
rng(20261201, 'twister');
mcXY = zeros(500, 1);
for k = 1:500
    d = (2*rand(6,1) - 1) .* blRad';
    pB = getTransform(robot, qPlace + d, 'ToolCarrier') * [toolPoint 1]'; pB = pB(1:3)';
    mcXY(k) = 1000.0 * norm(pB(1:2) - pNom(1:2));
end
backlashEnv = struct( ...
    'CatalogHalfBacklashDeg', blDeg, ...
    'MotorSideNominalXYErrMm', 0.213, ...
    'WorstCaseOutputXYErrorMm', round(wcXY, 3), ...
    'WorstCaseOutputZErrorMm', round(wcZ, 3), ...
    'MonteCarlo500MeanXYErrorMm', round(mean(mcXY), 3), ...
    'MonteCarlo500P95XYErrorMm', round(prctile(mcXY, 95), 3));
fprintf('  GearboxBacklashEnv      | WorstXY=%.2fmm P95XY=%.2fmm WorstZ=%.2fmm\n', wcXY, backlashEnv.MonteCarlo500P95XYErrorMm, wcZ);

report = struct( ...
    'TrackB_Nominal_120g', tbNom120, ...
    'TrackB_Nominal_200g', tbNom200, ...
    'TrackB_PowerLoss_120g', tbPl120, ...
    'TrackB_PowerLoss_200g', tbPl200, ...
    'TrackB_OnlineRecovery_120g', tbRec, ...
    'ChopperStandby_15mF_PowerLoss', ch15, ...
    'ChopperStandby_47mF_PowerLoss', ch47, ...
    'SlowDiodeBrake_120ms_PowerLoss', diodeRes, ...
    'GearboxBacklash_RepeatabilityEnvelope', backlashEnv);

outFile = fullfile(outDir, 'phase2_fidelity_and_trackb.json');
fid = fopen(outFile, 'w', 'n', 'UTF-8');
assert(fid > 0);
fprintf(fid, '%s\n', jsonencode(report, 'PrettyPrint', true));
fclose(fid);
fprintf('[Phase 2.3] Wrote %s\n', outFile);
end

function safeClose(model)
if bdIsLoaded(model), close_system(model, 0); end
end

function restoreEnv(origDir, sysDir, elDir, j2Dir)
cd(origDir);
rmpath(fullfile(sysDir, 'sim'));
rmpath(fullfile(elDir, 'sim'));
rmpath(fullfile(j2Dir, 'sim'));
end

function m = evalNom(a, p, massG)
task = a.UsingTask > 0.5;
carry = a.State == 60 & a.Clock >= p.TransferWindow(1) + 0.12 & a.Clock <= p.TransferWindow(2) - 0.12;
rest = a.Time >= a.Time(end) - 0.25;
endPos = median(a.Cube(rest, :), 1);
minLift = 1000.0 * (min(a.Cube(carry, 3)) - p.Pick(3));
trans = 1000.0 * norm(endPos(1:2) - p.Pick(1:2));
xyErr = 1000.0 * norm(endPos(1:2) - p.Place(1:2));
zErr = 1000.0 * abs(endPos(3) - p.Place(3));
minGrip = min(min(a.Contact(carry, 1:2)));
tabN = median(a.Contact(rest, 3));
j2Rms = sqrt(mean(a.Torque(task, 2).^2));
passed = (a.State(end) == 100) && (minLift > 75) && (trans > 75) && (xyErr < 12) && (zErr < 2) ...
    && (minGrip > 2) && (abs(tabN - (massG/1000)*9.81) < 0.25) && all(a.Enabled > 0.5, 'all');
m = struct('MassG', massG, 'Passed', passed, 'FinalXYErrorMm', round(xyErr, 3), 'MinCarryLiftMm', round(minLift, 2), ...
    'MinCarryGripN', round(minGrip, 2), 'J2MotorTaskRmsNm', round(j2Rms, 4), 'MinBusV', round(min(a.Bus), 3));
end

function m = evalPL(a, p)
cut = find(a.Cut > 0.5, 1); trip = find(a.UV > 0.5, 1); brk2 = find(a.Brake > 0.5, 1);
if isempty(brk2), leadMs = NaN; else, leadMs = 1000.0 * (a.Time(trip) - a.Time(brk2)); end
dropMm = 1000.0 * (a.Cube(cut, 3) - min(a.Cube(cut:end, 3)));
armDrop = max(abs(rad2deg(a.Angle(cut:end, :) - a.Angle(cut, :))), [], 'all');
held = (min(a.Contact(end, 1:2)) >= 2.0) && (a.Cube(end, 3) > p.Pick(3) + 0.02);
m = struct('HoldUpMs', round(1000.0 * (a.Time(trip) - a.Time(cut)), 1), ...
    'BrakeLeadBeforeDisableMs', round(leadMs, 1), ...
    'CubeDropAfterOpenMm', round(dropMm, 3), ...
    'MaxArmJointDropDeg', round(armDrop, 3), ...
    'PayloadHeldAtEnd', held, ...
    'AllFourBrakesEngaged', all([any(a.Brake>.5), any(a.Brake3>.5), any(a.Brake4>.5), any(a.Brake5>.5)]));
end

function a = readTrace(o, t, origin)
a.Time = t;
a.State = rsig(o.system_state, t, true);
a.Clock = rsig(o.system_task_clock, t, true);
a.UsingTask = rsig(o.system_using_task_reference, t, true);
a.Homed = rsig(o.system_homed, t, true);
a.Reset = rsig(o.system_reset_accepted, t, true);
a.Cut = rsig(o.system_supply_disconnected, t, true);
a.UV = rsig(o.el_uvlo, t, true);
a.BrakeRelease = rsig(o.el_brake_release, t, true);
a.Enabled = rsig(o.el_driver_enable, t, true);
a.Brake = rsig(o.j2_brake_engaged, t, true);
a.Brake3 = rsig(o.j3_brake_engaged, t, true);
a.Brake4 = rsig(o.j4_brake_engaged, t, true);
a.Brake5 = rsig(o.j5_brake_engaged, t, true);
a.Bus = rsig(o.el_bus_V, t, false);
a.Feeder = rsig(o.el_supply_A, t, false);
a.Cube = origin + [rsig(o.cube_dx, t, false), rsig(o.cube_dy, t, false), rsig(o.cube_dz, t, false)];
a.Contact = [sum(rsig(o.jaw_normal_1, t, false), 2), sum(rsig(o.jaw_normal_2, t, false), 2), sum(rsig(o.table_normal, t, false), 2)];
a.Angle = zeros(numel(t), 6);
a.Torque = zeros(numel(t), 7);
for j = 1:7
    if j <= 6, a.Angle(:, j) = rsig(o.get(['arm_q' num2str(j)]), t, false); end
    if j == 2, sig = o.j2_motor_torque;
    elseif j == 7, sig = o.fd_Grip_motorTorque;
    else, sig = o.get(['fd_J' num2str(j) '_motorTorque']);
    end
    a.Torque(:, j) = rsig(sig, t, true);
end
end

function y = rsig(s, t, discrete)
[x, rows] = unique(s.Time(:), 'last');
v = s.Data;
if ~s.IsTimeFirst, v = permute(v, [ndims(v), 1:ndims(v)-1]); end
v = reshape(v, numel(s.Time), []);
if discrete
    t = min(x(end), max(x(1), t + 1e-9));
    mode = 'previous';
else
    mode = 'linear';
end
y = interp1(x, v(rows, :), t, mode, 'extrap');
end
