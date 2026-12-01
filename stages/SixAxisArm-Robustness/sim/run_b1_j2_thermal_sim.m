function report = run_b1_j2_thermal_sim()
%RUN_B1_J2_THERMAL_SIM Closed-loop Simscape evaluation of J2 thermal margin strategies (Milestone B1).
simFolder = fileparts(mfilename('fullpath'));
stageRoot = fileparts(simFolder);
j2Stage = fullfile(fileparts(stageRoot), 'SixAxisArm-J2-DriveSim');
outputFolder = fullfile(stageRoot, 'output');
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end

addpath(fullfile(j2Stage, 'sim'));
cleanupPath = onCleanup(@() rmpath(fullfile(j2Stage, 'sim'))); %#ok<NASGU>

modelFile = fullfile(j2Stage, 'detail', 'sim', 'SixAxisPickPlace_J2Powered.slx');
[~, model] = fileparts(modelFile);
if bdIsLoaded(model)
    close_system(model, 0);
end
load_system(modelFile);
cleanupModel = onCleanup(@() close_system(model, 0)); %#ok<NASGU>
addpath(fullfile(fileparts(fileparts(j2Stage)), 'tools'));
rebind_model_meshes(model, fullfile(j2Stage, 'detail', 'group_mesh'));

ws = get_param(model, 'ModelWorkspace');
basePlan = getVariable(ws, 'pickPlacePlan');
p = jsondecode(fileread(fullfile(j2Stage, 'output', 'drive_parameters.json')));
defaultSetup = getVariable(ws, 'j2DriveSetup');
[robot, layout] = create_arm_robot(false, fullfile(j2Stage, 'detail'));
robotWithFingers = create_arm_robot(true, fullfile(j2Stage, 'detail'));
pad = layout.Links(strcmp({layout.Links.Name}, 'Finger'));
toolPoint = mean(layout.Fingers, 1) + pad.Shapes.Center(:)';

% Identify Simscape joint position-target parameter names
jointTargetParam = cell(1, 6);
for j = 1:6
    jointPath = [model '/' layout.Joints(j).Name];
    dialog = fieldnames(get_param(jointPath, 'DialogParameters'));
    prefix = erase(dialog{find(endsWith(dialog, 'TorqueActuationMode'), 1)}, 'TorqueActuationMode');
    jointTargetParam{j} = [prefix 'PositionTargetValue'];
end

% Helper to build Simulink.SimulationInput for any custom plan and ratio
kp = [100 170 130 40 42 24];
kd = [2.8 4.5 3.0 0.65 0.75 0.40];
ktJ2 = 0.30;
rJ2 = 1.6;

    function [simIn, planOut] = makeTrial(planIn, ratioTotal, gearEff, eqInertia)
        simIn = Simulink.SimulationInput(model);
        planOut = planIn;
        q = planOut.Angles;
        dq = zeros(size(q));
        ddq = zeros(size(q));
        for j = 1:6
            dq(:, j) = gradient(q(:, j), planOut.Time);
            ddq(:, j) = gradient(dq(:, j), planOut.Time);
        end
        ff = zeros(size(q));
        for k = 1:height(q)
            ff(k, :) = inverseDynamics(robotWithFingers, q(k, :)', dq(k, :)', ddq(k, :)')';
        end
        setup = defaultSetup;
        setup(1) = ratioTotal;
        setup(2) = gearEff;
        simIn = setVariable(simIn, 'j2DriveSetup', setup, 'Workspace', model);
        simIn = setVariable(simIn, 'j2EquivalentInertia', eqInertia, 'Workspace', model);
        simIn = setVariable(simIn, 'pickPlacePlan', planOut, 'Workspace', model);
        simIn = setVariable(simIn, 'armDesiredRates', dq, 'Workspace', model);
        simIn = setVariable(simIn, 'jawCommand', timeseries(planOut.JawForce, planOut.Time), 'Workspace', model);
        for j = 1:6
            ref = ff(:, j) + kp(j)*q(:, j) + kd(j)*dq(:, j);
            if j == 2
                ref = ref + ddq(:, 2) * eqInertia;
            end
            simIn = setVariable(simIn, ['arm_reference_' num2str(j)], timeseries(ref, planOut.Time), 'Workspace', model);
            simIn = setBlockParameter(simIn, [model '/' layout.Joints(j).Name], jointTargetParam{j}, num2str(q(1, j), 16));
        end
        simIn = setModelParameter(simIn, 'StopTime', num2str(planOut.StopTime));
    end

    function trace = readTrace(out, planIn)
        t = planIn.Time;
        assert(out.tout(end) >= t(end) - 1e-8, 'Simulation ended early.');
        trace.Time = t;
        trace.Cube = planIn.Pick + [sampleSig(out.cube_dx, t), sampleSig(out.cube_dy, t), sampleSig(out.cube_dz, t)];
        trace.Contact = [sum(sampleSig(out.jaw_normal_1, t), 2), sum(sampleSig(out.jaw_normal_2, t), 2), sum(sampleSig(out.table_normal, t), 2)];
        trace.Angles = zeros(numel(t), 6);
        trace.Rates = trace.Angles;
        for j = 1:6
            trace.Angles(:, j) = sampleSig(out.get(['arm_q' num2str(j)]), t);
            trace.Rates(:, j) = sampleSig(out.get(['arm_dq' num2str(j)]), t);
        end
        trace.Motor = sampleSig(out.j2_motor_torque, t);
        trace.AxisTorque = sampleSig(out.j2_actual_joint_torque, t);
        trace.Capped = sampleSig(out.j2_cap_active, t);
    end

    function m = evalMetrics(name, trace, planIn, ratioTotal)
        t = trace.Time;
        grip = t >= planIn.CloseWindow(2) + 0.05 & t <= planIn.LiftWindow(1) - 0.02;
        transfer = t >= planIn.TransferWindow(1) + 0.15 & t <= planIn.TransferWindow(2) - 0.15;
        rest = t >= planIn.ReleaseWindow(2) + 0.15 & t <= min(planIn.StopTime, planIn.ReleaseWindow(2) + 0.55);
        pos = zeros(numel(t), 3);
        for k = 1:numel(t)
            tf = getTransform(robot, trace.Angles(k, :)', 'ToolCarrier');
            qpt = tf * [toolPoint 1]';
            pos(k, :) = qpt(1:3)';
        end
        c = median(trace.Cube(rest, :), 1);
        [maxErrM, maxIdx] = max(vecnorm(pos - planIn.PadPosition, 2, 2));
        if 1000 * maxErrM > 4.0
            qErrDeg = rad2deg(trace.Angles(maxIdx, :) - planIn.Angles(maxIdx, :));
            fprintf('  [%s] MaxErr=%.2f mm at t=%.2f s; qActualDeg=%s; qRefDeg=%s\n', ...
                name, 1000 * maxErrM, t(maxIdx), mat2str(round(rad2deg(trace.Angles(maxIdx,:)),2)), mat2str(round(rad2deg(planIn.Angles(maxIdx,:)),2)));
        end
        rmsMotor = sqrt(trapz(t, trace.Motor.^2) / (t(end) - t(1)));
        copperW = mean((trace.Motor / ktJ2).^2) * rJ2;
        m.Scenario = name;
        m.Ratio = ratioTotal;
        m.CycleDurationS = planIn.StopTime;
        m.LiftMm = 1000 * (min(trace.Cube(transfer, 3)) - planIn.Pick(3));
        m.TransferMm = 1000 * norm(c(1:2) - planIn.Pick(1:2));
        m.FinalPositionErrorMm = 1000 * norm(c(1:2) - planIn.Place(1:2));
        m.MaxToolTrackingErrorMm = 1000 * max(vecnorm(pos - planIn.PadPosition, 2, 2));
        m.GripForceEachN = median(trace.Contact(grip, 1:2), 1);
        m.MotorPeakTorqueNm = max(abs(trace.Motor));
        m.MotorRmsTorqueNm = rmsMotor;
        m.ThermalMarginPct = 100 * (p.MotorContinuousScreenNm - rmsMotor) / p.MotorContinuousScreenNm;
        m.MeanCopperLossW = copperW;
        m.MotorPeakRpm = max(abs(trace.Rates(:, 2))) * ratioTotal * 60 / (2 * pi);
        m.J2PeakAxisTorqueNm = max(abs(trace.AxisTorque));
        m.CapActiveSeconds = trapz(t, double(trace.Capped > 0.5));
        m.CompletedPickPlace = m.LiftMm > 75 && m.TransferMm > 75 && m.FinalPositionErrorMm < 12 && ...
            m.MaxToolTrackingErrorMm < 5 && all(m.GripForceEachN > 2) && ...
            max(trace.Contact(transfer, 3)) < 0.10 && min(trace.Contact(transfer, 1:2), [], 'all') > 2 && ...
            abs(c(3) - planIn.Place(3)) < 0.002 && abs(median(trace.Contact(rest, 3)) - planIn.CubeMass * 9.81) < 0.25 && ...
            max(trace.Contact(rest, 1:2), [], 'all') < 0.05;
    end

% 1. Baseline 20:1 (original 8.90 s cycle)
fprintf('[B1] 1/4 Baseline_20to1...\n');
[in1, plan1] = makeTrial(basePlan, p.Ratio, p.GearEfficiency, p.PhysicalOutputReflectedInertiaKgM2);
tr1 = readTrace(sim(in1), plan1);
m1 = evalMetrics('Baseline_20to1', tr1, plan1, p.Ratio);

% 2. Time-slowed 1.25x (11.12 s cycle)
fprintf('[B1] 2/4 Slowed_1p25x_20to1...\n');
scaleT = 1.25;
plan2 = basePlan;
plan2.StopTime = round(basePlan.StopTime * scaleT, 2);
plan2.Time = (0:0.01:plan2.StopTime)';
plan2.CloseWindow = basePlan.CloseWindow * scaleT;
plan2.LiftWindow = basePlan.LiftWindow * scaleT;
plan2.TransferWindow = basePlan.TransferWindow * scaleT;
plan2.ReleaseWindow = basePlan.ReleaseWindow * scaleT;
plan2.PadPosition = interp1(basePlan.Time * scaleT, basePlan.PadPosition, plan2.Time, 'linear', 'extrap');
plan2.Angles = interp1(basePlan.Time * scaleT, basePlan.Angles, plan2.Time, 'linear', 'extrap');
plan2.JawForce = 7 * (smoothStep(progressWin(plan2.Time, plan2.CloseWindow)) - smoothStep(progressWin(plan2.Time, plan2.ReleaseWindow)));
[in2, plan2] = makeTrial(plan2, p.Ratio, p.GearEfficiency, p.PhysicalOutputReflectedInertiaKgM2);
tr2 = readTrace(sim(in2), plan2);
m2 = evalMetrics('Slowed_1p25x_20to1', tr2, plan2, p.Ratio);

% 3. Zero-hardware shaped cycle: upright Home start/end + high folded transfer (safeHeight = 0.185 m) + trimmed dwell
fprintf('[B1] 3/4 ShapedCycle_20to1 (folded transfer + upright home duty)...\n');
plan3 = buildShapedPlan(robot, toolPoint, basePlan);
[in3, plan3] = makeTrial(plan3, p.Ratio, p.GearEfficiency, p.PhysicalOutputReflectedInertiaKgM2);
tr3 = readTrace(sim(in3), plan3);
m3 = evalMetrics('ShapedCycle_20to1', tr3, plan3, p.Ratio);

% 4. Drop-in MGL17-G10 (10:1 planetary x 4:1 GT3 = 40:1) on original 8.90 s task
fprintf('[B1] 4/4 GearboxUpgrade_MGL17G10_40to1...\n');
ratio40 = 40;
beltRatio = 4;
beltOnlyJ = p.PhysicalOutputReflectedInertiaKgM2 - (p.MotorRotorInertiaKgM2 + p.GearInputInertiaAssumedKgM2) * p.Ratio^2;
eqJ40 = (p.MotorRotorInertiaKgM2 + p.GearInputInertiaAssumedKgM2) * ratio40^2 + beltOnlyJ;
[in4, plan4] = makeTrial(basePlan, ratio40, p.GearEfficiency, eqJ40);
tr4 = readTrace(sim(in4), plan4);
m4 = evalMetrics('GearboxUpgrade_MGL17G10_40to1', tr4, plan4, ratio40);

report = struct('Baseline_20to1', m1, 'Slowed_1p25x_20to1', m2, 'ShapedCycle_20to1', m3, 'GearboxUpgrade_MGL17G10_40to1', m4);
fid = fopen(fullfile(outputFolder, 'b1_j2_thermal_sim.json'), 'w');
fprintf(fid, '%s\n', jsonencode(report, 'PrettyPrint', true));
fclose(fid);

% Export combined trace table padded to max length with NaNs for plotting
nMax = max([numel(tr1.Time), numel(tr2.Time), numel(tr3.Time), numel(tr4.Time)]);
padCol = @(v) [v(:); nan(nMax - numel(v), 1)];
T = table(padCol(tr1.Time), padCol(tr1.Motor), padCol(tr2.Time), padCol(tr2.Motor), ...
    padCol(tr3.Time), padCol(tr3.Motor), padCol(tr4.Time), padCol(tr4.Motor), ...
    'VariableNames', {'t1','m1','t2','m2','t3','m3','t4','m4'});
writetable(T, fullfile(outputFolder, 'b1_j2_thermal_traces.csv'));

disp(m1); disp(m2); disp(m3); disp(m4);
assert(m1.CompletedPickPlace && m2.CompletedPickPlace && m3.CompletedPickPlace && m4.CompletedPickPlace, ...
    'One or more B1 Simscape closed-loop contact trials failed pick-and-place.');
assert(m3.MotorRmsTorqueNm <= 0.180, 'ShapedCycle_20to1 did not achieve >= 10% thermal margin (<= 0.180 Nm).');
assert(m4.MotorRmsTorqueNm <= 0.110 && m4.MotorPeakRpm < 250, 'MGL17-G10 40:1 did not meet thermal or speed target.');
fprintf('Milestone B1 closed-loop Simscape tests PASSED all 4 scenarios.\n');
end

function plan = buildShapedPlan(robot, padCenter, basePlan)
plan = basePlan;
graspHeight = 0.031;
approachHeight = 0.086;
foldHeight = 0.220;
rFold = 0.145;
pick = plan.Pick(1:2);
place = plan.Place(1:2);
pickDir = pick / norm(pick);
placeDir = place / norm(place);
foldPickXY = rFold * pickDir;
foldPlaceXY = rFold * placeDir;

plan.CloseWindow = [1.98, 2.33];
plan.LiftWindow = [2.55, 4.25];
plan.TransferWindow = [4.10, 5.65];
plan.ReleaseWindow = [7.25, 7.65];
plan.StopTime = 10.20;
plan.Time = (0:0.01:plan.StopTime)';

qHome = zeros(6, 1);
ik = inverseKinematics('RigidBodyTree', robot, 'SolverAlgorithm', 'LevenbergMarquardt');
ik.SolverParameters.AllowRandomRestart = false;
ik.SolverParameters.SolutionTolerance = 1e-9;

    function q = solvePose(pos, seed)
        target = [plan.ToolRotation, pos(:) - plan.ToolRotation * padCenter(:); 0 0 0 1];
        q = ik('ToolCarrier', target, [1 1 1 4 4 4], seed);
        actual = getTransform(robot, q, 'ToolCarrier');
        assert(norm(target(1:3, 4) - actual(1:3, 4)) < 3e-4, 'Shaped IK failed.');
    end

seedPick = [0.34; 0.35; 0.25; 0.0; 0.95; 0.0];
qPickApproach = solvePose([pick, approachHeight], seedPick);
qPickGrasp = solvePose([pick, graspHeight], qPickApproach);
qPlaceApproach = solvePose([place, approachHeight], qPickApproach);
qPlaceGrasp = solvePose([place, graspHeight], qPlaceApproach);
% Exact analytical folded transit poses staying safely below J5 +100 deg Simscape physical limit:
% q2=+2.9 deg (0.05 rad), q3=-8.6 deg (-0.15 rad), q5=+95.7 deg (1.6708 rad) -> top-down, minimal J2 gravity
qFoldPick = [qPickApproach(1); 0.05; -0.15; 0.0; pi/2 - 0.05 + 0.15; 0.0];
qFoldPlace = [qPlaceApproach(1); 0.05; -0.15; 0.0; pi/2 - 0.05 + 0.15; 0.0];

n = numel(plan.Time);
qAll = zeros(n, 6);
posAll = zeros(n, 3);
for i = 1:n
    t = plan.Time(i);
    if t <= 1.35
        u = smoothStep(t / 1.35);
        qk = qHome + u * (qPickApproach - qHome);
    elseif t <= 1.95
        u = smoothStep((t - 1.35) / 0.60);
        p_t = [pick, approachHeight] + u * [0, 0, graspHeight - approachHeight];
        qk = solvePose(p_t, qPickApproach);
    elseif t <= 2.55
        qk = qPickGrasp;
    elseif t <= 3.10
        u = smoothStep((t - 2.55) / 0.55);
        p_t = [pick, graspHeight] + u * [0, 0, approachHeight - graspHeight];
        qk = solvePose(p_t, qPickGrasp);
    elseif t <= 4.25
        % Radial inward retraction to folded transit pose (J2 moment arm reduced ~65%)
        u = smoothStep((t - 3.10) / 1.15);
        qk = qPickApproach + u * (qFoldPick - qPickApproach);
    elseif t <= 5.45
        % Swing J1 while arm is folded close to trunk
        u = smoothStep((t - 4.25) / 1.20);
        qk = qFoldPick + u * (qFoldPlace - qFoldPick);
    elseif t <= 6.60
        u = smoothStep((t - 5.45) / 1.15);
        qk = qFoldPlace + u * (qPlaceApproach - qFoldPlace);
    elseif t <= 7.20
        u = smoothStep((t - 6.60) / 0.60);
        p_t = [place, approachHeight] + u * [0, 0, graspHeight - approachHeight];
        qk = solvePose(p_t, qPlaceApproach);
    elseif t <= 7.85
        qk = qPlaceGrasp;
    elseif t <= 8.45
        u = smoothStep((t - 7.85) / 0.60);
        p_t = [place, graspHeight] + u * [0, 0, approachHeight - graspHeight];
        qk = solvePose(p_t, qPlaceGrasp);
    elseif t <= 9.85
        u = smoothStep((t - 8.45) / 1.40);
        qk = qPlaceApproach + u * (qHome - qPlaceApproach);
    else
        qk = qHome;
    end
    qAll(i, :) = qk';
    tf = getTransform(robot, qk, 'ToolCarrier');
    p_w = tf * [padCenter(:); 1];
    posAll(i, :) = p_w(1:3)';
end
plan.Angles = qAll;
plan.PadPosition = posAll;
plan.JawForce = 7 * (smoothStep(progressWin(plan.Time, plan.CloseWindow)) - ...
    smoothStep(progressWin(plan.Time, plan.ReleaseWindow)));
end

function data = sampleSig(sig, time)
[t, idx] = unique(sig.Time(:), 'last');
raw = sig.Data;
if ~sig.IsTimeFirst
    raw = permute(raw, [ndims(raw) 1:ndims(raw)-1]);
end
raw = reshape(raw, numel(sig.Time), []);
data = interp1(t, raw(idx, :), time, 'linear', 'extrap');
end

function y = progressWin(t, w)
y = min(max((t - w(1)) / (w(2) - w(1)), 0), 1);
end

function v = smoothStep(x)
v = x.^3 .* (10 + x .* (-15 + 6 * x));
end
