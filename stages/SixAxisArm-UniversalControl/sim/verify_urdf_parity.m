function verify_urdf_parity()
% Milestone C1: Dual-engine parity verification in MATLAB R2025b
% Compares importrobot('SixAxisArm.urdf') against authoritative create_arm_robot(true, detailFolder)

thisDir = fileparts(mfilename('fullpath'));
stageDir = fileparts(thisDir);
stagesDir = fileparts(stageDir);
j2Dir = fullfile(stagesDir, 'SixAxisArm-J2-DriveSim');
outDir = fullfile(stageDir, 'output');
if ~isfolder(outDir), mkdir(outDir); end

addpath(fullfile(j2Dir, 'sim'));
detailDir = fullfile(j2Dir, 'detail');

robotRef = create_arm_robot(true, detailDir);
robotRef.Gravity = [0 0 -9.81];

urdfFile = fullfile(stageDir, 'urdf', 'SixAxisArm.urdf');
robotUrdf = importrobot(urdfFile, 'DataFormat', 'column');
robotUrdf.Gravity = [0 0 -9.81];

% Canonical poses from active system workcell + B1 folded transit pose
sysWsFile = fullfile(stagesDir, 'SixAxisArm-J2-DriveSim', 'sim', 'plan_pick_place.m'); %#ok<NASGU>
sysModel = fullfile(stagesDir, 'SixAxisArm-SystemSim', 'sim', 'SixAxisPickPlace_System.slx');
if bdIsLoaded('SixAxisPickPlace_System'), close_system('SixAxisPickPlace_System', 0); end
load_system(sysModel);
ws = get_param('SixAxisPickPlace_System', 'ModelWorkspace');
plan = getVariable(ws, 'pickPlacePlan');
close_system('SixAxisPickPlace_System', 0);

qHome = zeros(6, 1);
qPick = plan.Angles(find(plan.Time >= 2.0, 1), :)';
qPlace = plan.Angles(find(plan.Time >= 7.0, 1), :)';
qFold = deg2rad([0; 2.9; -8.6; 0; 95.7; 0]);

canonical = [qHome, qPick, qPlace, qFold];
canonNames = {'Home', 'Pick', 'Place', 'FoldedTransfer'};

% Joint limits from layout (use 95% envelope for random samples)
layout = jsondecode(fileread(fullfile(j2Dir, 'arm-layout.json')));
qMin = zeros(6, 1);
qMax = zeros(6, 1);
for j = 1:6
    lim = deg2rad(layout.Joints(j).LimitsDeg);
    qMin(j) = lim(1);
    qMax(j) = lim(2);
end

rng(20261128, 'twister');
nRand = 50;
nTotal = 4 + nRand;

cases = cell(nTotal, 1);
maxFkPosErrM = 0.0;
maxFkRotErrRad = 0.0;
maxJacErr = 0.0;
maxGravErrNm = 0.0;
maxRneErrNm = 0.0;

tTool0 = trvec2tform([0.059 0 0]);
bodyCheckNames = {'Base', 'Turret', 'UpperArm', 'Forearm', 'WristRoll', 'WristPitch', 'ToolCarrier'};

for k = 1:nTotal
    if k <= 4
        name = canonNames{k};
        q = canonical(:, k);
        dq = zeros(6, 1);
        ddq = zeros(6, 1);
    else
        name = sprintf('Rand_%02d', k - 4);
        u = 0.025 + 0.95 * rand(6, 1);
        q = qMin + u .* (qMax - qMin);
        dq = -1.5 + 3.0 * rand(6, 1);
        ddq = -3.0 + 6.0 * rand(6, 1);
    end
    q8 = [q; 0; 0];
    dq8 = [dq; 0; 0];
    ddq8 = [ddq; 0; 0];

    % Compare all 7 main bodies + tool0
    for b = 1:numel(bodyCheckNames)
        bn = bodyCheckNames{b};
        tRef = getTransform(robotRef, q, bn);
        tUrdf = getTransform(robotUrdf, q8, bn);
        maxFkPosErrM = max(maxFkPosErrM, norm(tRef(1:3, 4) - tUrdf(1:3, 4)));
        maxFkRotErrRad = max(maxFkRotErrRad, rotErrRad(tRef(1:3, 1:3), tUrdf(1:3, 1:3)));
    end
    tToolRef = getTransform(robotRef, q, 'ToolCarrier') * tTool0;
    tToolUrdf = getTransform(robotUrdf, q8, 'tool0');
    maxFkPosErrM = max(maxFkPosErrM, norm(tToolRef(1:3, 4) - tToolUrdf(1:3, 4)));
    maxFkRotErrRad = max(maxFkRotErrRad, rotErrRad(tToolRef(1:3, 1:3), tToolUrdf(1:3, 1:3)));

    % Geometric Jacobian at tool0 in World frame
    jToolUrdf = geometricJacobian(robotUrdf, q8, 'tool0');
    jUrdf6 = jToolUrdf(:, 1:6);
    jTcRef = geometricJacobian(robotRef, q, 'ToolCarrier');
    pTc = getTransform(robotRef, q, 'ToolCarrier');
    dpTool = tToolRef(1:3, 4) - pTc(1:3, 4);
    jRefTool = jTcRef;
    for col = 1:6
        jRefTool(4:6, col) = jTcRef(4:6, col) + cross(jTcRef(1:3, col), dpTool);
    end
    maxJacErr = max(maxJacErr, max(abs(jRefTool - jUrdf6), [], 'all'));

    % Gravity + RNE Inverse Dynamics
    tauGravRef = inverseDynamics(robotRef, q, zeros(6, 1), zeros(6, 1));
    tauGravUrdf = inverseDynamics(robotUrdf, q8, zeros(8, 1), zeros(8, 1));
    maxGravErrNm = max(maxGravErrNm, max(abs(tauGravRef - tauGravUrdf(1:6))));

    tauRneRef = inverseDynamics(robotRef, q, dq, ddq);
    tauRneUrdf = inverseDynamics(robotUrdf, q8, dq8, ddq8);
    maxRneErrNm = max(maxRneErrNm, max(abs(tauRneRef - tauRneUrdf(1:6))));

    cases{k} = struct( ...
        'Name', name, ...
        'q', q', ...
        'dq', dq', ...
        'ddq', ddq', ...
        'T_tool0', reshape(tToolRef', 1, 16), ...
        'J_tool0', reshape(jRefTool', 1, 36), ...
        'tau_grav', tauGravRef', ...
        'tau_rne', tauRneRef');
end

assert(maxFkPosErrM < 1e-6, 'URDF FK position error exceeded 1e-6 m!');
assert(maxFkRotErrRad < 1e-6, 'URDF FK rotation error exceeded 1e-6 rad!');
assert(maxJacErr < 1e-6, 'URDF Jacobian error exceeded 1e-6!');
assert(maxGravErrNm < 1e-4, 'URDF gravity torque error exceeded 1e-4 Nm!');
assert(maxRneErrNm < 1e-4, 'URDF RNE inverse dynamics error exceeded 1e-4 Nm!');

refPayload = struct('Count', nTotal, 'Cases', {cases});
fid1 = fopen(fullfile(outDir, 'c1_matlab_reference_cases.json'), 'w', 'n', 'UTF-8');
assert(fid1 > 0);
fprintf(fid1, '%s\n', jsonencode(refPayload));
fclose(fid1);

summary = struct( ...
    'NumCases', nTotal, ...
    'MaxFkPosErrM', maxFkPosErrM, ...
    'MaxFkRotErrRad', maxFkRotErrRad, ...
    'MaxJacobianErr', maxJacErr, ...
    'MaxGravityTorqueErrNm', maxGravErrNm, ...
    'MaxRneTorqueErrNm', maxRneErrNm, ...
    'PassedAllGates', true);
fid2 = fopen(fullfile(outDir, 'c1_matlab_urdf_parity.json'), 'w', 'n', 'UTF-8');
assert(fid2 > 0);
fprintf(fid2, '%s\n', jsonencode(summary, 'PrettyPrint', true));
fclose(fid2);

fprintf('[C1 MATLAB] Parity PASSED (%d poses): FKpos=%.3e m, FKrot=%.3e rad, Jac=%.3e, Grav=%.3e Nm, RNE=%.3e Nm\n', ...
    nTotal, maxFkPosErrM, maxFkRotErrRad, maxJacErr, maxGravErrNm, maxRneErrNm);
end

function ang = rotErrRad(R1, R2)
tr = max(-1.0, min(1.0, 0.5 * (trace(R1' * R2) - 1.0)));
ang = acos(tr);
end
