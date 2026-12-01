function report = run_full_drive_tests(modelFile)
% Replay physical pick-and-place and isolate loss of friction and drive margins.
folder = fileparts(mfilename('fullpath'));
project = fileparts(folder);
if nargin<1
    modelFile = fullfile(folder,'SixAxisPickPlace_FullDrive.slx');
end
[~,model] = fileparts(modelFile);
load_system(modelFile);
stagesDir = fileparts(project);
addpath(fullfile(fileparts(stagesDir),'tools'));
rebind_model_meshes(model,fullfile(stagesDir,'SixAxisArm-J2-DriveSim','detail','group_mesh'));
workspace = get_param(model,'ModelWorkspace');
plan = getVariable(workspace,'pickPlacePlan');
params = jsondecode(fileread(fullfile(project,'drive-parameters.json')));
setup = getVariable(workspace,'j2DriveSetup');
j2Ratio = setup(1);
base = Simulink.SimulationInput(model);

fprintf('All six drives and the gripper, nominal 120 g contact task\n');
nominal = replay(sim(base),plan,j2Ratio);
fprintf('Nominal peak lift %.3f mm, peak jaw travel difference %.4f mm.\n', ...
    1000*max(nominal.Cube(:,3)-plan.Pick(3)),1000*max(abs(diff(nominal.Travel,1,2))));
fprintf('Friction removed from both jaw pads\n');
noFriction = setBlockParameter(base,[model '/Jaw1CubeContact'],'FrictionType','None');
noFriction = setBlockParameter(noFriction,[model '/Jaw2CubeContact'],'FrictionType','None');
slip = replay(sim(noFriction),plan,j2Ratio);
fprintf('Shared gripper motor deliberately limited to 0.0012 N m\n');
weakGripSpec = getVariable(workspace,'fd_Grip_spec');
weakGripSpec(3) = .0012;
weakGrip = setVariable(base,'fd_Grip_spec',weakGripSpec,'Workspace',model);
noGrip = replay(sim(weakGrip),plan,j2Ratio);
fprintf('J3 motor deliberately limited to 0.032 N m\n');
weakJ3Spec = getVariable(workspace,'fd_J3_spec');
weakJ3Spec(3) = .032;
weakJ3 = setVariable(base,'fd_J3_spec',weakJ3Spec,'Workspace',model);
noElbow = replay(sim(weakJ3),plan,j2Ratio);

j2Stage = fullfile(fileparts(project),'SixAxisArm-J2-DriveSim');
addpath(fullfile(j2Stage,'sim'));
[robot,layout] = create_arm_robot(false,fullfile(j2Stage,'detail'));
finger = layout.Links(strcmp({layout.Links.Name},'Finger'));
tool = mean(layout.Fingers,1)+finger.Shapes.Center(:)';
report.Scope = 'Single 120 g trajectory. Commercial 7-axis drive parameters with true Tr8x2 L/R single-jaw pitch (2 mm/rev/jaw) and zero phantom jaw springs.';
report.Nominal = summarize(nominal,plan,robot,tool);
report.Frictionless = summarize(slip,plan,robot,tool);
report.LowGripperTorque = summarize(noGrip,plan,robot,tool);
report.LowJ3Torque = summarize(noElbow,plan,robot,tool);
report.OutputSideInertiasKgM2 = [params.Axes.InputInertiaKgM2].*[params.Axes.Ratio].^2;
report.OutputSideInertiaAxisOrder = [params.Axes.JointIndex];
report.GripperEquivalentReflectedMassKg = params.Gripper.CombinedScrewAndMotorInertiaKgM2 / ...
    (params.Gripper.LeadPerJawMPerTurn/(2*pi))^2;

output = fullfile(project,'output');
if ~isfolder(output)
    mkdir(output);
end
replayData = table(plan.Time,1000*nominal.Cube(:,3),1000*slip.Cube(:,3),1000*noGrip.Cube(:,3), ...
    1000*noElbow.Cube(:,3),1000*nominal.Travel(:,1),1000*nominal.Travel(:,2), ...
    nominal.Contact(:,1),nominal.Contact(:,2),nominal.Contact(:,3),nominal.Grip(1).Motor, ...
    nominal.Grip(1).Output,nominal.Grip(1).Limit,nominal.JawOutput(:,1),nominal.JawOutput(:,2), ...
    'VariableNames',{'Time_s','CubeZ_mm','FrictionlessCubeZ_mm','WeakGripCubeZ_mm','WeakJ3CubeZ_mm', ...
        'Jaw1Travel_mm','Jaw2Travel_mm','Jaw1Normal_N','Jaw2Normal_N','TableNormal_N', ...
        'GripperMotor_Nm','GripperThrust_N','GripperMotorLimit_Nm','Jaw1ScrewForce_N','Jaw2ScrewForce_N'});
for j=1:6
    tag = ['J' num2str(j)];
    replayData.([tag '_Actual_deg']) = rad2deg(nominal.Angle(:,j));
    replayData.([tag '_Target_deg']) = rad2deg(plan.Angles(:,j));
    replayData.([tag '_Motor_Nm']) = nominal.Axis(j).Motor;
    replayData.([tag '_MotorLimit_Nm']) = nominal.Axis(j).Limit;
    replayData.([tag '_Joint_Nm']) = nominal.Axis(j).Output;
end
writetable(replayData,fullfile(output,'full_drive_trace.csv'));
file = fopen(fullfile(output,'full_drive_validation.json'),'w');
assert(file>0,'Unable to save full-drive validation JSON.');
cleanup = onCleanup(@() fclose(file)); %#ok<NASGU>
fprintf(file,'%s\n',jsonencode(report,'PrettyPrint',true));
disp(report.Nominal);

assert(report.Nominal.CompletedPickPlace,'Nominal all-drive cycle failed the physical pick-and-place gates.');
assert(report.Nominal.PeakJawTravelMismatchMm<.05,'The two screw-driven jaws lost synchronization.');
assert(all([report.Nominal.Axes.SecondsInLimit]<.05) && report.Nominal.Gripper.SecondsInLimit<.05, 'An actuator spent more than 50 ms in limit in the nominal cycle.');
assert(report.Frictionless.PeakLiftMm<8,'Zero-friction jaws lifted the cube.');
assert(report.LowGripperTorque.PeakLiftMm<10 && report.LowGripperTorque.Gripper.SecondsInLimit>.5, ...
    'The low gripper torque control did not exercise a loss of grip.');
assert(report.LowJ3Torque.Axes(3).SecondsInLimit>.5 && ...
    report.LowJ3Torque.Axes(3).MaxTrackingErrorDeg>2 && ...
    report.LowJ3Torque.Axes(3).MotorPeakTorqueNm<=.032+1e-8, ...
    'J3 did not respond to the deliberately restricted motor envelope.');
fprintf('Full-drive validation passed all four scenarios.\n');
end

function a = replay(out,plan,j2Ratio)
t = plan.Time;
assert(out.tout(end)>=t(end)-1e-8,'Simulation ended before completing the cycle.');
a.Cube = plan.Pick+[sample(out.cube_dx,t) sample(out.cube_dy,t) sample(out.cube_dz,t)];
a.Contact = [sum(sample(out.jaw_normal_1,t),2) sum(sample(out.jaw_normal_2,t),2) ...
    sum(sample(out.table_normal,t),2)];
a.Travel = [sample(out.jaw_1,t) sample(out.jaw_2,t)];
a.JawOutput = [sample(out.fd_Grip_Jaw1Force,t) sample(out.fd_Grip_Jaw2Force,t)];
a.Angle = zeros(numel(t),6);
for j=1:6
    a.Angle(:,j) = sample(out.get(['arm_q' num2str(j)]),t);
    if j==2
        rate = sample(out.arm_dq2,t);
        motor = sample(out.j2_motor_torque,t);
        limit = sample(out.j2_motor_limit,t);
        capped = sample(out.j2_cap_active,t);
        rpm = abs(rad2deg(rate))*j2Ratio/6;
        effort = sample(out.j2_actual_joint_torque,t);
        a.Axis(j) = struct('Motor',motor,'Limit',limit,'Limited',capped,'RPM',rpm,'Output',effort);
    else
        tag = ['fd_J' num2str(j)];
        a.Axis(j) = actuator(out,tag,'jointTorque',t);
    end
end
a.Grip = actuator(out,'fd_Grip','effort',t);
assert(all(isfinite([a.Cube a.Contact a.Travel a.JawOutput a.Angle]),'all'), 'Non-finite physical trace.');
end

function a = actuator(out,tag,effort,t)
a = struct('Motor',sample(out.get([tag '_motorTorque']),t), ...
    'Limit',sample(out.get([tag '_limit']),t),'Limited',sample(out.get([tag '_limited']),t), ...
    'RPM',sample(out.get([tag '_rpm']),t),'Output',sample(out.get([tag '_' effort]),t));
assert(all(isfinite([a.Motor a.Limit a.Limited a.RPM a.Output]),'all'),'Non-finite drive trace.');
end

function m = summarize(a,plan,robot,tool)
t = plan.Time;
carry = t>=plan.TransferWindow(1)+.15 & t<=plan.TransferWindow(2)-.15;
grip = t>=2.35 & t<=2.60;
rest = t>=plan.StopTime-.25;
position = zeros(numel(t),3);
for i=1:numel(t)
    transform = getTransform(robot,a.Angle(i,:)','ToolCarrier');
    point = transform*[tool 1]';
    position(i,:) = point(1:3)';
end
endPoint = median(a.Cube(rest,:),1);
m.PeakLiftMm = 1000*max(a.Cube(:,3)-plan.Pick(3));
m.MinimumLiftInTransferMm = 1000*(min(a.Cube(carry,3))-plan.Pick(3));
m.TransferMm = 1000*norm(endPoint(1:2)-plan.Pick(1:2));
m.FinalErrorMm = 1000*norm(endPoint(1:2)-plan.Place(1:2));
m.ToolMaxErrorMm = 1000*max(vecnorm(position-plan.PadPosition,2,2));
m.GripForceEachN = median(a.Contact(grip,1:2),1);
m.MinGripForceInTransferEachN = min(a.Contact(carry,1:2),[],1);
m.PeakJawTravelMismatchMm = 1000*max(abs(a.Travel(:,1)-a.Travel(:,2)));
m.TableForceAfterReleaseN = median(a.Contact(rest,3));
for j=1:6
    s = usage(a.Axis(j),t);
    s.Joint = j;
    s.JointPeakTorqueNm = max(abs(a.Axis(j).Output));
    s.MaxTrackingErrorDeg = max(abs(rad2deg(a.Angle(:,j)-plan.Angles(:,j))));
    m.Axes(j) = s;
end
m.Gripper = usage(a.Grip,t);
m.Gripper.PeakThrustN = max(abs(a.Grip.Output));
m.Gripper.ScrewForceEachSideAtGripN = median(a.JawOutput(grip,:),1);
m.CompletedPickPlace = m.MinimumLiftInTransferMm>75 && m.TransferMm>75 && m.FinalErrorMm<12 ...
    && m.ToolMaxErrorMm<5 && all(m.GripForceEachN>2) && all(m.MinGripForceInTransferEachN>2) ...
    && max(a.Contact(carry,3))<.10 && abs(endPoint(3)-plan.Place(3))<.002 ...
    && abs(m.TableForceAfterReleaseN-plan.CubeMass*9.81)<.25 && max(a.Contact(rest,1:2),[],'all')<.05;
end

function u = usage(a,t)
u = struct('MotorPeakTorqueNm',max(abs(a.Motor)), ...
    'MotorRmsTorqueNm',sqrt(trapz(t,a.Motor.^2)/(t(end)-t(1))), ...
    'MotorPeakRpm',max(abs(a.RPM)),'SecondsInLimit',trapz(t,double(a.Limited>.5)));
end

function data = sample(signal,t)
[x,rows] = unique(signal.Time(:),'last');
values = signal.Data;
if ~signal.IsTimeFirst
    values = permute(values,[ndims(values),1:ndims(values)-1]);
end
values = reshape(values,numel(signal.Time),[]);
data = interp1(x,values(rows,:),t,'linear','extrap');
end
