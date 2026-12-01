function report = run_j2_drive_tests(modelFile)
%RUN_J2_DRIVE_TESTS Reproduce the 120 g contact cycle and isolate a J2 power loss.
project=fileparts(fileparts(mfilename('fullpath')));
outputFolder=fullfile(project,'output');
if nargin<1
    modelFile=fullfile(project,'detail','sim','SixAxisPickPlace_J2Powered.slx');
end
[~,model]=fileparts(modelFile);
load_system(modelFile);
addpath(fullfile(fileparts(fileparts(project)),'tools'));
rebind_model_meshes(model,fullfile(project,'detail','group_mesh'));
ws=get_param(model,'ModelWorkspace');
plan=getVariable(ws,'pickPlacePlan');
p=jsondecode(fileread(fullfile(outputFolder,'drive_parameters.json')));
default=getVariable(ws,'j2DriveSetup');
trial=Simulink.SimulationInput(model);

fprintf('GT3 engineering torque limit, original contact task\n');
gt3=readReplay(sim(trial),plan,plan.Time);
fprintf('HTD 9 mm torque limit, original contact task\n');
htdSetup=default;
htdSetup(5)=p.BeltPulleyTorqueHTDNm;
htd=readReplay(sim(setVariable(trial,'j2DriveSetup',htdSetup,'Workspace',model)),plan,plan.Time);
fprintf('GT3 control trial with pad friction disabled\n');
zeroFriction=setBlockParameter(trial,[model '/Jaw1CubeContact'],'FrictionType','None');
zeroFriction=setBlockParameter(zeroFriction,[model '/Jaw2CubeContact'],'FrictionType','None');
withoutPadFriction=readReplay(sim(zeroFriction),plan,plan.Time);
fprintf('GT3 control trial with a deliberately reduced motor ceiling\n');
weakSetup=default;
weakSetup(6)=0.105;
weak=readReplay(sim(setVariable(trial,'j2DriveSetup',weakSetup,'Workspace',model)),plan,plan.Time);

fprintf('J2 power loss after lifting, with and without the brake\n');
stopTime=3.85;
endTime=4.30;
powerLoss=setModelParameter(trial,'StopTime',num2str(endTime));
for j=1:6
    name=['arm_reference_' num2str(j)];
    command=getVariable(ws,name);
    powerLoss=setVariable(powerLoss,name,freeze(command,stopTime),'Workspace',model);
end
powerLoss=setVariable(powerLoss,'jawCommand',freeze(getVariable(ws,'jawCommand'),stopTime),'Workspace',model);
faultSetup=default;
faultSetup(10)=stopTime;
faultSetup(11)=1;
faultSetup(20)=stopTime;
faultTime=(0:p.ControllerSampleTimeS:endTime)';
stopped=readReplay(sim(setVariable(powerLoss,'j2DriveSetup',faultSetup,'Workspace',model)),plan,faultTime);
htdBrakeSetup=faultSetup;
htdBrakeSetup(5)=p.BeltPulleyTorqueHTDNm;
htdStop=readReplay(sim(setVariable(powerLoss,'j2DriveSetup',htdBrakeSetup,'Workspace',model)),plan,faultTime);
faultSetup(11)=0;
unbraked=readReplay(sim(setVariable(powerLoss,'j2DriveSetup',faultSetup,'Workspace',model)),plan,faultTime);
fprintf('Commanded stop, with the brake applied before J2 motor current is cut\n');
normalStopSetup=faultSetup;
normalStopSetup(10)=3.92;
normalStopSetup(11)=1;
ordered=readReplay(sim(setVariable(powerLoss,'j2DriveSetup',normalStopSetup,'Workspace',model)),plan,faultTime);

[robot,layout]=create_arm_robot(false,fullfile(project,'detail'));
pad=layout.Links(strcmp({layout.Links.Name},'Finger'));
toolPoint=mean(layout.Fingers,1)+pad.Shapes.Center(:)';
reports={metrics(gt3,plan,robot,toolPoint,p,default(5)), ...
    metrics(htd,plan,robot,toolPoint,p,htdSetup(5)),metrics(weak,plan,robot,toolPoint,p,weakSetup(5))};
report=struct('GT3Scenario',reports{1},'HTDScenario',reports{2},'DeliberateLimitScenario',reports{3});
report.DeliberateLimitScenario.MotorCeilingNm=weakSetup(6);
report.FrictionlessLiftMm=1000*max(withoutPadFriction.Cube(:,3)-plan.Pick(3));
report.BrakeScenario=stopMetrics(stopped,p,stopTime,true);
report.HTDBrakeScenario=stopMetrics(htdStop,p,stopTime,true);
report.NoBrakeScenario=stopMetrics(unbraked,p,stopTime,false);
report.ControlledStop=stopMetrics(ordered,p,stopTime,true);
report.ControlledStop.MotorCutTimeS=normalStopSetup(10);
report.ControlledStop.BrakeLeadBeforeMotorCutMs=1000*(normalStopSetup(10)-stopTime) ...
    -report.ControlledStop.RelativeEngagementDelayMs;
report.FaultScope='Only J2 lost motor power. Other joints and the gripper held the reference at 3.85 s.';
report.NoBrakeScenario.FinishTimeS=endTime;
baselinePath=fullfile(fileparts(project),'SixAxisArm-Integrated','output','integrated_verification.json');
baseline=jsondecode(fileread(baselinePath));
report.PreviousJ1PeakTorqueNm=baseline.JointLoads.J1.Integrated.PeakTorqueNm;
report.PreviousJ2PeakTorqueNm=baseline.JointLoads.J2.Integrated.PeakTorqueNm;
report.SamplesAcrossNominalCycle=numel(plan.Time);

replay=array2table([plan.Time gt3.Cube(:,3) htd.Cube(:,3) withoutPadFriction.Cube(:,3) weak.Cube(:,3) ...
    plan.Angles(:,2)*180/pi gt3.Angles(:,2)*180/pi htd.Angles(:,2)*180/pi weak.Angles(:,2)*180/pi ...
    gt3.Rates(:,2)*p.Ratio*60/(2*pi) gt3.Motor gt3.MotorLimit gt3.AxisTorque gt3.Torques(:,1) ...
    gt3.RequestedMotor htd.Motor htd.Capped weak.Motor weak.Capped], ...
    'VariableNames',{'Time_s','GT3CubeHeight_m','HTDCubeHeight_m','FrictionlessCubeHeight_m','LimitedCubeHeight_m', ...
    'J2Reference_deg','GT3J2_deg','HTDJ2_deg','LimitedJ2_deg','GT3MotorSpeed_rpm','GT3Motor_Nm', ...
    'GT3MotorCeiling_Nm','GT3AxisTorque_Nm','GT3YawTorque_Nm','GT3MotorRequest_Nm', ...
    'HTDMotor_Nm','HTDCapActive','LimitedMotor_Nm','LimitedCapActive'});
writetable(replay,fullfile(outputFolder,'j2_drive_replay.csv'));
fault=array2table([faultTime stopped.Cube(:,3) unbraked.Cube(:,3) ...
    rad2deg(stopped.Angles(:,2)) rad2deg(unbraked.Angles(:,2)) ...
    stopped.Motor unbraked.Motor stopped.Brake stopped.Engaged stopped.AxisTorque unbraked.AxisTorque ...
    ordered.Cube(:,3) rad2deg(ordered.Angles(:,2)) htdStop.Cube(:,3) rad2deg(htdStop.Angles(:,2))], ...
    'VariableNames',{'Time_s','BrakeCubeZ_m','NoBrakeCubeZ_m','BrakeJ2_deg','NoBrakeJ2_deg', ...
        'BrakeMotorNm','NoBrakeMotorNm','BrakeTorqueNm','BrakeEngaged','BrakeAxisTorqueNm','NoBrakeAxisTorqueNm', ...
        'ControlledCubeZ_m','ControlledJ2_deg','HTDBrakeCubeZ_m','HTDBrakeJ2_deg'});
writetable(fault,fullfile(outputFolder,'j2_power_loss.csv'));
text=fopen(fullfile(outputFolder,'j2_drive_validation.json'),'w');
assert(text>0,'Unable to write drive validation JSON');
cleanup=onCleanup(@() fclose(text)); %#ok<NASGU>
fprintf(text,'%s\n',jsonencode(report,'PrettyPrint',true));
disp(report.GT3Scenario);
disp(report.HTDScenario);
disp(report.BrakeScenario);
disp(report.NoBrakeScenario);
disp(report.ControlledStop);
assert(report.GT3Scenario.CompletedPickPlace,'The powered GT3 scenario failed the physical pick-and-place gates.');
assert(report.GT3Scenario.LowSpeedJ2Samples>0 && report.GT3Scenario.LowSpeedMaxJ2TrackingErrorDeg<.2, ...
    'J2 did not track within 0.2 degrees at low speed during the nominal cycle.');
assert(report.GT3Scenario.MotorRmsTorqueNm < p.MotorContinuousScreenNm, ...
    'The nominal cycle exceeds the selected continuous torque screen.');
assert(report.GT3Scenario.PhysicalTorqueBalanceRmsNm<.04, ...
    'Source torque, output torque, inertia and friction do not satisfy the rotational force balance.');
assert(report.FrictionlessLiftMm < 10,'The cube lifted with pad friction disabled.');
assert(report.DeliberateLimitScenario.CapActiveSeconds > .1 && ...
    report.DeliberateLimitScenario.MotorPeakTorqueNm <= weakSetup(6)+1e-8, ...
    'The reduced torque test did not exercise the configured limit.');
assert(~any(unbraked.Engaged>.5) && any(stopped.Engaged>.5), 'The brake test did not isolate two distinct states.');
assert(abs(report.BrakeScenario.RelativeEngagementDelayMs-1000*p.BrakeResponseDelayS)<=2.1, ...
    'Brake did not engage at the configured delay.');
assert(report.BrakeScenario.MaxShoulderDropDeg < report.NoBrakeScenario.MaxShoulderDropDeg && ...
    report.BrakeScenario.CubeHeightAtEndMm > report.NoBrakeScenario.CubeHeightAtEndMm, ...
    'The limited brake did not improve the measured stop.');
assert(report.BrakeScenario.MaxPulleyTorqueNm <= default(5)+.02, ...
    'The brake stop exceeded the candidate pulley torque ceiling.');
assert(report.ControlledStop.BrakeLeadBeforeMotorCutMs>0 && ...
    report.ControlledStop.MaxCubeDropMm < report.BrakeScenario.MaxCubeDropMm, ...
    'Holding the motor on until the brake closes did not improve the stop.');
fprintf('Completed drive, torque-saturation, frictionless and J2 power-loss validation.\n');
end

function hold=freeze(signal,time)
t=signal.Time(:);
raw=reshape(signal.Data,numel(t),[]);
at=interp1(t,raw,time,'linear');
raw(t>=time,:)=repmat(at,nnz(t>=time),1);
hold=timeseries(raw,t);
end

function a=readReplay(out,plan,time)
assert(out.tout(end)>=time(end)-1e-8,'Simulation ended before the scenario was complete.');
a.Time=time;
a.Cube=plan.Pick+[sample(out.cube_dx,time) sample(out.cube_dy,time) sample(out.cube_dz,time)];
a.Contact=[sum(sample(out.jaw_normal_1,time),2) sum(sample(out.jaw_normal_2,time),2) ...
    sum(sample(out.table_normal,time),2)];
a.Angles=zeros(numel(time),6);
a.Rates=a.Angles;
a.Torques=a.Angles;
for i=1:6
    a.Angles(:,i)=sample(out.get(['arm_q' num2str(i)]),time);
    a.Rates(:,i)=sample(out.get(['arm_dq' num2str(i)]),time);
    a.Torques(:,i)=sample(out.get(['arm_tau' num2str(i)]),time);
end
a.Motor=sample(out.j2_motor_torque,time);
a.MotorLimit=sample(out.j2_motor_limit,time);
a.RequestedMotor=sample(out.j2_motor_request,time);
a.Brake=sample(out.j2_brake_torque,time);
a.Engaged=sample(out.j2_brake_engaged,time);
a.Capped=sample(out.j2_cap_active,time);
a.SourceTorque=sample(out.j2_source_torque,time);
a.AxisTorque=sample(out.j2_actual_joint_torque,time);
fields=fieldnames(a);
for i=1:numel(fields)
    assert(all(isfinite(a.(fields{i})),'all'),'Non-finite trace field %s.',fields{i});
end
end

function data=sample(sig,time)
[t,idx]=unique(sig.Time(:),'last');
raw=sig.Data;
if ~sig.IsTimeFirst
    raw=permute(raw,[ndims(raw) 1:ndims(raw)-1]);
end
raw=reshape(raw,numel(sig.Time),[]);
data=interp1(t,raw(idx,:),time,'linear','extrap');
end

function m=metrics(trace,plan,robot,tool,p,pulleyLimit)
t=trace.Time;
grip=t>=2.35 & t<=2.60;
transfer=t>=plan.TransferWindow(1)+.15 & t<=plan.TransferWindow(2)-.15;
rest=t>=plan.StopTime-.25;
position=zeros(numel(t),3);
for i=1:numel(t)
    transform=getTransform(robot,trace.Angles(i,:)','ToolCarrier');
    q=transform*[tool 1]';
    position(i,:)=q(1:3)';
end
c=median(trace.Cube(rest,:),1);
m.LiftMm=1000*(min(trace.Cube(transfer,3))-plan.Pick(3));
m.TransferMm=1000*norm(c(1:2)-plan.Pick(1:2));
m.FinalPositionErrorMm=1000*norm(c(1:2)-plan.Place(1:2));
m.GripForceEachN=median(trace.Contact(grip,1:2),1);
m.MaxToolTrackingErrorMm=1000*max(vecnorm(position-plan.PadPosition,2,2));
j2Error=rad2deg(trace.Angles(:,2)-plan.Angles(:,2));
j2SpeedDegPerSecond=abs(rad2deg(trace.Rates(:,2)));
m.LowSpeedJ2RangeDegPerSecond=[0.5 5];
lowSpeed=j2SpeedDegPerSecond>=m.LowSpeedJ2RangeDegPerSecond(1) & ...
    j2SpeedDegPerSecond<=m.LowSpeedJ2RangeDegPerSecond(2);
m.MaxJ2TrackingErrorDeg=max(abs(j2Error));
m.LowSpeedJ2Samples=nnz(lowSpeed);
m.LowSpeedMaxJ2TrackingErrorDeg=max(abs(j2Error(lowSpeed)));
m.LowSpeedRmsJ2TrackingErrorDeg=sqrt(mean(j2Error(lowSpeed).^2));
m.J2PeakAxisTorqueNm=max(abs(trace.AxisTorque));
m.J1PeakTorqueNm=max(abs(trace.Torques(:,1)));
m.MotorPeakRpm=max(abs(trace.Rates(:,2)))*p.Ratio*60/(2*pi);
m.MotorPeakTorqueNm=max(abs(trace.Motor));
m.MotorRmsTorqueNm=sqrt(trapz(t,trace.Motor.^2)/(t(end)-t(1)));
m.PeakMotorPowerW=max(abs(trace.Motor.*trace.Rates(:,2)))*p.Ratio;
m.CapActiveSeconds=trapz(t,double(trace.Capped>.5));
m.ModeledPulleyCeilingNm=pulleyLimit;
m.PeakAxisImpliedPulleyTorqueNm=max(abs(trace.AxisTorque))/(p.BeltRatio*p.BeltEfficiency);
m.PeakCommandImpliedPulleyTorqueNm=max(abs(trace.SourceTorque))/(p.BeltRatio*p.BeltEfficiency);
speed=trace.Rates(:,2);
scaled=speed/(sqrt(2)*p.FrictionBreakawaySpeedRadS);
friction=p.FrictionViscousNmPerRadS*speed+p.FrictionCoulombNm*tanh(speed/(p.FrictionBreakawaySpeedRadS/10)) ...
    +sqrt(2*exp(1))*(p.FrictionBreakawayNm-p.FrictionCoulombNm).*scaled.*exp(-scaled.^2);
imbalance=trace.SourceTorque-trace.AxisTorque-friction ...
    -p.PhysicalOutputReflectedInertiaKgM2*gradient(speed,t);
m.PhysicalTorqueBalanceRmsNm=sqrt(trapz(t,imbalance.^2)/(t(end)-t(1)));
m.CompletedPickPlace=m.LiftMm>75 && m.TransferMm>75 && m.FinalPositionErrorMm<12 && ...
    m.MaxToolTrackingErrorMm<4 && all(m.GripForceEachN>2) && ...
    max(trace.Contact(transfer,3))<.10 && min(trace.Contact(transfer,1:2),[],'all')>2 && ...
    abs(c(3)-plan.Place(3))<.002 && abs(median(trace.Contact(rest,3))-plan.CubeMass*9.81)<.25 && ...
    max(trace.Contact(rest,1:2),[],'all')<.05;
end

function result=stopMetrics(trace,p,trip,enabled)
t=trace.Time;
at=find(t>=trip-1e-10,1);
elapsed=t>=trip;
initial=trace.Angles(at,2);
result.InitialJ2Deg=rad2deg(initial);
result.CubeHeightAtTripMm=1000*trace.Cube(at,3);
result.CubeHeightAtEndMm=1000*trace.Cube(end,3);
result.MaxCubeDropMm=1000*max(trace.Cube(at,3)-trace.Cube(elapsed,3));
result.MaxShoulderDropDeg=max(abs(rad2deg(trace.Angles(elapsed,2)-initial)));
result.EndShoulderDisplacementDeg=abs(rad2deg(trace.Angles(end,2)-initial));
result.MaxPulleyTorqueNm=max(abs(trace.SourceTorque(elapsed)))/(p.BeltRatio*p.BeltEfficiency);
result.PeakAxisImpliedPulleyTorqueNm=max(abs(trace.AxisTorque(elapsed)))/(p.BeltRatio*p.BeltEfficiency);
result.PeakBrakeOutputTorqueNm=max(abs(trace.Brake(elapsed)));
result.FinishTimeS=t(end);
if enabled
    active=find(trace.Engaged>.5,1);
    assert(~isempty(active),'No brake engagement detected.');
    result.RelativeEngagementDelayMs=1000*(t(active)-trip);
    result.ShoulderDisplacementAtEngagementDeg=abs(rad2deg(trace.Angles(active,2)-initial));
    steady=t>=t(end)-.10;
    result.SettledLast100msDriftDeg=rad2deg(max(trace.Angles(steady,2))-min(trace.Angles(steady,2)));
end
end
