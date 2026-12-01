function report=run_system_tests(modelFile)
% Exercise the plant and operator sequence through eight physical workcell cases,
% including fail-safe loaded power loss vs. legacy no-fail-safe ablation.
folder=fileparts(mfilename('fullpath'));
project=fileparts(folder);
stages=fileparts(project);
if nargin<1, modelFile=fullfile(folder,'SixAxisPickPlace_System.slx'); end
[~,model]=fileparts(modelFile);
load_system(modelFile);
addpath(fullfile(fileparts(stages),'tools'));
rebind_model_meshes(model,fullfile(stages,'SixAxisArm-J2-DriveSim','detail','group_mesh'));
ws=get_param(model,'ModelWorkspace');
plan=getVariable(ws,'pickPlacePlan');
home=getVariable(ws,'systemHome');
p=jsondecode(fileread(fullfile(project,'system-parameters.json')));
el=jsondecode(fileread(fullfile(stages,'SixAxisArm-ElectricalSim','electrical-parameters.json')));
base=Simulink.SimulationInput(model);
dt=p.SampleTimeS;

fprintf('1. Nominal homing, grip verification, transfer and powered screw release\n');
main=trace(sim(base),(0:dt:p.NormalStopTimeS)',plan.Pick);
report.Nominal=normalMetrics(main,plan,home);
disp(report.Nominal);

fprintf('2. Misplaced workpiece: contact interlock must prevent lift\n');
shifted=plan.Pick+[0 .065 0];
miss=setModelParameter(base,'StopTime','5.10');
miss=setBlockParameter(miss,[model '/InitialCubeCenter'],'TranslationCartesianOffset',mat2str(shifted,12));
noPart=trace(sim(miss),(0:dt:5.10)',shifted);
report.MissedGrip=gripMetrics(noPart,shifted);

fprintf('3. Stop at home, reject reset with held start, reset and require fresh commands\n');
resetCase=setModelParameter(base,'StopTime','4.00');
times=[0;.08;.22;1.45;1.52;1.56;1.60;1.66;1.72;1.78;1.86;3.40;3.54;3.70;3.86;4.00];
commands=zeros(numel(times),5);
commands([2 12],1)=1;
commands([6 7 8 14],2)=1;
commands(4,3)=1;
commands([7 10],4)=1;
resetCase=setVariable(resetCase,'systemCommands',timeseries(commands,times),'Workspace',model);
reset=trace(sim(resetCase),(0:dt:4.00)',plan.Pick);
report.ControlledReset=resetMetrics(reset);

fprintf('4. Fail-safe loaded power loss (multi-axis brakes + self-locking screw + brake-before-disable)\n');
stopT=p.PowerLossStopTimeS;
power=setModelParameter(base,'StopTime',num2str(stopT,16));
commands=getVariable(ws,'systemCommands');
data=commands.Data;
data(:,5)=1;
power=setVariable(power,'systemCommands',timeseries(data,commands.Time),'Workspace',model);
outage=trace(sim(power),(0:dt:stopT)',plan.Pick);
report.LoadedPowerLoss=outageMetrics(outage,plan,true);

fprintf('5. Legacy no-fail-safe control (J2-only brake after UVLO, non-locking screw)\n');
legacy=setVariable(power,'sysProtectionCfg',[el.UndervoltageV el.UndervoltageSamples ...
    p.LegacyFullTorqueVoltageV p.BrownoutBrakeV p.BrownoutSamples p.BrakeHoldOffS p.SampleTimeS 0 ...
    p.RecoveryBusV p.RecoverySamples p.PreTorqueHoldS], ...
    'Workspace',model);
legacy=setVariable(legacy,'sysBrakeCoilW',p.Brakes.J2CoilPowerW,'Workspace',model);
for j=3:5
    b=p.Brakes.(['J' num2str(j)]);
    legacy=setVariable(legacy,['sysBrakeCfg_J' num2str(j)], ...
        [b.DelayS b.MotorRatedNm b.StiffnessNmPerRad b.DampingNmPerRadS 0],'Workspace',model);
end
legacy=setVariable(legacy,'sysGripLockCfg',[p.GripperSelfLock.HoldForceN ...
    p.GripperSelfLock.StiffnessNPerM p.GripperSelfLock.DampingNsPerM p.GripperSelfLock.OpenStopPosM 0],'Workspace',model);
outageLegacy=trace(sim(legacy),(0:dt:stopT)',plan.Pick);
report.LoadedPowerLoss_NoFailSafe=outageMetrics(outageLegacy,plan,false);

fprintf('6. Online recovery from loaded power loss (pre-torque -> brake release -> safe place-down -> return home)\n');
recStopT=16.20;
recTimes=[0; .03; .05; .08; .22; 1.58; 1.74; 6.10; 6.18; 6.35; 6.60; 6.68; 15.10; 15.20; 15.32; 15.60; 15.72; recStopT];
recCmd=zeros(numel(recTimes),5);
recCmd([4 14],1)=1;     % Home at 0.08 s & fresh Home at 15.20 s
recCmd([2 6 16],2)=1;   % Early rejected start, nominal start at 1.58 s, fresh cycle at 15.60 s
recCmd([8 11],4)=1;     % Unsafe Reset while bus dead (6.10 s) & valid Reset after bus restored (6.60 s)
recCmd(1:9,5)=1;        % Supply cut armed until 6.35 s, restored at 6.35 s
recCase=setModelParameter(base,'StopTime',num2str(recStopT,16));
recCase=setVariable(recCase,'systemCommands',timeseries(recCmd,recTimes),'Workspace',model);
recTrace=trace(sim(recCase),(0:dt:recStopT)',plan.Pick);
report.LoadedPowerLoss_OnlineRecovery=powerRecoveryMetrics(recTrace,plan,home);

fprintf('7. Non-home safe reset from MissedGrip (pick pose -> smooth return home -> fresh cycle)\n');
mgRecStopT=8.50;
mgTimes=[0; .03; .05; .08; .22; 1.58; 1.74; 5.20; 5.30; 7.20; 7.32; 7.65; 7.77; mgRecStopT];
mgCmd=zeros(numel(mgTimes),5);
mgCmd([4 10],1)=1;      % Initial Home & fresh Home at 7.20 s
mgCmd([2 6 12],2)=1;    % Early start, nominal start, fresh cycle after non-home return
mgCmd(8,4)=1;           % Reset at 5.20 s while arm sits at Pick pose (~48 deg J2)
mgCase=setModelParameter(miss,'StopTime',num2str(mgRecStopT,16));
mgCase=setVariable(mgCase,'systemCommands',timeseries(mgCmd,mgTimes),'Workspace',model);
mgTrace=trace(sim(mgCase),(0:dt:mgRecStopT)',shifted);
report.MissedGrip_NonHomeReset=nonHomeResetMetrics(mgTrace,home,5.20,7.20,7.65);

fprintf('8. J5 encoder dropout & online recovery (lock brakes -> reject while invalid -> recover -> return home)\n');
encStopT=7.20;
encTimes=[0; .03; .05; .08; .22; 1.58; 1.74; 3.00; 3.10; 3.60; 3.70; 5.75; 5.87; 6.20; 6.32; encStopT];
encCmd=zeros(numel(encTimes),5);
encCmd([4 12],1)=1;     % Initial Home & fresh Home at 5.75 s
encCmd([2 6 14],2)=1;   % Early start, nominal start, fresh cycle after recovery
encCmd([8 10],4)=1;     % Unsafe Reset at 3.00 s (J5 offline) & valid Reset at 3.60 s (J5 restored)
encHealthT=[0; 2.60; 3.40; encStopT];
encHealthD=ones(4,7);
encHealthD(2,5)=0;      % Drop J5 encoder during [2.60, 3.40) s mid-approach
encCase=setModelParameter(base,'StopTime',num2str(encStopT,16));
encCase=setVariable(encCase,'systemCommands',timeseries(encCmd,encTimes),'Workspace',model);
encCase=setVariable(encCase,'elEncoderHealthy',timeseries(encHealthD,encHealthT),'Workspace',model);
encTrace=trace(sim(encCase),(0:dt:encStopT)',plan.Pick);
report.EncoderFault_OnlineRecovery=encoderRecoveryMetrics(encTrace,home);

report.Scope='Calibrated absolute-encoder homing, taught workcell, J2-J5 power-off holding brakes, passive self-locking gripper screw, early-brownout brake-before-disable, online pre-torque fault recovery, and non-home safe reset.';
disp(report.MissedGrip);
disp(report.ControlledReset);
disp(report.LoadedPowerLoss);
disp(report.LoadedPowerLoss_NoFailSafe);
disp(report.LoadedPowerLoss_OnlineRecovery);
disp(report.MissedGrip_NonHomeReset);
disp(report.EncoderFault_OnlineRecovery);

output=fullfile(project,'output');
if ~isfolder(output), mkdir(output); end
T=[caseTable(main,"Nominal"); caseTable(noPart,"MissedGrip"); ...
    caseTable(reset,"ControlledReset"); caseTable(outage,"LoadedPowerLoss"); ...
    caseTable(outageLegacy,"LoadedPowerLoss_NoFailSafe"); ...
    caseTable(recTrace,"LoadedPowerLoss_OnlineRecovery"); ...
    caseTable(mgTrace,"MissedGrip_NonHomeReset"); ...
    caseTable(encTrace,"EncoderFault_OnlineRecovery")];
writetable(T,fullfile(output,'system_trace.csv'));
file=fopen(fullfile(output,'system_validation.json'),'w');
assert(file>0,'Cannot open the system validation JSON.');
cleanup=onCleanup(@() fclose(file)); %#ok<NASGU>
fprintf(file,'%s\n',jsonencode(report,'PrettyPrint',true));

a=report.Nominal;
assert(isequal(a.Phases(:)',[0 10 20 30 40 50 60 70 80 90 100]) && ...
    a.EarlyCycleRejected && a.HomingMaxErrorDeg<.45 && a.InitialMaxHomeOffsetDeg>2 ...
    && a.CompletedPickPlace && a.MaximumTaskAngleErrorDeg<2, ...
    'The nominal system did not complete its supervised cycle.');
m=report.MissedGrip;
assert(m.FaultCode==2 && m.MaximumStateBeforeFault==40 && m.CubePeakLiftMm<5 && ...
    m.WorkpieceSupportedAtEnd && m.DrivesStayedEnabled,'The missed-grip gate did not contain the fault.');
r=report.ControlledReset;
assert(r.StopLatched && r.UnsafeResetRejected && r.ResetAccepted && r.StoDisabledAllSeven ...
    && r.BrakesLockedOnStop && abs(r.PreTorqueLeadMs-60.0)<=0.1 && r.HeldUntilFreshStart ...
    && r.Rehomed && r.FreshCycleAccepted,'The reset/STO sequence failed its interlocks.');
o=report.LoadedPowerLoss;
assert(o.WasTransportingAtCut && o.CubeHeightAtCutMm>95 && o.MinimumGripAtCutN>2 && ...
    o.PeakFeederCurrentAfterOpenA<1e-4 && o.AllFourBrakesEngaged && o.BrakeLeadBeforeDisableMs>0 && ...
    o.AllSevenDisabled && o.AllStayedDisabled && o.PeakMotorTorqueAfterTripNm<1e-6 && ...
    o.MinimumBusV>0 && o.MinimumBusV<8 && o.FaultCode==4 && ...
    o.PayloadHeldAtEnd && o.CubeDropAfterOpenMm<5.0 && o.MinimumGripAfterTripN>=2.0 && ...
    o.CubeTableSupportN<0.05 && o.MaxArmJointDropAfterCutDeg<2.0, ...
    'Fail-safe loaded power loss did not prevent payload drop or missed brake/electrical gates.');
ol=report.LoadedPowerLoss_NoFailSafe;
assert(~ol.PayloadHeldAtEnd && ol.CubeDropAfterOpenMm>80, ...
    'Legacy no-fail-safe control did not reproduce the unbraked payload drop.');
pr=report.LoadedPowerLoss_OnlineRecovery;
assert(pr.DeadBusResetRejected && pr.ValidResetAccepted && abs(pr.PreTorqueLeadMs-60.0)<=0.1 && ...
    pr.PeakReconnectCurrentA<12.0 && pr.HandoverSagMm<2.0 && pr.MinGripDuringSafePlaceN>=2.0 && ...
    pr.PlacedAtTargetErrorMm<12 && pr.FinalTableForceN>0.9 && pr.MaxJawForceAfterReleaseN<0.05 && ...
    pr.ReturnedHomeErrorDeg<0.45 && pr.Rehomed && pr.FreshCycleAccepted && pr.FaultCleared, ...
    'Online loaded power-loss recovery failed one or more safety/handover/placement gates.');
nr=report.MissedGrip_NonHomeReset;
assert(nr.WasNonHomeBeforeResetDeg>10 && nr.ResetAccepted && nr.EnteredReturnHome && ...
    nr.ReturnedHomeErrorDeg<0.45 && nr.Rehomed && nr.FreshCycleAccepted && nr.DrivesStayedEnabled, ...
    'Non-home safe reset from MissedGrip did not smoothly return to home.');
er=report.EncoderFault_OnlineRecovery;
assert(er.FaultLatchedOnDropout && er.BrakesLockedOnEncoderFault && er.AllSevenDisabledAfterBrakeLock && ...
    er.ZeroMotorTorqueWhileBraked && er.OfflineResetRejected && ...
    er.ValidResetAccepted && abs(er.PreTorqueLeadMs-60.0)<=0.1 && er.EnteredReturnHome && ...
    er.ReturnedHomeErrorDeg<0.45 && er.Rehomed && er.FreshCycleAccepted && er.FaultCleared, ...
    'J5 encoder dropout online recovery failed interlocks or bumpless return home.');
fprintf('Full system validation passed all eight scenarios.\n');
end

function m=normalMetrics(a,p,home)
m.Phases=unique(a.State,'stable');
atHome=find(a.Homed>.5,1);
assert(~isempty(atHome),'Homing never completed.');
m.HomeReadyTimeS=a.Time(atHome);
m.InitialMaxHomeOffsetDeg=max(abs(rad2deg(a.Angle(1,:)-home)));
m.HomingMaxErrorDeg=max(abs(rad2deg(a.Angle(atHome,:)-home)));
m.EarlyCycleRejected=any(a.Rejected>.5 & a.Time<.08);
task=a.UsingTask>.5;
ref=interp1(p.Time,p.Angles,a.Clock(task),'linear');
m.MaximumTaskAngleErrorDeg=max(abs(rad2deg(a.Angle(task,:)-ref)),[],'all');
carry=a.State==60 & a.Clock>=p.TransferWindow(1)+.12 & a.Clock<=p.TransferWindow(2)-.12;
rest=a.Time>=a.Time(end)-.25;
endPos=median(a.Cube(rest,:),1);
m.CubePeakLiftMm=1000*max(a.Cube(:,3)-p.Pick(3));
m.MinimumCarryLiftMm=1000*(min(a.Cube(carry,3))-p.Pick(3));
m.TransferMm=norm(endPos(1:2)-p.Pick(1:2))*1000;
m.FinalXYErrorMm=norm(endPos(1:2)-p.Place(1:2))*1000;
m.MinimumCarryContactEachN=min(a.Contact(carry,1:2),[],1);
m.FinalTableForceN=median(a.Contact(rest,3));
m.CycleDoneTimeS=a.Time(find(a.State==100,1));
m.CompletedPickPlace=a.State(end)==100 && m.MinimumCarryLiftMm>75 && m.TransferMm>75 ...
    && m.FinalXYErrorMm<12 && abs(endPos(3)-p.Place(3))<.002 ...
    && all(m.MinimumCarryContactEachN>2) && abs(m.FinalTableForceN-p.CubeMass*9.81)<.25 ...
    && max(a.Contact(rest,1:2),[],'all')<.05 && all(a.Enabled>.5,'all');
end

function m=gripMetrics(a,pick)
m.FaultCode=a.Fault(end);
m.MaximumStateBeforeFault=max(a.State(a.State<200));
m.CubePeakLiftMm=1000*max(a.Cube(:,3)-pick(3));
m.WorkpieceSupportedAtEnd=a.Contact(end,3)>.65;
m.DrivesStayedEnabled=all(a.Enabled>.5,'all');
m.MaximumTaskClockS=max(a.Clock);
end

function m=resetMetrics(a)
between=a.Time>=1.6 & a.Time<1.72;
stoWin=a.Time>=1.52 & a.Time<=1.76;
reset=find(a.Reset>.5,1);
m.StopLatched=any(a.State==200 & a.Fault==1);
m.StoDisabledAllSeven=all(a.Enabled(stoWin,:)<.5,'all');
m.BrakesLockedOnStop=all(a.BrakeRelease(stoWin)<.5) && all(a.Brake(stoWin)>.5);
m.UnsafeResetRejected=all(a.Reset(between)<.5) && all(a.State(between)==200);
m.ResetAccepted=~isempty(reset);
if m.ResetAccepted
    m.ResetTimeS=a.Time(reset);
    reEn=find(a.Time>=m.ResetTimeS & all(a.Enabled>.5,2),1);
    brkOpen=find(a.Time>=m.ResetTimeS & a.BrakeRelease>.5,1);
    if ~isempty(reEn) && ~isempty(brkOpen)
        m.PreTorqueLeadMs=1000*(a.Time(brkOpen)-a.Time(reEn));
    else
        m.PreTorqueLeadMs=-1;
    end
else
    m.ResetTimeS=-1;
    m.PreTorqueLeadMs=-1;
end
m.HeldUntilFreshStart=all(abs(a.Clock(a.Time<3.70))<1e-8);
m.Rehomed=any(a.State==20 & a.Homed>.5 & a.Time>=3.44 & a.Time<3.70);
m.FreshCycleAccepted=any(a.State==30 & a.Clock>.02 & a.Time>=3.70);
end

function m=outageMetrics(a,p,failSafeExpected)
cut=find(a.Cut>.5,1);
trip=find(a.UV>.5,1);
brake2=find(a.Brake>.5,1);
assert(~isempty(cut) && ~isempty(trip) && ~isempty(brake2), ...
    'Disconnection, undervoltage or J2 brake event was absent from the trace.');
m.CutTimeS=a.Time(cut);
brown=find(a.Brownout>.5,1);
if isempty(brown)
    m.BrownoutTimeS=-1;
else
    m.BrownoutTimeS=a.Time(brown);
end
m.TripTimeS=a.Time(trip);
m.HoldUpMs=1000*(a.Time(trip)-a.Time(cut));
m.J2BrakeEngageTimeS=a.Time(brake2);
m.BrakeLeadBeforeDisableMs=1000*(a.Time(trip)-a.Time(brake2));
if failSafeExpected && ~isempty(brown)
    m.J2BrakeDelayFromBrownoutMs=1000*(a.Time(brake2)-a.Time(brown));
    m.BusVoltageAtBrakeEngageV=a.Bus(brake2);
else
    m.J2BrakeDelayMs=1000*(a.Time(brake2)-a.Time(trip));
end
m.AllFourBrakesEngaged=all([any(a.Brake>.5) any(a.Brake3>.5) any(a.Brake4>.5) any(a.Brake5>.5)]);
m.WasTransportingAtCut=a.State(cut)==60;
m.CubeHeightAtCutMm=1000*a.Cube(cut,3);
m.MinimumGripAtCutN=min(a.Contact(cut,1:2));
m.PeakFeederCurrentAfterOpenA=max(abs(a.Feeder(cut+4:end)));
m.AllSevenDisabled=all(a.Enabled(trip,:)<.5);
m.AllStayedDisabled=all(a.Enabled(trip:end,:)<.5,'all');
m.PeakMotorTorqueAfterTripNm=max(abs(a.Torque(trip+2:end,:)),[],'all');
m.MinimumBusV=min(a.Bus(cut:end));
m.CubeDropAfterOpenMm=1000*(a.Cube(cut,3)-min(a.Cube(cut:end,3)));
m.CubeHeightAtEndMm=1000*a.Cube(end,3);
m.MinimumGripAfterTripN=min(min(a.Contact(trip:end,1:2)));
m.EndGripEachN=a.Contact(end,1:2);
m.PayloadHeldAtEnd=min(a.Contact(end,1:2))>=2 && a.Cube(end,3)>p.Pick(3)+.02;
m.CubeTableSupportN=a.Contact(end,3);
m.MaxArmJointDropAfterCutDeg=max(abs(rad2deg(a.Angle(cut:end,:)-a.Angle(cut,:))),[],'all');
m.EndJointDriftDeg=max(abs(rad2deg(a.Angle(end,:)-a.Angle(cut,:))));
m.PeakSelfLockForceN=max(abs(a.SelfLock(cut:end)));
first=find(a.Fault>0,1);
assert(~isempty(first),'Expected a supervisory fault during supply loss.');
m.FirstFaultCode=a.Fault(first);
m.FirstFaultTimeS=a.Time(first);
m.FaultCode=a.Fault(end);
m.ObservationAfterTripMs=1000*(a.Time(end)-a.Time(trip));
end

function m=powerRecoveryMetrics(a,p,home)
t=a.Time;
deadResetWin=t>=6.08 & t<6.28;
m.DeadBusResetRejected=all(a.Reset(deadResetWin)<.5) && all(a.State(deadResetWin)==200);
m.PeakReconnectCurrentA=max(a.Feeder(t>=6.34 & t<=6.60));
acc=find(t>=6.55 & a.Reset>.5,1);
assert(~isempty(acc),'Valid recovery Reset was not accepted.');
m.ValidResetAccepted=true;
m.ResetAcceptedTimeS=t(acc);
reEn=find(t>=t(acc) & all(a.Enabled>.5,2),1);
brkOpen=find(t>=t(acc) & a.BrakeRelease>.5,1);
assert(~isempty(reEn) && ~isempty(brkOpen),'Drives or brakes did not re-energize.');
m.ServosReEnabledTimeS=t(reEn);
m.BrakesReleasedTimeS=t(brkOpen);
m.PreTorqueLeadMs=1000*(t(brkOpen)-t(reEn));
handover=t>=t(acc) & t<=t(brkOpen)+0.06;
m.HandoverSagMm=1000*(a.Cube(acc,3)-min(a.Cube(handover,3)));
m.RecoveryPhases=unique(a.State(t>=t(acc)),'stable');
safePlace=a.State==215 | a.State==220;
assert(any(safePlace),'Never entered safe blend/place-down.');
m.MinGripDuringSafePlaceN=min(min(a.Contact(safePlace,1:2)));
safeLift=a.State==235 | a.State==240;
assert(any(safeLift),'Never lifted clear after safe release.');
m.MaxJawForceAfterReleaseN=max(max(a.Contact(a.State==235 | a.State==240,1:2)));
m.PlacedAtTargetErrorMm=1000*norm(median(a.Cube(safeLift,1:2),1)-p.Place(1:2));
m.FinalTableForceN=median(a.Contact(safeLift,3));
atZero=find(t>=t(acc) & a.State==0,1);
assert(~isempty(atZero),'Recovery did not complete back to State 0.');
m.ReturnedHomeTimeS=t(atZero);
m.ReturnedHomeErrorDeg=max(abs(rad2deg(a.Angle(atZero,:)-home)));
m.Rehomed=any(a.State==20 & a.Homed>.5 & t>=15.10 & t<15.60);
m.FreshCycleAccepted=any(a.State==30 & t>=15.60);
m.FaultCleared=(a.Fault(end)==0);
end

function m=nonHomeResetMetrics(a,home,resetT,rehomeT,startT)
t=a.Time;
beforeReset=find(t<resetT-1e-6,1,'last');
m.WasNonHomeBeforeResetDeg=max(abs(rad2deg(a.Angle(beforeReset,:)-home)));
acc=find(t>=resetT-1e-6 & a.Reset>.5,1);
m.ResetAccepted=~isempty(acc);
m.EnteredReturnHome=any(a.State==240 & t>=resetT-1e-6);
atZero=find(t>=resetT-1e-6 & a.State==0,1);
assert(~isempty(atZero),'Non-home reset did not reach State 0.');
m.ReturnedHomeTimeS=t(atZero);
m.ReturnedHomeErrorDeg=max(abs(rad2deg(a.Angle(atZero,:)-home)));
m.Rehomed=any(a.State==20 & a.Homed>.5 & t>=rehomeT & t<startT);
m.FreshCycleAccepted=any(a.State==30 & t>=startT);
m.DrivesStayedEnabled=all(a.Enabled>.5,'all');
end

function m=encoderRecoveryMetrics(a,home)
t=a.Time;
lockWin=t>=2.67 & t<=3.59;
m.FaultLatchedOnDropout=any(a.State==200 & a.Fault==4 & t>=2.60 & t<3.40);
m.BrakesLockedOnEncoderFault=any(a.BrakeRelease<.5 & a.Brake>.5 & a.Brake3>.5 & a.Brake4>.5 & a.Brake5>.5 & t>=2.60 & t<3.40);
m.AllSevenDisabledAfterBrakeLock=all(a.Enabled(lockWin,:)<.5,'all');
m.ZeroMotorTorqueWhileBraked=max(abs(a.Torque(lockWin,:)),[],'all')<1e-6;
offWin=t>=2.98 & t<3.38;
m.OfflineResetRejected=all(a.Reset(offWin)<.5) && all(a.State(offWin)==200);
acc=find(t>=3.55 & a.Reset>.5,1);
assert(~isempty(acc),'Valid encoder recovery reset was not accepted.');
m.ValidResetAccepted=true;
reEn=find(t>=t(acc) & all(a.Enabled>.5,2),1);
brkOpen=find(t>=t(acc) & a.BrakeRelease>.5,1);
m.PreTorqueLeadMs=1000*(t(brkOpen)-t(reEn));
m.EnteredReturnHome=any(a.State==240 & t>=t(acc));
atZero=find(t>=t(acc) & a.State==0,1);
assert(~isempty(atZero),'Encoder recovery did not reach State 0.');
m.ReturnedHomeErrorDeg=max(abs(rad2deg(a.Angle(atZero,:)-home)));
m.Rehomed=any(a.State==20 & a.Homed>.5 & t>=5.75 & t<6.20);
m.FreshCycleAccepted=any(a.State==30 & t>=6.20);
m.FaultCleared=(a.Fault(end)==0);
end

function a=trace(o,t,origin)
assert(o.tout(end)>=t(end)-1e-8,'A workcell scenario ended early.');
a.Time=t;
a.State=read(o.system_state,t,true);
a.Clock=read(o.system_task_clock,t,true);
a.HomeClock=read(o.system_home_clock,t,true);
a.Homed=read(o.system_homed,t,true);
a.UsingTask=read(o.system_using_task_reference,t,true);
a.Reset=read(o.system_reset_accepted,t,true);
a.Rejected=read(o.system_cycle_rejected,t,true);
a.Fault=read(o.system_fault,t,true);
a.Cut=read(o.system_supply_disconnected,t,true);
a.ClearElec=read(o.system_clear_electrical,t,true);
a.RefMode=read(o.system_ref_mode,t,true);
a.UV=read(o.el_uvlo,t,true);
a.Brownout=read(o.el_brownout,t,true);
a.BrakeRelease=read(o.el_brake_release,t,true);
a.Enabled=read(o.el_driver_enable,t,true);
a.Brake=read(o.j2_brake_engaged,t,true);
a.Brake3=read(o.j3_brake_engaged,t,true);
a.Brake4=read(o.j4_brake_engaged,t,true);
a.Brake5=read(o.j5_brake_engaged,t,true);
a.SelfLock=read(o.grip_selflock_N,t,false);
a.Bus=read(o.el_bus_V,t,false);
a.Feeder=read(o.el_supply_A,t,false);
a.Cube=origin+[read(o.cube_dx,t,false) read(o.cube_dy,t,false) read(o.cube_dz,t,false)];
a.Contact=[sum(read(o.jaw_normal_1,t,false),2) sum(read(o.jaw_normal_2,t,false),2) ...
    sum(read(o.table_normal,t,false),2)];
a.Angle=zeros(numel(t),6);
a.Torque=zeros(numel(t),7);
for j=1:7
    if j<=6, a.Angle(:,j)=read(o.get(['arm_q' num2str(j)]),t,false); end
    if j==2
        signal=o.j2_motor_torque;
    elseif j==7
        signal=o.fd_Grip_motorTorque;
    else
        signal=o.get(['fd_J' num2str(j) '_motorTorque']);
    end
    a.Torque(:,j)=read(signal,t,true);
end
assert(all(isfinite([a.Bus a.Feeder a.Cube a.Contact a.Angle a.Torque a.SelfLock]),'all'), ...
    'Unexpected nonfinite workcell sample.');
end

function T=caseTable(a,name)
T=table(repmat(name,numel(a.Time),1),a.Time,a.State,a.HomeClock,a.Clock,a.Homed,a.Fault,a.Rejected, ...
    a.Reset,a.Cut,a.ClearElec,a.RefMode,a.Brownout,a.UV,a.BrakeRelease,a.Brake,a.Brake3,a.Brake4,a.Brake5, ...
    a.Bus,a.Feeder,a.Cube(:,3),a.Contact(:,1),a.Contact(:,2),a.Contact(:,3),a.SelfLock, ...
    'VariableNames',{'Scenario','Time_s','State','HomeClock_s','TaskClock_s','Homed','FaultCode','CycleRejected', ...
    'ResetAccepted','SupplyOpen','ClearElectrical','RefMode','Brownout','Undervoltage','BrakeRelease','J2Brake','J3Brake','J4Brake','J5Brake', ...
    'Bus_V','Feeder_A','CubeZ_m','Jaw1N','Jaw2N','TableN','GripSelfLockN'});
for j=1:6
    T.(['ArmQ' num2str(j) '_rad'])=a.Angle(:,j);
end
for j=1:7
    T.(['Enabled' num2str(j)])=a.Enabled(:,j);
    T.(['MotorNm' num2str(j)])=a.Torque(:,j);
end
end

function y=read(s,t,discrete)
[x,rows]=unique(s.Time(:),'last');
v=s.Data;
if ~s.IsTimeFirst, v=permute(v,[ndims(v),1:ndims(v)-1]); end
v=reshape(v,numel(s.Time),[]);
if discrete
    t=min(x(end),max(x(1),t+1e-9));
    mode='previous';
else
    mode='linear';
end
y=interp1(x,v(rows,:),t,mode,'extrap');
end
