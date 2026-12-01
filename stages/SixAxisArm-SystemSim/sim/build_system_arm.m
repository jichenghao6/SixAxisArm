function modelFile = build_system_arm()
% Turn the electrical workcell into a fail-safe, feedback-supervised pick-and-place system.
folder=fileparts(mfilename('fullpath'));
project=fileparts(folder);
stages=fileparts(project);
p=jsondecode(fileread(fullfile(project,'system-parameters.json')));
base='SixAxisPickPlace_Electrical';
model='SixAxisPickPlace_System';
modelFile=fullfile(folder,[model '.slx']);
assert(~bdIsLoaded(base) && ~bdIsLoaded(model),'Close the electrical and system models before building.');
load_system(fullfile(stages,'SixAxisArm-ElectricalSim','sim',[base '.slx']));
save_system(base,modelFile);
if bdIsLoaded(base), close_system(base,0); end
load_system(modelFile);
setupRoot=fullfile(stages,'SixAxisArm-J2-DriveSim');
detail=fullfile(setupRoot,'detail');
bindMeshes(model,fullfile(detail,'group_mesh'));
addpath(fullfile(setupRoot,'sim'));
cleanupPath=onCleanup(@() rmpath(fullfile(setupRoot,'sim'))); %#ok<NASGU>
[robot,layout]=create_arm_robot(true,detail);
props=jsondecode(fileread(fullfile(detail,'rigid-group-mass.json')));
ws=get_param(model,'ModelWorkspace');
el=jsondecode(fileread(fullfile(stages,'SixAxisArm-ElectricalSim','electrical-parameters.json')));
plan=getVariable(ws,'pickPlacePlan');
home=plan.Angles(1,:);
start=home+deg2rad(p.HomeOffsetDeg(:)');
fd=jsondecode(fileread(fullfile(stages,'SixAxisArm-FullDriveSim','drive-parameters.json')));
inertia=zeros(1,6);
for n=1:numel(fd.Axes)
    axis=fd.Axes(n);
    inertia(axis.JointIndex)=axis.InputInertiaKgM2*axis.Ratio^2;
end
inertia(2)=getVariable(ws,'j2EquivalentInertia');
kp=zeros(1,6);
kd=kp;
references=zeros(numel(plan.Time),6);
for j=1:6
    joint=[model '/' layout.Joints(j).Name];
    keys=fieldnames(get_param(joint,'DialogParameters'));
    target=keys(endsWith(keys,'PositionTargetValue'));
    assert(isscalar(target),'Expected one position target for %s.',joint);
    set_param(joint,target{1},num2str(start(j),16));
    kp(j)=str2double(get_param([joint '_Kp'],'Gain'));
    kd(j)=str2double(get_param([joint '_Kd'],'Gain'));
    original=getVariable(ws,['arm_reference_' num2str(j)]);
    references(:,j)=original.Data(:);
end
taskDq=zeros(size(plan.Angles));
for j=1:6
    taskDq(:,j)=gradient(plan.Angles(:,j),plan.Time);
end
gravData=buildGravData(layout,props,plan);
for pose=[home' plan.Angles(1,:)' plan.Angles(400,:)' plan.Angles(end,:)']
    gRef=inverseDynamics(robot,pose,zeros(6,1),zeros(6,1));
    gAnalytic=verifyGravFF(pose,gravData);
    assert(max(abs(gRef-gAnalytic))<1e-4,'Analytical gravity FF disagrees with Robotics Toolbox.');
end
homeT=linspace(0,p.HomeMotionS,116)';
tau=homeT/p.HomeMotionS;
u=tau.^3.*(10-15*tau+6*tau.^2);
du=30*tau.^2.*(1-tau).^2/p.HomeMotionS;
ddu=(60*tau-180*tau.^2+120*tau.^3)/p.HomeMotionS^2;
q=start+u*(home-start);
dq=du*(home-start);
ddq=ddu*(home-start);
homeRef=q.*kp+dq.*kd+ddq.*inertia;
for n=1:numel(homeT)
    homeRef(n,:)=homeRef(n,:)+inverseDynamics(robot,q(n,:)',dq(n,:)',ddq(n,:)')';
end
assert(max(abs(homeRef(end,:)-references(1,:)))<.03,'Home and task references disagree at the handoff.');
keys=[0;.03;.05;.08;.22;1.58;1.74;p.NormalStopTimeS];
cmd=zeros(numel(keys),5);
cmd(2,2)=1;
cmd(4,1)=1;
cmd(6,2)=1;
assignin(ws,'systemCommands',timeseries(cmd,keys));
assignin(ws,'systemHome',home);
assignin(ws,'systemStart',start);
assignin(ws,'systemHomeT',homeT);
assignin(ws,'systemHomeRef',homeRef);
assignin(ws,'systemTaskT',plan.Time);
assignin(ws,'systemTaskQ',plan.Angles);
assignin(ws,'systemTaskDq',taskDq);
assignin(ws,'systemKp',kp);
assignin(ws,'systemKd',kd);
assignin(ws,'systemGravData',gravData);
assignin(ws,'systemRecSpeedScale',p.RecoverySpeedScale);
assignin(ws,'systemTaskRef',references);
assignin(ws,'systemJawRef',plan.JawForce(:));
assignin(ws,'systemCfg',[p.SampleTimeS p.HomeMotionS deg2rad(p.HomeAngleToleranceDeg) ...
    deg2rad(p.HomeRateToleranceDegS) p.StableDwellS p.HomeTimeoutS p.GripNormalEachN ...
    p.ReleasedNormalEachN p.SupportedTableNormalN p.ContactConfirmationTimeoutS ...
    p.LostGripToleranceS p.PowerCutTaskTimeS p.HealthyBusV]);
assignin(ws,'systemRecCfg',[p.BrakeReleaseSettleS p.BlendToPathS p.RecoverySpeedScale ...
    p.ReturnHomeS p.RecoveryBusV]);
assignin(ws,'systemMarks',[plan.CloseWindow(1) plan.LiftWindow plan.TransferWindow(2) ...
    plan.ReleaseWindow(1) 7.78 plan.StopTime]);

totalBrakeCoilW=p.Brakes.J2CoilPowerW+p.Brakes.J3.CoilPowerW+p.Brakes.J4.CoilPowerW+p.Brakes.J5.CoilPowerW;
assignin(ws,'sysProtectionCfg',[el.UndervoltageV el.UndervoltageSamples p.FullTorqueVoltageV ...
    p.BrownoutBrakeV p.BrownoutSamples p.BrakeHoldOffS p.SampleTimeS 1 ...
    p.RecoveryBusV p.RecoverySamples p.PreTorqueHoldS]);
assignin(ws,'sysBrakeCoilW',totalBrakeCoilW);
for j=3:5
    b=p.Brakes.(['J' num2str(j)]);
    assignin(ws,['sysBrakeCfg_J' num2str(j)],[b.DelayS b.MotorRatedNm b.StiffnessNmPerRad b.DampingNmPerRadS 1]);
end
assignin(ws,'sysGripLockCfg',[p.GripperSelfLock.HoldForceN p.GripperSelfLock.StiffnessNPerM ...
    p.GripperSelfLock.DampingNsPerM p.GripperSelfLock.OpenStopPosM 1]);
assignin(ws,'sysOpenForceEachN',p.ActiveOpenForceEachN);
assignin(ws,'sysSupplyCfg',[p.ClosedSupplyContactOhm p.PrechargeSupplyOhm p.OpenSupplyContactOhm ...
    p.PrechargeDurationS p.PrechargeBypassV p.SampleTimeS]);
set_param(model,'StopTime',num2str(p.NormalStopTimeS,16));

load_system('fl_lib');
load_system('nesl_utility');
period=p.SampleTimeS;

% Upgrade protection, DC load, multi-axis brakes, and passive gripper self-lock.
root=sfroot;
set_param([model '/ProtectionParameters'],'Value','sysProtectionCfg');
protChart=root.find('-isa','Stateflow.EMChart','Path',[model '/DriverProtection']);
protChart.Script=fileread(fullfile(folder,'system_protection.m'));
guard=ports([model '/DriverProtection']);
brakeRelease=guard.Outport(5);
brownoutSig=guard.Outport(6);
record(model,brakeRelease,'el_brake_release',[5600 556]);
record(model,brownoutSig,'el_brownout',[5600 583]);

loadChart=root.find('-isa','Stateflow.EMChart','Path',[model '/DriveCurrentDemand']);
loadChart.Script=fileread(fullfile(folder,'system_dc_load.m'));
loadPorts=ports([model '/DriveCurrentDemand']);
wire(model,brakeRelease,loadPorts.Inport(8));
wire(model,constant(model,'SystemBrakeCoilPower','sysBrakeCoilW',[5120 2330]),loadPorts.Inport(9));

j2Chart=root.find('-isa','Stateflow.EMChart','Path',[model '/J2_Torque_Limits_and_PowerOff_Brake']);
j2Chart.Script=fileread(fullfile(folder,'system_j2_drive.m'));
j2Ports=ports([model '/J2_Torque_Limits_and_PowerOff_Brake']);
wire(model,brakeRelease,j2Ports.Inport(11));

clockOut=from([model '/J2_Control_Clock']);
for j=3:5
    tag=['fd_J' num2str(j)];
    block=[model '/' tag '_MotorEnvelope'];
    axChart=root.find('-isa','Stateflow.EMChart','Path',block);
    axChart.Script=fileread(fullfile(folder,'system_braked_axis_drive.m'));
    ap=ports(block);
    qHeld=held(model,[tag '_BrakeAngleSample'],from([model '/Convert_arm_q' num2str(j)]), ...
        period,'0',[2915 120+360*(j-2)],false);
    dqHeld=held(model,[tag '_BrakeSpeedSample'],from([model '/Convert_arm_dq' num2str(j)]), ...
        period,'0',[2915 150+360*(j-2)],false);
    cfgConst=constant(model,[tag '_BrakeConfig'],['sysBrakeCfg_J' num2str(j)],[2915 180+360*(j-2)]);
    wires(model,[clockOut qHeld dqHeld brakeRelease cfgConst],ap.Inport(9:13));
    record(model,ap.Outport(7),['j' num2str(j) '_brake_engaged'],[3820 120+360*(j-2)+168]);
end

gripBlock=[model '/fd_Grip_MotorEnvelope'];
gripChart=root.find('-isa','Stateflow.EMChart','Path',gripBlock);
gripChart.Script=fileread(fullfile(folder,'system_gripper_drive.m'));
gp=ports(gripBlock);
screwPos=held(model,'Sys_GripPosSample',from([model '/EL_ScrewPosition']),period,'0',[2915 2230],true);
screwVel=held(model,'Sys_GripVelSample',from([model '/fd_Grip_ScrewOutputVelocity']),period,'0',[2915 2265],true);
lockCfg=constant(model,'Gripper_SelfLock_Config','sysGripLockCfg',[2915 2300]);
wires(model,[screwPos screwVel lockCfg],gp.Inport(9:11));
record(model,gp.Outport(7),'grip_selflock_N',[3820 2198]);

commands=add_block('simulink/Sources/From Workspace',[model '/TaskOperatorCommands'], ...
    'VariableName','systemCommands','Interpolate','off','OutputAfterFinalValue','Holding final value', ...
    'Position',[6260 126 6410 153]);
command=held(model,'TaskCommandSample',from(commands),period,'0',[6450 126],false);
angle=zeros(1,6);
speed=angle;
for j=1:6
    e=ports([model '/EL_Encoder' num2str(j)]);
    angle(j)=e.Outport(1);
    speed(j)=e.Outport(2);
end
q=held(model,'TaskPositionFeedback',mux(model,'TaskEncoderPositions',angle,[6100 234]), ...
    period,'systemStart',[6310 234],true);
dq=held(model,'TaskSpeedFeedback',mux(model,'TaskEncoderSpeeds',speed,[6100 342]), ...
    period,'0',[6310 342],true);
sensors={'Convert_jaw_normal_1','Convert_jaw_normal_2','Convert_table_normal'};
feedback=zeros(1,3);
for k=1:3
    feedback(k)=held(model,['TaskContactSample' num2str(k)], ...
        from([model '/' sensors{k}]),period,'0',[6310 433+36*k],true);
end
state=chart(model,folder,'TaskSequencer','workcell_sequence.m',[6780 210]);
wires(model,[command q dq feedback guard.Outport(1) guard.Outport(3) from([model '/BusSenseDelay']) ...
    constant(model,'TaskHomeDatum','systemHome',[6460 560]) ...
    constant(model,'TaskConfig','systemCfg',[6460 595]) ...
    constant(model,'TaskTiming','systemMarks',[6460 630]) brownoutSig ...
    from([model '/EncoderValiditySample']) brakeRelease ...
    constant(model,'TaskSeqTimeVec','systemTaskT',[6460 665]) ...
    constant(model,'TaskSeqAngles','systemTaskQ',[6460 700]) ...
    constant(model,'TaskRecConfig','systemRecCfg',[6460 735])],state.Inport);
clearElecDelay=held(model,'Sys_ClearElectricalDelay',state.Outport(12),period,'0',[6600 130],true);
wire(model,clearElecDelay,guard.Inport(5));
estopSel=add_block('simulink/Signal Routing/Selector',[model '/Sys_EStopSelector'], ...
    'InputPortWidth','5','Indices','3','Position',[6600 170 6660 195]);
ep=ports(estopSel);
wire(model,command,ep.Inport(1));
wire(model,ep.Outport(1),guard.Inport(6));
labels={'system_state','system_home_clock','system_task_clock','system_using_task_reference', ...
    'system_grip_allowed','system_supply_disconnected','system_reset_accepted','system_fault', ...
    'system_homed','system_cycle_rejected','system_release_active', ...
    'system_clear_electrical','system_ref_mode'};
for k=1:numel(labels), record(model,state.Outport(k),labels{k},[7100 150+33*k]); end

refs=chart(model,folder,'TaskMotionReferences','workcell_reference.m',[6780 835]);
names={'systemHomeT','systemHomeRef','systemTaskT','systemTaskRef','systemJawRef'};
data=zeros(1,5);
for k=1:5
    data(k)=constant(model,['ReferenceData' num2str(k)],names{k},[6480 810+30*k]);
end
openForceConst=constant(model,'ReferenceOpenForce','sysOpenForceEachN',[6480 965]);
extraRefNames={'systemTaskQ','systemTaskDq','systemKp','systemKd','systemGravData','systemRecSpeedScale'};
extraData=zeros(1,numel(extraRefNames));
for k=1:numel(extraRefNames)
    extraData(k)=constant(model,['ReferenceExtra' num2str(k)],extraRefNames{k},[6480 995+30*k]);
end
wires(model,[state.Outport(2:5) data state.Outport(11) openForceConst state.Outport(13:18) extraData],refs.Inport);
axes=add_block('simulink/Signal Routing/Demux',[model '/TaskJointReferences'], ...
    'Outputs','6','Position',[7035 750 7050 870]);
sp=ports(axes);
wire(model,refs.Outport(1),sp.Inport(1));
for j=1:6
    joint=[model '/' layout.Joints(j).Name];
    in=ports([joint '_FeedbackSum']);
    replace(model,in.Inport(1),sp.Outport(j));
    delete_block([joint '_Reference']);
end
jaw=ports([model '/fd_Grip_TotalThrustRequest']);
replace(model,jaw.Inport(1),refs.Outport(2));
delete_block([model '/Jaw1ForceCommand']);
addDisconnect(model,folder,state.Outport(6),[6250 1050]);
save_system(model,modelFile);
close_system(model,0);
end

function addDisconnect(model,folder,signal,point)
contact=library('fl_lib','Variable Resistor',model,'SupplyDisconnectContact',point);
source=ports([model '/EL_24VSupply']);
feed=ports([model '/EL_FeederCurrent']);
delete_line(get_param(source.LConn(1),'Line'));
c=ports(contact);
assert(numel(c.LConn)==2 && isscalar(c.RConn),'Unexpected supply contact ports.');
wire(model,source.LConn(1),c.LConn(2));
wire(model,c.RConn(1),feed.LConn(1));
sw=chart(model,folder,'SupplySoftStartContact','system_supply_contact.m',point+[-410 -15]);
cfgConst=constant(model,'SupplyContactConfig','sysSupplyCfg',point+[-600 45]);
wires(model,[signal from([model '/BusSenseDelay']) cfgConst],sw.Inport);
converter=library('nesl_utility','Simulink-PS Converter',model,'SupplyResistanceCommand',point+[-135 0]);
set_param(converter,'Unit','Ohm');
physical=ports(converter);
wire(model,sw.Outport(1),physical.Inport(1));
wire(model,physical.RConn(1),c.LConn(1));
end

function bindMeshes(model,folder)
blocks=find_system(model,'LookUnderMasks','all','FollowLinks','off','Type','Block');
valid=cellfun(@(x) isfield(get_param(x,'DialogParameters'),'ExtGeomFileName'),blocks);
assert(nnz(valid)==9,'Expected nine physical appearance meshes.');
for entry=blocks(valid)'
    [~,name,ext]=fileparts(get_param(entry{1},'ExtGeomFileName'));
    file=fullfile(folder,[name ext]);
    assert(isfile(file),'Cannot find mesh %s.',file);
    set_param(entry{1},'ExtGeomFileName',file);
end
end

function p=chart(model,folder,name,file,point)
block=[model '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function',block, ...
    'Position',[point point+[200 300]]);
root=sfroot;
target=root.find('-isa','Stateflow.EMChart','Path',block);
target.Script=fileread(fullfile(folder,file));
p=ports(block);
end

function s=held(model,name,in,dt,initial,point,delay)
type='Zero-Order Hold';
if delay, type='Unit Delay'; end
block=add_block(['simulink/Discrete/' type],[model '/' name], ...
    'SampleTime',num2str(dt,16),'Position',[point point+[115 25]]);
if delay, set_param(block,'InitialCondition',initial); end
p=ports(block);
wire(model,in,p.Inport(1));
s=p.Outport(1);
end

function s=mux(model,name,in,point)
block=add_block('simulink/Signal Routing/Mux',[model '/' name], ...
    'Inputs',num2str(numel(in)),'Position',[point point+[14 95]]);
p=ports(block);
wires(model,in,p.Inport);
s=p.Outport(1);
end

function s=constant(model,name,value,point)
s=from(add_block('simulink/Sources/Constant',[model '/' name],'Value',value, ...
    'Position',[point point+[136 25]]));
end

function path=library(lib,title,model,name,point)
pattern=['^' strrep(title,' ','\s+') '$'];
found=find_system(lib,'SearchDepth',6,'RegExp','on','Name',pattern);
assert(isscalar(found),'Expected one %s block, found %d.',title,numel(found));
path=[model '/' name];
add_block(found{1},path,'Position',[point point+[98 40]]);
end

function p=ports(block)
p=get_param(block,'PortHandles');
end

function s=from(block)
p=ports(block);
s=p.Outport(1);
end

function replace(model,in,out)
old=get_param(in,'Line');
assert(old~=-1,'Missing inherited signal.');
delete_line(old);
wire(model,out,in);
end

function wires(model,source,dest)
assert(numel(source)==numel(dest),'Wrong number of signal ports.');
for k=1:numel(source), wire(model,source(k),dest(k)); end
end

function wire(model,source,dest)
add_line(model,source,dest,'autorouting','on');
end

function record(model,source,var,point)
path=add_block('simulink/Sinks/To Workspace',[model '/Log_' var], ...
    'VariableName',var,'SaveFormat','Timeseries','Position',[point point+[166 22]]);
p=ports(path);
wire(model,source,p.Inport(1));
end

function gravData = buildGravData(layout,props,plan)
gravData=zeros(7,7);
for j=1:6
    spec=layout.Joints(j);
    parent=layout.Links(strcmp({layout.Links.Name},spec.Parent));
    child=layout.Links(strcmp({layout.Links.Name},spec.Child));
    rel=child.Origin(:)-parent.Origin(:);
    mEntry=props(strcmp({props.Name},spec.Child));
    mass=mEntry.MassKg;
    com=mEntry.CenterM(:);
    if strcmp(spec.Child,'ToolCarrier')
        jL=props(strcmp({props.Name},'JawLeft'));
        jR=props(strcmp({props.Name},'JawRight'));
        pL=layout.Fingers(1,:)'+jL.CenterM(:);
        pR=layout.Fingers(2,:)'+jR.CenterM(:);
        mTot=mass+jL.MassKg+jR.MassKg;
        com=(mass*com+jL.MassKg*pL+jR.MassKg*pR)/mTot;
        mass=mTot;
    end
    gravData(1:3,j)=rel;
    gravData(4:6,j)=com;
    gravData(7,j)=mass;
end
finger=layout.Links(strcmp({layout.Links.Name},'Finger'));
cubeInTool=mean(layout.Fingers,1)'+finger.Shapes.Center(:);
gravData(1:3,7)=cubeInTool;
gravData(7,7)=plan.CubeMass;
end

function tau = verifyGravFF(q,gravData)
axisIdx=[3 2 2 1 2 1];
R=zeros(3,3,6);
P=zeros(3,6);
Rp=eye(3);
Pp=zeros(3,1);
for j=1:6
    pj=Pp+Rp*gravData(1:3,j);
    a=axisIdx(j);
    c=cos(q(j)); s=sin(q(j));
    if a==1, Rm=[1 0 0; 0 c -s; 0 s c];
    elseif a==2, Rm=[c 0 s; 0 1 0; -s 0 c];
    else, Rm=[c -s 0; s c 0; 0 0 1]; end
    Rj=Rp*Rm;
    P(:,j)=pj; R(:,:,j)=Rj;
    Rp=Rj; Pp=pj;
end
comW=zeros(3,6);
for j=1:6
    comW(:,j)=P(:,j)+R(:,:,j)*gravData(4:6,j);
end
upG=[0;0;9.81];
tau=zeros(6,1);
for j=1:6
    axW=R(:,axisIdx(j),j);
    pj=P(:,j);
    acc=0;
    for i=j:6
        acc=acc+dot(axW,cross(comW(:,i)-pj,gravData(7,i)*upG));
    end
    tau(j)=acc;
end
end
