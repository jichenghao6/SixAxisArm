function modelFile = build_electrical_arm()
% Add a conserving DC link, driver interlocks and encoder feedback to the full arm.
folder = fileparts(mfilename('fullpath'));
project = fileparts(folder);
stages = fileparts(project);
settings = jsondecode(fileread(fullfile(project,'electrical-parameters.json')));
base = 'SixAxisPickPlace_FullDrive';
model = 'SixAxisPickPlace_Electrical';
modelFile = fullfile(folder,[model '.slx']);
assert(~bdIsLoaded(base) && ~bdIsLoaded(model),'Close both models before building.');
load_system(fullfile(stages,'SixAxisArm-FullDriveSim','sim',[base '.slx']));
save_system(base,modelFile);
if bdIsLoaded(base), close_system(base,0); end
load_system(modelFile);
baseline = fullfile(stages,'SixAxisArm-J2-DriveSim');
bindMeshes(model,fullfile(baseline,'detail','group_mesh'));
layout = jsondecode(fileread(fullfile(baseline,'arm-layout.json')));
load_system('fl_lib');
load_system('nesl_utility');
ws = get_param(model,'ModelWorkspace');
plan = getVariable(ws,'pickPlacePlan');
period = settings.SampleTimeS;
assignin(ws,'elSupply',timeseries(settings.NominalSupplyV*[1;1],[0;plan.StopTime]));
assignin(ws,'elEnableRequest',timeseries(ones(2,7),[0;plan.StopTime]));
assignin(ws,'elEncoderHealthy',timeseries(ones(2,7),[0;plan.StopTime]));
assignin(ws,'elProtectionConfig',[settings.UndervoltageV settings.UndervoltageSamples settings.FullTorqueVoltageV]);
assignin(ws,'elTorqueConstant',settings.DriveTorqueConstantNmPerA(:));
assignin(ws,'elWindingOhm',settings.EquivalentWindingOhm(:));
assignin(ws,'elPowerConfig',[settings.DriverMotoringEfficiency settings.EnabledDriveIdleW ...
    settings.LogicPowerW settings.J2BrakeReleasePowerW settings.CurrentDemandFloorV]);
assignin(ws,'elGripStrokeM',settings.GripperClosingLimitM);

[voltage,loadCurrent] = addDcLink(model,settings,[5320 120]);
voltageHeld = sample(model,'BusSenseDelay',voltage,period,settings.NominalSupplyV,[5100 335],true);
requests = inputSignal(model,'DriveEnableCommand','elEnableRequest',[4770 435],false);
health = inputSignal(model,'EncoderSampleValidity','elEncoderHealthy',[4770 484],false);
requests = sample(model,'EnableCommandSample',requests,period,1,[4940 435],false);
health = sample(model,'EncoderValiditySample',health,period,1,[4940 484],false);
protection = codeBlock(model,folder,'DriverProtection','electrical_protection.m',[5320 440]);
wires(model,[voltageHeld requests health constant(model,'ProtectionParameters','elProtectionConfig',[5100 519])],protection.Inport);
record(model,protection.Outport(1),'el_driver_enable',[5600 448]);
record(model,protection.Outport(2),'el_derate',[5600 475]);
record(model,protection.Outport(3),'el_uvlo',[5600 502]);
record(model,protection.Outport(4),'el_encoder_fault',[5600 529]);
enables = demux(model,'DriveEnablePerChannel',protection.Outport(1),[5690 561]);
healthFlags = demux(model,'EncoderValidityPerChannel',health,[5050 548]);
scale = protection.Outport(2);

torque = zeros(1,7);
speed = torque;
always = constant(model,'TravelAllowedForRotaryAxes','1',[5000 770]);
for j=1:7
    point = [4310 725+170*(j-1)];
    if j<=6
        position = outputPort([model '/Convert_arm_q' num2str(j)]);
        actualSpeed = outputPort([model '/Convert_arm_dq' num2str(j)]);
        resolution = 2*pi/2^settings.EncoderBits(j);
        rateResolution = settings.EncoderRateResolutionRadS;
    else
        position = screwPosition(model,point+[-200 0]);
        actualSpeed = outputPort([model '/fd_Grip_ScrewOutputVelocity']);
        resolution = (0.5*settings.GripperScrewLeadM)/2^settings.EncoderBits(j);
        rateResolution = settings.ScrewRateResolutionMS;
    end
    tag = ['EL_Encoder' num2str(j)];
    cfg = [tag 'Config'];
    assignin(ws,cfg,[resolution rateResolution]);
    encoder = codeBlock(model,folder,tag,'electrical_encoder.m',point);
    % Screw feedback can feed the force limit directly through the physical solver.
    sampled = sample(model,[tag 'Sample'],position,period,0,point+[-155 5],j==7);
    rate = sample(model,[tag 'RateSample'],actualSpeed,period,0,point+[-155 37],j==7);
    wires(model,[sampled rate healthFlags(j) constant(model,[tag 'Parameters'],cfg,point+[-155 86])],encoder.Inport);
    decoded = encoder.Outport;
    record(model,decoded(1),['el_encoder_position_' num2str(j)],point+[233 0]);
    record(model,decoded(2),['el_encoder_speed_' num2str(j)],point+[233 29]);
    if j<=6
        joint = [model '/' layout.Joints(j).Name];
        replaceSignal(model,[joint '_Kp'],decoded(1));
        replaceSignal(model,[joint '_Kd'],decoded(2));
    end
    if j==2
        chart = updateCode(model,'J2_Torque_Limits_and_PowerOff_Brake', ...
            fullfile(folder,'electrical_j2_drive.m'));
        wires(model,[decoded(2) enables(j) scale],chart.Inport(8:10));
        shaftOutput = 8;
    else
        allowed = always;
        if j==7
            drive = 'fd_Grip';
            limit = add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
                [model '/EL_GripperClosingLimit'],'relop','<','const','elGripStrokeM', ...
                'Position',[point+[255 72] point+[350 105]]);
            limitPorts = ports(limit);
            wire(model,decoded(1),limitPorts.Inport(1));
            allowed = limitPorts.Outport(1);
        else
            drive = ['fd_J' num2str(j)];
        end
        replaceSignal(model,[model '/' drive '_Sample1'],decoded(2));
        chart = updateCode(model,[drive '_MotorEnvelope'],fullfile(folder,'electrical_drive_envelope.m'));
        wires(model,[enables(j) scale allowed],chart.Inport(6:8));
        shaftOutput = 6;
    end
    torque(j) = chart.Outport(2);
    speed(j) = chart.Outport(shaftOutput);
end

point = [5320 1880];
torques = mux(model,'MotorTorqueOnDcLink',torque,point+[-220 17]);
speeds = mux(model,'ShaftSpeedOnDcLink',speed,point+[-220 184]);
load = codeBlock(model,folder,'DriveCurrentDemand','electrical_load.m',point);
constants = [constant(model,'MotorTorqueConstants','elTorqueConstant',point+[-200 344]) ...
    constant(model,'MotorEquivalentResistance','elWindingOhm',point+[-200 380]) ...
    constant(model,'DriverLossParameters','elPowerConfig',point+[-200 416])];
wires(model,[voltageHeld torques speeds protection.Outport(1) constants],load.Inport);
wire(model,load.Outport(1),loadCurrent);
record(model,load.Outport(1),'el_load_A',point+[250 25]);
record(model,load.Outport(2),'el_channel_power_W',point+[250 60]);
save_system(model,modelFile);
close_system(model,0);
end

function [v,loadInput] = addDcLink(model,s,point)
source = library('fl_lib','Controlled Voltage Source',model,'EL_24VSupply',point);
sensor = library('fl_lib','Current Sensor',model,'EL_FeederCurrent',point+[135 -25]);
feeder = library('fl_lib','Resistor',model,'EL_FeederResistance',point+[260 -25]);
cap = library('fl_lib','Capacitor',model,'EL_DcLinkCapacitor',point+[490 35]);
bleed = library('fl_lib','Resistor',model,'EL_DischargeResistor',point+[490 94]);
motorLoad = library('fl_lib','Controlled Current Source',model,'EL_DrivesDcLoad',point+[490 155]);
sensorV = library('fl_lib','Voltage Sensor',model,'EL_DcLinkVoltage',point+[365 98]);
ground = library('fl_lib','Electrical Reference',model,'EL_DcReturn',point+[255 237]);
solver = library('nesl_utility','Solver Configuration',model,'EL_DcSolver',point+[130 179]);
set_param(feeder,'R',num2str(s.SourceAndFeederOhm,16));
set_param(bleed,'R',num2str(s.BleedOhm,16));
set_param(cap,'c',num2str(s.BulkCapacitanceF,16),'vc_specify','on','vc',num2str(s.NominalSupplyV,16));
sp=ports(source);
ip=ports(sensor);
rf=ports(feeder);
cp=ports(cap);
rp=ports(bleed);
lp=ports(motorLoad);
vp=ports(sensorV);
gp=ports(ground);
cfg=ports(solver);
positive=rf.RConn(1);
returnNode=gp.LConn(1);
wire(model,sp.LConn(1),ip.LConn(1));
wire(model,ip.RConn(2),rf.LConn(1));
wire(model,positive,cp.LConn(1));
wire(model,positive,rp.LConn(1));
wire(model,positive,vp.LConn(1));
% The controlled current source's positive current flows from tail to head.
wire(model,positive,lp.RConn(2));
for terminal = [sp.RConn(2) cp.RConn(1) rp.RConn(1) vp.RConn(2) lp.LConn(1) cfg.RConn(1)]
    wire(model,returnNode,terminal);
end
supply=inputSignal(model,'SupplyVoltageSchedule','elSupply',point+[-250 8],true);
wire(model,supply,toPhysical(model,'EL_SourceCommand',sp.RConn(1),'V',point+[-125 8]));
loadInput=toPhysical(model,'EL_LoadCommand',lp.RConn(1),'A',point+[630 155]);
v=fromPhysical(model,'EL_VoltageReadout',vp.RConn(1),'V',point+[632 95]);
i=fromPhysical(model,'EL_FeederReadout',ip.RConn(1),'A',point+[627 0]);
record(model,v,'el_bus_V',point+[765 96]);
record(model,i,'el_supply_A',point+[765 12]);
end

function port = screwPosition(model,point)
sensor=[model '/fd_Grip_ScrewSensor'];
before=ports(sensor);
set_param(sensor,'position_port','true');
after=ports(sensor);
physical=setdiff(after.RConn,before.RConn);
assert(isscalar(physical),'Cannot identify the additional screw-position port.');
port=fromPhysical(model,'EL_ScrewPosition',physical,'m',point);
record(model,port,'el_grip_actual_m',point+[0 42]);
end

function bindMeshes(model,folder)
blocks=find_system(model,'LookUnderMasks','all','FollowLinks','off','Type','Block');
isMesh=cellfun(@(x) isfield(get_param(x,'DialogParameters'),'ExtGeomFileName'),blocks);
assert(nnz(isMesh)==9,'Expected the nine imported meshes.');
for path=blocks(isMesh)'
    [~,name,ext]=fileparts(get_param(path{1},'ExtGeomFileName'));
    file=fullfile(folder,[name ext]);
    assert(isfile(file),'Missing mesh %s.',file);
    set_param(path{1},'ExtGeomFileName',file);
end
end

function p = codeBlock(model,folder,name,file,point)
add_block('simulink/User-Defined Functions/MATLAB Function',[model '/' name], ...
    'Position',[point point+[178 110]]);
p=updateCode(model,name,fullfile(folder,file));
end

function p = updateCode(model,name,file)
path=[model '/' name];
root=sfroot;
chart=root.find('-isa','Stateflow.EMChart','Path',path);
assert(isscalar(chart),'Expected one chart at %s.',path);
chart.Script=fileread(file);
p=ports(path);
end

function s = inputSignal(model,name,value,point,interpolate)
option='off';
if interpolate, option='on'; end
path=add_block('simulink/Sources/From Workspace',[model '/' name], ...
    'VariableName',value,'Interpolate',option,'OutputAfterFinalValue','Holding final value', ...
    'Position',[point point+[130 26]]);
s=outputPort(path);
end

function s = constant(model,name,value,point)
path=add_block('simulink/Sources/Constant',[model '/' name],'Value',value, ...
    'Position',[point point+[122 24]]);
s=outputPort(path);
end

function o = sample(model,name,i,period,initial,point,delay)
type='Zero-Order Hold';
if delay, type='Unit Delay'; end
path=add_block(['simulink/Discrete/' type],[model '/' name], ...
    'SampleTime',num2str(period,16),'Position',[point point+[92 26]]);
if delay, set_param(path,'InitialCondition',num2str(initial,16)); end
p=ports(path);
wire(model,i,p.Inport(1));
o=p.Outport(1);
end

function y = demux(model,name,x,point)
path=add_block('simulink/Signal Routing/Demux',[model '/' name],'Outputs','7', ...
    'Position',[point point+[13 111]]);
p=ports(path);
wire(model,x,p.Inport(1));
y=p.Outport;
end

function y = mux(model,name,x,point)
path=add_block('simulink/Signal Routing/Mux',[model '/' name],'Inputs','7', ...
    'Position',[point point+[13 111]]);
p=ports(path);
wires(model,x,p.Inport);
y=p.Outport(1);
end

function replaceSignal(model,block,signal)
p=ports(block);
port=p.Inport(1);
line=get_param(port,'Line');
assert(line~=-1,'No original source into %s.',block);
delete_line(line);
wire(model,signal,port);
end

function port = toPhysical(model,name,destination,unit,point)
path=library('nesl_utility','Simulink-PS Converter',model,name,point);
set_param(path,'Unit',unit);
p=ports(path);
wire(model,p.RConn(1),destination);
port=p.Inport(1);
end

function port = fromPhysical(model,name,source,unit,point)
path=library('nesl_utility','PS-Simulink Converter',model,name,point);
set_param(path,'Unit',unit);
p=ports(path);
wire(model,source,p.LConn(1));
port=p.Outport(1);
end

function path = library(lib,title,model,name,point)
pattern=['^' strrep(title,' ','\s+') '$'];
match=find_system(lib,'SearchDepth',6,'RegExp','on','Name',pattern);
assert(isscalar(match),'Expected one %s block, found %d.',title,numel(match));
path=[model '/' name];
add_block(match{1},path,'Position',[point point+[88 45]]);
end

function p = ports(block)
p=get_param(block,'PortHandles');
end

function p = outputPort(block)
handles=ports(block);
p=handles.Outport(1);
end

function wires(model,src,dst)
assert(numel(src)==numel(dst),'Unexpected signal port count.');
for k=1:numel(src), wire(model,src(k),dst(k)); end
end

function wire(model,source,destination)
add_line(model,source,destination,'autorouting','on');
end

function record(model,source,var,point)
path=add_block('simulink/Sinks/To Workspace',[model '/Log_' var], ...
    'VariableName',var,'SaveFormat','Timeseries','Position',[point point+[158 23]]);
p=ports(path);
wire(model,source,p.Inport(1));
end
