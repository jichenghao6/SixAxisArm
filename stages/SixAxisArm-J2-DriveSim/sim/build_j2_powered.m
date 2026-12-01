function modelFile = build_j2_powered()
%BUILD_J2_POWERED Connect the J2 Multibody primitive to a 1-D rotational network.
folder=fileparts(mfilename('fullpath'));
project=fileparts(folder);
p=jsondecode(fileread(fullfile(project,'output','drive_parameters.json')));
model=build_pick_place(true);
modelFile=get_param(model,'FileName');
setup=[p.Ratio p.GearEfficiency p.BeltEfficiency p.BeltRatio p.BeltPulleyTorqueGT3EngineeringNm ...
       p.MotorPeakCommandLimitNm p.MotorCurveDerate p.ControllerSampleTimeS p.CurrentLoopTimeConstantEstimateS ...
       1e6 0 p.BrakeResponseDelayS p.MotorPowerOffBrakeRatedNm p.BrakeEquivalentStiffnessNmPerRad ...
       p.BrakeEquivalentDampingNmPerRadS p.FrictionBreakawayNm p.FrictionCoulombNm ...
       p.FrictionBreakawaySpeedRadS p.FrictionViscousNmPerRadS 1e6];
ws=get_param(model,'ModelWorkspace');
assignin(ws,'j2DriveSetup',setup);
assignin(ws,'j2SpeedLut',p.MotorCurveSpeedsRpm(:)');
assignin(ws,'j2PulloutLut',p.MotorCurvePulloutNm(:)');
assignin(ws,'j2EquivalentInertia',p.PhysicalOutputReflectedInertiaKgM2);
reference=getVariable(ws,'arm_reference_2');
plan=getVariable(ws,'pickPlacePlan');
rates=getVariable(ws,'armDesiredRates');
acceleration=gradient(rates(:,2),plan.Time);
assignin(ws,'arm_reference_2',timeseries(reference.Data(:)+acceleration*p.PhysicalOutputReflectedInertiaKgM2,plan.Time));

joint=[model '/J2_Shoulder'];
jointPorts=get_param(joint,'PortHandles');
axisTorque=jointPorts.LConn(end);
axisSpeed=jointPorts.RConn(end);
oldConverter=[model '/J2_Shoulder_TorqueInput'];
converterSource=get_param(oldConverter,'ReferenceBlock');
delete_block(oldConverter);

load_system('fl_lib');
load_system('nesl_utility');
base=[1835 244];
drive=libraryBlock('fl_lib','Rotational Multibody Interface',model,'J2_Physical_Rotational_Interface',base);
source=libraryBlock('fl_lib','Ideal Torque Source',model,'J2_Motor_And_Brake_Torque',base+[190 -55]);
ref=libraryBlock('fl_lib','Mechanical Rotational Reference',model,'J2_Housing_Reference',base+[430 182]);
inertia=libraryBlock('fl_lib','Inertia',model,'J2_Physical_Reflected_Inertia',base+[390 -49]);
friction=libraryBlock('fl_lib','Rotational Friction',model,'J2_Stribeck_Friction',base+[390 50]);
set_param(inertia,'inertia','j2EquivalentInertia');
set_param(friction,'brkwy_trq',num2str(p.FrictionBreakawayNm,16), ...
    'brkwy_vel',num2str(p.FrictionBreakawaySpeedRadS,16), ...
    'Col_trq',num2str(p.FrictionCoulombNm,16),'visc_coef',num2str(p.FrictionViscousNmPerRadS,16));
ip=ports(drive);
sp=ports(source);
fp=ports(friction);
referencePort=ports(ref);
inertiaPort=ports(inertia);
connect(model,axisSpeed,ip.RConn(1));
connect(model,ip.LConn(1),axisTorque);
connect(model,ip.RConn(2),sp.LConn(1));
connect(model,ip.RConn(2),fp.LConn(1));
connect(model,ip.RConn(2),inertiaPort.LConn(1));
connect(model,ip.LConn(2),sp.RConn(2));
connect(model,ip.LConn(2),fp.RConn(1));
connect(model,ip.LConn(2),referencePort.LConn(1));

chartPath=[model '/J2_Torque_Limits_and_PowerOff_Brake'];
add_block('simulink/User-Defined Functions/MATLAB Function',chartPath, ...
    'Position',[2310 420 2495 650]);
root=sfroot;
chart=root.find('-isa','Stateflow.EMChart','Path',chartPath);
assert(isscalar(chart),'No code chart in the J2 control block.');
chart.Script=fileread(fullfile(folder,'j2_drive_controller.m'));
cp=ports(chartPath);
clock=add_block('simulink/Sources/Digital Clock',[model '/J2_Control_Clock'], ...
    'SampleTime',num2str(p.ControllerSampleTimeS,16),'Position',[2140 420 2205 444]);
clockPort=ports(clock);
connect(model,clockPort.Outport,cp.Inport(1));
signals={'Convert_arm_q2','Convert_arm_dq2','J2_Shoulder_TorqueLimit'};
for k=1:numel(signals)
    original=ports([model '/' signals{k}]);
    hold=add_block('simulink/Discrete/Zero-Order Hold',[model '/J2_Sample_' num2str(k)], ...
        'SampleTime',num2str(p.ControllerSampleTimeS,16),'Position',[2140 420+40*k 2205 444+40*k]);
    hp=ports(hold);
    connect(model,original.Outport,hp.Inport);
    connect(model,hp.Outport,cp.Inport(k+1));
end
variables={'j2DriveSetup','j2SpeedLut','j2PulloutLut'};
for k=1:numel(variables)
    block=add_block('simulink/Sources/Constant',[model '/' variables{k}], ...
        'Value',variables{k},'Position',[2130 546+36*k 2220 568+36*k]);
    hp=ports(block);
    connect(model,hp.Outport,cp.Inport(k+4));
end

converter=add_block(converterSource,[model '/J2_Combined_Source_Converter'], ...
    'Unit','N*m','Position',[2570 422 2645 449]);
cv=ports(converter);
connect(model,cp.Outport(1),cv.Inport(1));
connect(model,cv.RConn(1),sp.RConn(1));
toSim=libraryBlock('nesl_utility','PS-Simulink Converter',model,'J2_Actual_Joint_Torque',base+[150 68]);
set_param(toSim,'Unit','N*m');
out=ports(toSim);
connect(model,ip.LConn(1),out.LConn(1));
record(model,out.Outport(1),'j2_actual_joint_torque',692);
names={'j2_source_torque','j2_motor_torque','j2_motor_request','j2_motor_limit', ...
    'j2_brake_torque','j2_brake_engaged','j2_cap_active'};
for k=1:numel(names)
    record(model,cp.Outport(k),names{k},460+32*k);
end
set_param(model,'MaxStep','0.004');
save_system(model,modelFile);
close_system(model,0);
end

function path=libraryBlock(lib,title,model,name,point)
regex=['^' strrep(title,' ','\s+') '$'];
source=find_system(lib,'SearchDepth',4,'RegExp','on','Name',regex);
assert(isscalar(source),'Expected one %s in %s, found %d.',title,lib,numel(source));
path=[model '/' name];
add_block(source{1},path,'Position',[point point+[105 42]]);
end

function p=ports(block)
p=get_param(block,'PortHandles');
end

function connect(model,source,target)
add_line(model,source,target,'autorouting','on');
end

function record(model,source,label,row)
sink=add_block('simulink/Sinks/To Workspace',[model '/Log_' label], ...
    'VariableName',label,'SaveFormat','Timeseries','Position',[2685 row 2825 row+24]);
p=ports(sink);
connect(model,source,p.Inport(1));
end
