function report = run_electrical_tests(modelFile)
% Verify the contact task, a supply sag, a commanded disable and an encoder dropout.
folder = fileparts(mfilename('fullpath'));
project = fileparts(folder);
if nargin<1, modelFile=fullfile(folder,'SixAxisPickPlace_Electrical.slx'); end
[~,model] = fileparts(modelFile);
load_system(modelFile);
stagesDir = fileparts(project);
addpath(fullfile(fileparts(stagesDir),'tools'));
rebind_model_meshes(model,fullfile(stagesDir,'SixAxisArm-J2-DriveSim','detail','group_mesh'));
ws = get_param(model,'ModelWorkspace');
plan = getVariable(ws,'pickPlacePlan');
settings = jsondecode(fileread(fullfile(project,'electrical-parameters.json')));
base = Simulink.SimulationInput(model);

fprintf('Normal 120 g replay with shared bus and decoded encoders\n');
nominal = trace(sim(base),plan,plan.Time);
main = nominalMetrics(nominal,plan,settings);
fprintf('Nominal bus %.3f V minimum, final XY error %.3f mm\n',main.MinimumBusV,main.FinalXYErrorMm);

fprintf('Common supply sag from 24 to 16 V followed by recovery\n');
time = (0:settings.SampleTimeS:.72)';
sag = setModelParameter(base,'StopTime','0.72');
sag = setVariable(sag,'elSupply',timeseries([24;24;16;16;24;24], ...
    [0;.16;.28;.48;.60;.72]),'Workspace',model);
sagged = trace(sim(sag),plan,time);

fprintf('Request J3 disabled, with the other six channels still enabled\n');
time = (0:settings.SampleTimeS:.58)';
single = setModelParameter(base,'StopTime','0.58');
requests = ones(3,7);
requests(2:3,3) = 0;
single = setVariable(single,'elEnableRequest',timeseries(requests,[0;.22;.58]),'Workspace',model);
disabled = trace(sim(single),plan,time);

fprintf('J5 encoder dropout and restoration with a latched channel inhibit\n');
fault = setModelParameter(base,'StopTime','0.58');
valid = ones(4,7);
valid(2,5) = 0;
fault = setVariable(fault,'elEncoderHealthy',timeseries(valid,[0;.22;.36;.58]),'Workspace',model);
lost = trace(sim(fault),plan,time);

report.ChannelOrder = settings.ChannelOrder;
report.Scope = 'Power and encoder fault tests occur before grasp; no whole-machine safety or restart qualification.';
report.Nominal = main;
report.SupplySag = sagMetrics(sagged,settings);
report.J3Disable = channelMetrics(disabled,3,.22);
report.J5EncoderDropout = channelMetrics(lost,5,.22);
report.J5EncoderDropout.EncoderLatchedAtEnd = lost.EncoderFault(end,5)>.5;
invalidWindow = lost.Decoded(lost.Time>=.224 & lost.Time<=.354,5);
report.J5EncoderDropout.EncoderHoldWhileInvalidDeg = rad2deg(max(invalidWindow)-min(invalidWindow));

folderOut = fullfile(project,'output');
if ~isfolder(folderOut), mkdir(folderOut); end
log = [traceTable(nominal,"Nominal"); traceTable(sagged,"SupplySag"); ...
    traceTable(disabled,"J3Disable"); traceTable(lost,"J5EncoderDropout")];
writetable(log,fullfile(folderOut,'electrical_trace.csv'));
file = fopen(fullfile(folderOut,'electrical_validation.json'),'w');
assert(file>0,'Cannot open the electrical results.');
cleanup = onCleanup(@() fclose(file)); %#ok<NASGU>
fprintf(file,'%s\n',jsonencode(report,'PrettyPrint',true));
disp(report.Nominal);
disp(report.SupplySag);
disp(report.J3Disable);
disp(report.J5EncoderDropout);

assert(main.CompletedPickPlace && main.AllChannelsEnabled && main.MinimumBusV>settings.FullTorqueVoltageV ...
    && all(main.MaximumJointTrackingErrorDeg<2), ...
    'The powered and encoder-closed nominal run did not meet the task gates.');
assert(main.EncoderFractionalTickError<1e-6 && main.PeakFeederCurrentA>.1 && main.FeederLawRmsErrorV<.005, ...
    'The nominal trace did not exercise quantized feedback and positive bus loading.');
sagReport = report.SupplySag;
assert(sagReport.MinimumBusV<settings.UndervoltageV && sagReport.RestoredBusVoltageV>22.5 ...
    && sagReport.AllSevenOffAfterTrip && sagReport.AllSevenOffAfterRecovery ...
    && sagReport.PeakMotorTorqueAfterTripNm<1e-6 && sagReport.LatchDelayMs>=6 ...
    && sagReport.LatchDelayMs<=14 && abs(sagReport.J2BrakeDelayMs-50)<=2.1, ...
    'Common undervoltage, restart inhibit, or J2 brake timing did not match the model.');
checkChannel(report.J3Disable);
checkChannel(report.J5EncoderDropout);
assert(report.J5EncoderDropout.EncoderLatchedAtEnd && ...
    report.J5EncoderDropout.EncoderHoldWhileInvalidDeg<1e-7, ...
    'Encoder invalidation neither froze the decoder nor latched the drive disabled.');
fprintf('Electrical integration validation passed all four scenarios.\n');
end

function a = trace(out,plan,t)
assert(out.tout(end)>=t(end)-1e-8,'Simulation ended before the scenario completed.');
a.Time=t;
a.Bus=readSignal(out.el_bus_V,t);
a.Feeder=readSignal(out.el_supply_A,t);
a.Load=readSignal(out.el_load_A,t);
a.EnableMask=readSignal(out.el_driver_enable,t,'previous');
a.EncoderFault=readSignal(out.el_encoder_fault,t,'previous');
a.Undervoltage=readSignal(out.el_uvlo,t,'previous');
a.Brake=readSignal(out.j2_brake_engaged,t,'previous');
a.Derate=readSignal(out.el_derate,t);
a.Actual=zeros(numel(t),7);
a.Decoded=a.Actual;
a.Torque=a.Actual;
for j=1:7
    a.Decoded(:,j)=readSignal(out.get(['el_encoder_position_' num2str(j)]),t,'previous');
    if j<=6
        a.Actual(:,j)=readSignal(out.get(['arm_q' num2str(j)]),t);
    end
    if j==2
        torque=out.j2_motor_torque;
    elseif j==7
        torque=out.fd_Grip_motorTorque;
    else
        torque=out.get(['fd_J' num2str(j) '_motorTorque']);
    end
    a.Torque(:,j)=readSignal(torque,t);
end
a.Actual(:,7)=readSignal(out.el_grip_actual_m,t);
a.Cube=plan.Pick+[readSignal(out.cube_dx,t) readSignal(out.cube_dy,t) readSignal(out.cube_dz,t)];
a.Contact=[sum(readSignal(out.jaw_normal_1,t),2) sum(readSignal(out.jaw_normal_2,t),2) ...
    sum(readSignal(out.table_normal,t),2)];
assert(all(isfinite([a.Bus a.Load a.Feeder a.Actual a.Decoded a.Torque a.Cube a.Contact]),'all'), ...
    'Nonfinite electrical or physical trace.');
end

function m = nominalMetrics(a,p,s)
carry=a.Time>=p.TransferWindow(1)+.15 & a.Time<=p.TransferWindow(2)-.15;
rest=a.Time>=p.StopTime-.25;
endpoint=median(a.Cube(rest,:),1);
m.PeakLiftMm=1000*max(a.Cube(:,3)-p.Pick(3));
m.MinimumCarryLiftMm=1000*(min(a.Cube(carry,3))-p.Pick(3));
m.TransferMm=1000*norm(endpoint(1:2)-p.Pick(1:2));
m.FinalXYErrorMm=1000*norm(endpoint(1:2)-p.Place(1:2));
m.MinimumCarryContactEachN=min(a.Contact(carry,1:2),[],1);
m.FinalTableForceN=median(a.Contact(rest,3));
m.MaximumJointTrackingErrorDeg=max(abs(rad2deg(a.Actual(:,1:6)-p.Angles)),[],1);
m.MinimumBusV=min(a.Bus);
m.PeakFeederCurrentA=max(a.Feeder);
m.PeakDriverLoadCurrentA=max(a.Load);
m.BusEnergyJ=trapz(a.Time,a.Bus.*a.Feeder);
m.FeederLawRmsErrorV=sqrt(mean((s.NominalSupplyV-a.Bus-s.SourceAndFeederOhm*a.Feeder).^2));
m.AllChannelsEnabled=all(a.EnableMask>.5,'all') && ~any(a.EncoderFault>.5,'all');
step=[2*pi./2.^reshape(s.EncoderBits(1:6),1,[]) (0.5*s.GripperScrewLeadM)/2^s.EncoderBits(7)];
ticks=a.Decoded./step;
m.EncoderFractionalTickError=max(abs(ticks-round(ticks)),[],'all');
m.GripperPeakScrewTravelMm=1000*max(a.Actual(:,7));
m.CompletedPickPlace=m.MinimumCarryLiftMm>75 && m.TransferMm>75 && m.FinalXYErrorMm<12 ...
    && all(m.MinimumCarryContactEachN>2) && max(a.Contact(carry,3))<.1 ...
    && abs(endpoint(3)-p.Place(3))<.002 && abs(m.FinalTableForceN-p.CubeMass*9.81)<.25 ...
    && max(a.Contact(rest,1:2),[],'all')<.05;
end

function m = sagMetrics(a,s)
under=find(a.Bus<s.UndervoltageV,1);
trip=find(a.Undervoltage>.5,1);
brake=find(a.Brake>.5,1);
assert(~isempty(under) && ~isempty(trip) && ~isempty(brake),'No undervoltage or brake transition.');
m.MinimumBusV=min(a.Bus);
m.RestoredBusVoltageV=a.Bus(end);
m.ThresholdCrossS=a.Time(under);
m.TripTimeS=a.Time(trip);
m.LatchDelayMs=1000*(a.Time(trip)-a.Time(under));
m.J2BrakeDelayMs=1000*(a.Time(brake)-a.Time(trip));
m.AllSevenOffAfterTrip=all(a.EnableMask(trip:end,:)<.5,'all');
m.AllSevenOffAfterRecovery=all(a.EnableMask(end,:)<.5) && a.Undervoltage(end)>.5;
m.PeakMotorTorqueAfterTripNm=max(abs(a.Torque(trip+2:end,:)),[],'all');
end

function m = channelMetrics(a,channel,commandAt)
active=find(a.Time>=commandAt & a.EnableMask(:,channel)<.5,1);
assert(~isempty(active),'Channel %d did not turn off.',channel);
notThis=setdiff(1:7,channel);
m.Channel=channel;
m.DisabledAtS=a.Time(active);
m.IsolatedShutdown=all(a.EnableMask(active:end,notThis)>.5,'all');
m.DisabledAtEnd=a.EnableMask(end,channel)<.5;
m.PeakTorqueAfterDisableNm=max(abs(a.Torque(active+2:end,channel)));
m.MinimumBusV=min(a.Bus);
m.CommonBusFault=any(a.Undervoltage>.5);
end

function checkChannel(m)
assert(m.IsolatedShutdown && m.DisabledAtEnd && m.PeakTorqueAfterDisableNm<1e-6 ...
    && ~m.CommonBusFault,'The independent channel shutdown did not work.');
end

function T = traceTable(a,scenario)
T=table(repmat(scenario,numel(a.Time),1),a.Time,a.Bus,a.Feeder,a.Load,a.Derate,a.Undervoltage, ...
    a.Brake,a.Cube(:,3),a.Actual(:,7),a.Decoded(:,7), ...
    'VariableNames',{'Scenario','Time_s','Bus_V','Feeder_A','DriveLoad_A','TorqueDerate','UndervoltageLatched', ...
    'J2BrakeEngaged','CubeZ_m','ScrewActual_m','ScrewEncoder_m'});
for j=1:7
    suffix=num2str(j);
    T.(['Enable' suffix])=a.EnableMask(:,j);
    T.(['MotorNm' suffix])=a.Torque(:,j);
    T.(['EncoderFault' suffix])=a.EncoderFault(:,j);
    if j<=6
        T.(['Encoder_deg' suffix])=rad2deg(a.Decoded(:,j));
    end
end
end

function y = readSignal(sig,t,method)
if nargin<3, method='linear'; end
[native,rows]=unique(sig.Time(:),'last');
values=sig.Data;
if ~sig.IsTimeFirst, values=permute(values,[ndims(values),1:ndims(values)-1]); end
values=reshape(values,numel(sig.Time),[]);
if strcmp(method,'previous')
    t=min(native(end),max(native(1),t+1e-9));
end
y=interp1(native,values(rows,:),t,method,'extrap');
end
