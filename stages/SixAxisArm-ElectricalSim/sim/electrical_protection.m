function [enabled, derate, undervoltage, encoderLatched] = electrical_protection(voltage, requests, healthy, config)
% Fault latches require an explicit new simulation/startup sequence to reset.
%#codegen
persistent lowCount busFault encoderFault
if isempty(lowCount)
    lowCount = 0;
    busFault = false;
    encoderFault = false(7,1);
end
if voltage < config(1)
    lowCount = min(lowCount+1,config(2));
else
    lowCount = 0;
end
busFault = busFault || lowCount>=config(2);
encoderFault = encoderFault | healthy(:)<.5;
enabled = double(requests(:)>.5 & ~encoderFault & ~busFault);
derate = min(1,max(0,(voltage-config(1))/(config(3)-config(1))));
undervoltage = double(busFault);
encoderLatched = double(encoderFault);
end
