function [effort, motorTorque, limit, limited, motorRpm, shaftRadS] = electrical_drive_envelope( ...
    speed, demand, spec, rpm, fractions, enabled, scale, allowedDemand)
% Sampled equivalent motor and gear/lead-screw effort with electrical inhibition.
%#codegen
persistent motor
outputPerMotorRad = spec(1);
gain = spec(2)/outputPerMotorRad;
shaftRadS = speed/outputPerMotorRad;
motorRpm = abs(shaftRadS)*60/(2*pi);
speedLimit = spec(3)*interp1(rpm, fractions, motorRpm, 'linear', 0);
limit = min(scale*speedLimit, spec(6)/gain)*double(enabled>.5);
scaled = speed/(sqrt(2)*spec(9));
friction = spec(10)*speed + spec(8)*tanh(speed/(spec(9)/10)) ...
    + sqrt(2*exp(1))*(spec(7)-spec(8))*scaled*exp(-scaled^2);
kv = 0;
if enabled > 0.5 && numel(spec) >= 11 && spec(11) > 0
    kv = spec(11);
end
if allowedDemand < 0.5
    effDemand = 0;
elseif demand > 0
    effDemand = max(0, demand - kv*speed);
elseif demand < 0
    effDemand = min(0, demand - kv*speed);
else
    effDemand = 0;
end
requested = (effDemand + friction)/gain;
target = min(limit,max(-limit,requested));
limited = double(enabled>.5 && abs(requested-target)>1e-8);
if isempty(motor)
    motor = target;
end
motor = target + (motor-target)*exp(-spec(4)/spec(5));
motor = min(limit,max(-limit,motor));
motorTorque = motor;
effort = min(spec(6), max(-spec(6), gain*motor));
end
