function [effort, motorTorque, limit, limited, motorRpm, shaftRadS, engaged] = system_braked_axis_drive( ...
    speed, demand, spec, rpm, fractions, enabled, scale, allowedDemand, ...
    time, actualAngle, actualSpeed, brakeRelease, brakeCfg)
% Sampled rotary motor envelope with normally-closed 24 V power-off holding brake.
% brakeCfg = [DelayS, MotorRatedNm, StiffnessNmPerRad, DampingNmPerRadS, FailSafeActive]
%#codegen
persistent motor inhibitTime latchedAngle brakeLatched releaseTime
outputPerMotorRad = spec(1);
gain = spec(2)/outputPerMotorRad;
shaftRadS = speed/outputPerMotorRad;
motorRpm = abs(shaftRadS)*60/(2*pi);
speedLimit = spec(3)*interp1(rpm, fractions, motorRpm, 'linear', 0);
limit = min(scale*speedLimit, spec(6)/gain)*double(enabled > 0.5);
scaled = speed/(sqrt(2)*spec(9));
friction = spec(10)*speed + spec(8)*tanh(speed/(spec(9)/10)) ...
    + sqrt(2*exp(1))*(spec(7)-spec(8))*scaled*exp(-scaled^2);
requested = (demand + friction)/gain;
if allowedDemand < 0.5
    requested = 0;
end
target = min(limit,max(-limit,requested));
limited = double(enabled > 0.5 && abs(requested-target) > 1e-8);
if isempty(motor)
    motor = target;
    inhibitTime = -1;
    latchedAngle = 0;
    brakeLatched = false;
    releaseTime = -1;
end
motor = target + (motor-target)*exp(-spec(4)/spec(5));
motor = min(limit,max(-limit,motor));
motorTorque = motor;

brake = 0;
engaged = 0;
if brakeCfg(5) > 0.5 && brakeRelease < 0.5
    releaseTime = -1;
    if inhibitTime < 0
        inhibitTime = time;
    end
    if time + 1e-10 >= inhibitTime + brakeCfg(1)
        if ~brakeLatched
            latchedAngle = actualAngle;
            brakeLatched = true;
        end
        brakeLimit = min(brakeCfg(2)*gain, spec(6));
        brake = min(brakeLimit, max(-brakeLimit, ...
            -brakeCfg(3)*(actualAngle-latchedAngle) - brakeCfg(4)*actualSpeed));
        engaged = 1;
    end
elseif brakeCfg(5) > 0.5 && brakeLatched
    inhibitTime = -1;
    if releaseTime < 0
        releaseTime = time;
    end
    if time + 1e-10 >= releaseTime + 0.016
        brakeLatched = false;
        releaseTime = -1;
    else
        brakeLimit = min(brakeCfg(2)*gain, spec(6));
        brake = min(brakeLimit, max(-brakeLimit, ...
            -brakeCfg(3)*(actualAngle-latchedAngle) - brakeCfg(4)*actualSpeed));
        engaged = 1;
    end
else
    inhibitTime = -1;
    releaseTime = -1;
    brakeLatched = false;
end
effort = min(spec(6), max(-spec(6), gain*motor + brake));
end
