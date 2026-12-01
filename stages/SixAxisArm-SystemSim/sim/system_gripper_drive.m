function [effort, motorTorque, limit, limited, motorRpm, shaftRadS, lockForce] = system_gripper_drive( ...
    speed, demand, spec, rpm, fractions, enabled, scale, allowedDemand, actualPos, actualVel, lockCfg)
% Sampled gripper screw motor envelope with algebraic-loop-free unidirectional self-lock.
% lockCfg = [HoldForceN, StiffnessNPerM, DampingNsPerM, OpenStopPosM, FailSafeActive]
%#codegen
persistent motor lockLatched lockedPos prevMotorForce
outputPerMotorRad = spec(1);
gain = spec(2)/outputPerMotorRad;
shaftRadS = speed/outputPerMotorRad;
motorRpm = abs(shaftRadS)*60/(2*pi);
speedLimit = spec(3)*interp1(rpm, fractions, motorRpm, 'linear', 0);
limit = min(scale*speedLimit, spec(6)/gain)*double(enabled > 0.5);
scaled = speed/(sqrt(2)*spec(9));
friction = spec(10)*speed + spec(8)*tanh(speed/(spec(9)/10)) ...
    + sqrt(2*exp(1))*(spec(7)-spec(8))*scaled*exp(-scaled^2);
kv = 0;
if enabled > 0.5 && numel(spec) >= 11 && spec(11) > 0
    kv = spec(11);
end
activeOpen = (enabled > 0.5) && (demand < -0.5) && (actualPos > lockCfg(4));
if demand > 0
    if allowedDemand < 0.5
        requested = 0;
    else
        effDemand = max(0, demand - kv*speed);
        requested = (effDemand + friction)/gain;
    end
elseif demand < 0
    if ~activeOpen
        requested = 0;
    else
        effDemand = min(0, demand - kv*speed);
        requested = (effDemand + friction)/gain;
    end
else
    requested = 0;
end
target = min(limit,max(-limit,requested));
limited = double(enabled > 0.5 && abs(requested-target) > 1e-8);
if isempty(motor)
    motor = target;
    lockLatched = false;
    lockedPos = 0;
    prevMotorForce = 0;
end
prevForce = prevMotorForce;
motor = target + (motor-target)*exp(-spec(4)/spec(5));
motor = min(limit,max(-limit,motor));
motorTorque = motor;
if enabled > 0.5
    prevMotorForce = max(0, gain*motor);
end

if lockCfg(5) > 0.5 && ~activeOpen
    if enabled < 0.5
        if ~lockLatched
            preload = min(lockCfg(1), max(0, prevForce));
            lockedPos = actualPos + preload / max(lockCfg(2), 1.0);
            lockLatched = true;
        end
        backSlip = max(0, lockedPos - actualPos);
        backVel = min(0, actualVel);
        rawLock = min(lockCfg(1), max(0, lockCfg(2)*backSlip - lockCfg(3)*backVel));
        lockForce = max(0, rawLock - max(0, gain*motor));
    elseif lockLatched
        backSlip = max(0, lockedPos - actualPos);
        backVel = min(0, actualVel);
        rawLock = min(lockCfg(1), max(0, lockCfg(2)*backSlip - lockCfg(3)*backVel));
        lockForce = max(0, rawLock - max(0, gain*motor));
        if gain*motor >= rawLock - 0.1 || demand <= 0
            lockLatched = false;
            lockedPos = actualPos;
            lockForce = 0;
        end
    else
        lockedPos = actualPos;
        lockForce = 0;
    end
else
    lockLatched = false;
    lockedPos = actualPos;
    lockForce = 0;
end
effort = min(spec(6), max(-spec(6), gain*motor + lockForce));
end
