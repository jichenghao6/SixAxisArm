function [enabled, derate, undervoltage, encoderLatched, brakeRelease, brownout] = system_protection( ...
    voltage, requests, healthy, config, faultReset, estop)
% Early brownout detection, fault latching, E-stop Category-1 STO,
% encoder-fault brake-before-disable, and online bumpless pre-torque recovery.
% config = [UndervoltageV, UndervoltageSamples, FullTorqueVoltageV,
%           BrownoutBrakeV, BrownoutSamples, BrakeHoldOffS, SampleTimeS, FailSafeMode,
%           RecoveryBusV, RecoverySamples, PreTorqueHoldS]
%#codegen
persistent lowCount brownoutCount goodBusCount busFault brownoutLatched holdTimer reenergizing preTorqueTimer encoderFault
persistent encHoldLatched encHoldTimer encCutoff estopLatched estopHoldTimer estopCutoff
if isempty(lowCount)
    lowCount = 0;
    brownoutCount = 0;
    goodBusCount = 0;
    busFault = false;
    brownoutLatched = false;
    holdTimer = 0;
    reenergizing = false;
    preTorqueTimer = 0;
    encoderFault = false(7,1);
    encHoldLatched = false;
    encHoldTimer = 0;
    encCutoff = false;
    estopLatched = false;
    estopHoldTimer = 0;
    estopCutoff = false;
end
failSafe = config(8) > 0.5;
dt = config(7);
vValid = isfinite(voltage);
if ~vValid
    vEff = 0;
else
    vEff = voltage;
end

if ~vValid
    lowCount = config(2);
    goodBusCount = 0;
    brownoutCount = config(5);
    brownoutLatched = failSafe;
    busFault = true;
    reenergizing = false;
    preTorqueTimer = 0;
else
    if vEff < config(1)
        lowCount = min(lowCount + 1, config(2));
    else
        lowCount = 0;
    end

    if failSafe
        if vEff >= config(9)
            goodBusCount = min(goodBusCount + 1, config(10));
        else
            goodBusCount = 0;
        end

        if vEff < config(4)
            brownoutCount = min(brownoutCount + 1, config(5));
        else
            brownoutCount = 0;
        end

        if ~brownoutLatched && brownoutCount >= config(5)
            brownoutLatched = true;
            holdTimer = 0;
        elseif brownoutLatched
            holdTimer = holdTimer + dt;
        end
        busFault = busFault || (lowCount >= config(2)) || (brownoutLatched && holdTimer + 1e-10 >= config(6));
    else
        brownoutLatched = false;
        holdTimer = 0;
        goodBusCount = 0;
        reenergizing = false;
        preTorqueTimer = 0;
        busFault = busFault || (lowCount >= config(2));
    end
end

encoderFault = encoderFault | healthy(:) < 0.5;

if failSafe
    if any(encoderFault)
        if ~encHoldLatched
            encHoldLatched = true;
            encHoldTimer = 0;
        else
            encHoldTimer = encHoldTimer + dt;
        end
        encCutoff = encCutoff || (encHoldTimer + 1e-10 >= config(6));
    else
        encHoldLatched = false;
        encHoldTimer = 0;
        encCutoff = false;
    end

    if ~estopLatched && estop > 0.5
        estopLatched = true;
        estopHoldTimer = 0;
    elseif estopLatched
        estopHoldTimer = estopHoldTimer + dt;
    end
    estopCutoff = estopCutoff || (estopLatched && estopHoldTimer + 1e-10 >= config(6));
else
    encHoldLatched = false;
    encHoldTimer = 0;
    encCutoff = false;
    estopLatched = false;
    estopHoldTimer = 0;
    estopCutoff = false;
end

justReenergized = false;
if failSafe && faultReset > 0.5 && (busFault || brownoutLatched || any(encoderFault) || estopLatched)
    if vValid && goodBusCount >= config(10) && all(healthy(:) > 0.5) && all(requests(:) > 0.5) && ~(estop > 0.5)
        busFault = false;
        brownoutLatched = false;
        brownoutCount = 0;
        lowCount = 0;
        holdTimer = 0;
        encoderFault = false(7,1);
        encHoldLatched = false;
        encHoldTimer = 0;
        encCutoff = false;
        estopLatched = false;
        estopHoldTimer = 0;
        estopCutoff = false;
        reenergizing = true;
        preTorqueTimer = 0;
        justReenergized = true;
    end
end

if failSafe && reenergizing && ~justReenergized
    if brownoutLatched || busFault || any(encoderFault) || estopLatched || ~all(requests(:) > 0.5)
        reenergizing = false;
        preTorqueTimer = 0;
    else
        preTorqueTimer = preTorqueTimer + dt;
        if preTorqueTimer + 1e-10 >= config(11)
            reenergizing = false;
        end
    end
end

enabled = double(requests(:) > 0.5 & ~encoderFault & ~busFault & ~encCutoff & ~estopCutoff);
derate = double(vValid) * min(1, max(0, (vEff - config(1)) / max(config(3) - config(1), 1e-6)));
undervoltage = double(busFault);
encoderLatched = double(encoderFault);

if failSafe
    brakeRelease = double(~brownoutLatched && ~busFault && ~any(encoderFault) && ~estopLatched && ~reenergizing && all(requests(:) > 0.5));
else
    brakeRelease = double(enabled(2) > 0.5);
end
brownout = double(brownoutLatched);
end
