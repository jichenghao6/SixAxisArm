function [state, homeClock, taskClock, taskReference, gripAllowed, disconnect, ...
    resetAccepted, fault, homed, rejectedCycle, releaseActive, ...
    clearElectrical, refMode, qStart, qGoal, splineS, splineDur, heldForFF] = workcell_sequence( ...
    command, actual, speed, contact1, contact2, tableContact, enabled, uvlo, voltage, ...
    home, cfg, marks, brownout, encHealthy, brakeRelease, taskT, taskQ, recCfg)
% Supervised task sequencer with online electrical fault recovery (pre-torque before brake release)
% and non-home safe reset state machine (safe place-down when loaded, smooth return home).
%#codegen
persistent phase h t useTask fullGrip readyCode failure cut prev dwell timeout lost
persistent rMode rStart rGoal rS rDur rFF clearElecActive
if isempty(phase)
    phase = 0; h = 0; t = 0; useTask = false; fullGrip = false; readyCode = false;
    failure = 0; cut = false; prev = false(5,1); dwell = 0; timeout = 0; lost = 0;
    rMode = 0; rStart = zeros(6,1); rGoal = zeros(6,1); rS = 0; rDur = 0; rFF = 0;
    clearElecActive = false;
end
dt = cfg(1);
keys = command(:) > 0.5;
rise = keys & ~prev;
prev = keys;
if ~keys(5)
    cut = false;
end

inputsFinite = all(isfinite([actual(:); speed(:); contact1(:); contact2(:); tableContact(:); voltage]));
on = all(enabled(:) > 0.5);
encOK = all(encHealthy(:) > 0.5);
powerOK = inputsFinite && on && voltage >= cfg(13) && uvlo < 0.5 && brownout < 0.5 && encOK;
hand1 = sum(abs(contact1(:)));
hand2 = sum(abs(contact2(:)));
table = sum(abs(tableContact(:)));
partHeld = min(hand1, hand2) >= cfg(7);
partReleased = max(hand1, hand2) <= cfg(8) && table >= cfg(9);
stationary = inputsFinite && all(abs(actual(:) - home(:)) <= cfg(3)) && all(abs(speed(:)) <= cfg(4));

resetAccepted = 0;
rejectedCycle = double(rise(2) && (phase ~= 20 || ~powerOK || keys(3)));

% Faults: allow phase 210 (Recover_PreTorque) to wait for DriverProtection unlatching before checking "on".
if ~inputsFinite
    if phase ~= 200
        failure = 4;
        phase = 200;
        readyCode = false;
        clearElecActive = false;
        rMode = 2;
        if all(isfinite(actual(:)))
            rStart = actual(:);
            rGoal = actual(:);
        else
            rStart = zeros(6, 1);
            rGoal = zeros(6, 1);
        end
        rS = 0; rDur = 0;
    end
elseif phase ~= 200 && phase ~= 210 && (~on || brownout > 0.5 || ~encOK)
    failure = 4;
    phase = 200;
    readyCode = false;
    clearElecActive = false;
    rMode = 2; rStart = actual(:); rGoal = actual(:); rS = 0; rDur = 0;
elseif phase ~= 200 && keys(3)
    failure = 1;
    phase = 200;
    readyCode = false;
    clearElecActive = false;
    rMode = 2; rStart = actual(:); rGoal = actual(:); rS = 0; rDur = 0;
elseif phase == 0
    rMode = 0; rFF = 0; clearElecActive = false;
    if rise(1) && powerOK
        phase = 10;
        dwell = 0; timeout = 0;
    end
elseif phase == 10
    rMode = 0; rFF = 0;
    h = min(cfg(2), h + dt);
    timeout = timeout + dt;
    if h >= cfg(2) && stationary
        dwell = dwell + dt;
    else
        dwell = 0;
    end
    if dwell >= cfg(5)
        phase = 20;
        readyCode = true;
    elseif timeout >= cfg(6)
        phase = 200;
        failure = 6;
        rMode = 2; rStart = actual(:); rGoal = actual(:); rS = 0; rDur = 0;
    end
elseif phase == 20
    rMode = 0; rFF = 0;
    if rise(2) && powerOK
        phase = 30;
        useTask = true;
        rMode = 1;
        t = 0;
        dwell = 0; timeout = 0;
    end
elseif phase == 30
    rMode = 1; rFF = 0;
    t = min(marks(1), t + dt);
    if t >= marks(1)
        phase = 40;
        fullGrip = true;
    end
elseif phase == 40
    rMode = 1; rFF = 0;
    t = min(marks(2), t + dt);
    if partHeld
        dwell = dwell + dt;
    else
        dwell = 0;
    end
    if t >= marks(2)
        timeout = timeout + dt;
        if dwell >= cfg(5)
            phase = 50;
            dwell = 0; timeout = 0; lost = 0;
        elseif timeout >= cfg(10)
            phase = 200;
            failure = 2;
            readyCode = false;
            % With a supported and ungrasped workpiece, reopen the jaws.
            fullGrip = ~partReleased;
            rMode = 2; rStart = actual(:); rGoal = actual(:); rS = 0; rDur = 0;
        end
    end
elseif phase >= 50 && phase <= 70
    rMode = 1; rFF = double(partHeld);
    if partHeld, lost = 0; else, lost = lost + dt; end
    if lost >= cfg(11)
        phase = 200;
        failure = 3;
        readyCode = false;
        rMode = 2; rStart = actual(:); rGoal = actual(:); rS = 0; rDur = 0;
    elseif phase == 50
        t = min(marks(3), t + dt);
        if t >= marks(3), phase = 60; end
    elseif phase == 60
        t = min(marks(4), t + dt);
        if keys(5) && t >= cfg(12), cut = true; end
        if t >= marks(4), phase = 70; end
    else
        t = min(marks(5), t + dt);
        if t >= marks(5)
            phase = 80;
            dwell = 0; timeout = 0;
        end
    end
elseif phase == 80
    rMode = 1; rFF = 0;
    t = min(marks(6), t + dt);
    if partReleased, dwell = dwell + dt; else, dwell = 0; end
    if t >= marks(6)
        timeout = timeout + dt;
        if dwell >= cfg(5)
            phase = 90;
        elseif timeout >= cfg(10)
            phase = 200;
            failure = 5;
            readyCode = false;
            rMode = 2; rStart = actual(:); rGoal = actual(:); rS = 0; rDur = 0;
        end
    end
elseif phase == 90
    rMode = 1; rFF = 0;
    t = min(marks(7), t + dt);
    if t >= marks(7), phase = 100; end
elseif phase == 100
    rMode = 1; rFF = 0;
elseif phase == 200
    % Latched fault / stop state: freeze motion references until a valid Reset arrives.
    if rMode ~= 2 || rDur > 0
        rMode = 2;
        if all(isfinite(actual(:)))
            rStart = actual(:);
            rGoal = actual(:);
        else
            rStart = zeros(6, 1);
            rGoal = zeros(6, 1);
        end
        rS = 0; rDur = 0;
    end
    rFF = double(partHeld);

    if rise(4) && ~any(keys(1:3)) && inputsFinite
        busHealthyForRecovery = voltage >= recCfg(5) && encOK;
        needsElectricalClear = ~on || uvlo > 0.5 || brownout > 0.5 || failure == 4 || brakeRelease < 0.5;
        if failure == 1 && powerOK && stationary && partReleased && brakeRelease > 0.5
            % Case 1: Already at home and unloaded after process stop -> immediate reset
            phase = 0;
            failure = 0;
            readyCode = false;
            useTask = false;
            fullGrip = false;
            h = cfg(2);
            t = 0;
            rMode = 0; rFF = 0;
            resetAccepted = 1;
        elseif busHealthyForRecovery
            % Interlock satisfied: accept Reset and begin online safe recovery
            resetAccepted = 1;
            readyCode = false;
            dwell = 0; timeout = 0; lost = 0;
            if needsElectricalClear
                % Case 2: Re-energize servos FIRST while J2-J5 brakes remain clamped (Pre-Torque)
                clearElecActive = true;
                rMode = 2;
                rStart = actual(:);
                rGoal = actual(:);
                rS = 0; rDur = 0;
                fullGrip = partHeld;
                rFF = double(partHeld);
                phase = 210;
            elseif partHeld && useTask && t >= marks(2) && t < marks(5)
                % Case 3: Drives already healthy & payload held in air -> blend back to task & place down
                rMode = 2;
                rStart = actual(:);
                qTarget = zeros(6,1);
                for k = 1:6
                    qTarget(k) = interp1(taskT, taskQ(:,k), t, 'linear');
                end
                rGoal = qTarget;
                rS = 0; rDur = recCfg(2);
                fullGrip = true;
                rFF = 1;
                phase = 215;
            else
                % Case 4: Drives already healthy, unloaded & non-home (e.g. MissedGrip) -> return home
                rMode = 2;
                rStart = actual(:);
                rGoal = home(:);
                rS = 0; rDur = recCfg(4);
                fullGrip = false;
                rFF = 0;
                timeout = 0;
                phase = 240;
            end
        end
    end
elseif phase == 210
    % Pre-torque phase: servos re-enable and hold gravity torque BEFORE DriverProtection releases J2-J5 brakes.
    timeout = timeout + dt;
    if ~encOK || voltage < recCfg(5) - 1.5
        clearElecActive = false;
        failure = 4;
        phase = 200;
        rMode = 2; rStart = actual(:); rGoal = actual(:); rS = 0; rDur = 0;
    else
        if on && uvlo < 0.5 && brownout < 0.5 && brakeRelease > 0.5
            clearElecActive = false;
            dwell = dwell + dt;
        else
            dwell = 0;
        end
        if dwell >= recCfg(1)
            dwell = 0; timeout = 0; lost = 0;
            if partHeld && useTask && t >= marks(2) && t < marks(5)
                rMode = 2;
                rStart = actual(:);
                qTarget = zeros(6,1);
                for k = 1:6
                    qTarget(k) = interp1(taskT, taskQ(:,k), t, 'linear');
                end
                rGoal = qTarget;
                rS = 0; rDur = recCfg(2);
                fullGrip = true;
                rFF = 1;
                phase = 215;
            elseif stationary && partReleased
                phase = 0;
                failure = 0;
                useTask = false;
                fullGrip = false;
                h = cfg(2);
                t = 0;
                rMode = 0; rFF = 0;
            else
                rMode = 2;
                rStart = actual(:);
                rGoal = home(:);
                rS = 0; rDur = recCfg(4);
                fullGrip = false;
                rFF = 0;
                timeout = 0;
                phase = 240;
            end
        elseif timeout >= 0.60
            % Failed to clear electrical latch within 600 ms (e.g. bus bounce): return to fault latch
            clearElecActive = false;
            failure = 4;
            phase = 200;
            rMode = 2; rStart = actual(:); rGoal = actual(:); rS = 0; rDur = 0;
        end
    end
elseif phase == 215
    % Smoothly blend from held brake pose back onto frozen task path at t.
    rMode = 2; rFF = 1;
    if rDur > 1e-6
        rS = min(1, rS + dt / rDur);
    else
        rS = 1;
    end
    if ~partHeld, lost = lost + dt; else, lost = 0; end
    if lost >= max(cfg(11), 0.04)
        failure = 3;
        phase = 200;
        rMode = 2; rStart = actual(:); rGoal = actual(:); rS = 0; rDur = 0;
    elseif rS >= 1
        rMode = 3;
        rFF = 1;
        lost = 0;
        phase = 220;
    end
elseif phase == 220
    % Safe place-down at reduced speed to ReleaseWindow start (marks(5)).
    rMode = 3; rFF = 1;
    if ~partHeld, lost = lost + dt; else, lost = 0; end
    if lost >= max(cfg(11), 0.04)
        failure = 3;
        phase = 200;
        rMode = 2; rStart = actual(:); rGoal = actual(:); rS = 0; rDur = 0;
    else
        t = min(marks(5), t + recCfg(3) * dt);
        if t >= marks(5)
            phase = 230;
            dwell = 0; timeout = 0;
        end
    end
elseif phase == 230
    % Safe release on table: actively back off self-locking lead screw and confirm table support.
    rMode = 3; rFF = 0;
    fullGrip = false;
    t = min(marks(6), t + recCfg(3) * dt);
    if partReleased, dwell = dwell + dt; else, dwell = 0; end
    if t >= marks(6)
        timeout = timeout + dt;
        if dwell >= cfg(5)
            phase = 235;
        elseif timeout >= cfg(10)
            failure = 5;
            phase = 200;
            rMode = 2; rStart = actual(:); rGoal = actual(:); rS = 0; rDur = 0;
        end
    end
elseif phase == 235
    % Safe lift clear of cube before joint-space return to Home.
    rMode = 3; rFF = 0;
    t = min(marks(7), t + recCfg(3) * dt);
    if t >= marks(7)
        rMode = 2;
        rStart = actual(:);
        rGoal = home(:);
        rS = 0; rDur = recCfg(4);
        dwell = 0;
        timeout = 0;
        phase = 240;
    end
elseif phase == 240
    % Smooth non-home joint-space return spline back to Home with timeout guard.
    rMode = 2; rFF = 0;
    fullGrip = false;
    if rDur > 1e-6
        rS = min(1, rS + dt / rDur);
    else
        rS = 1;
    end
    timeout = timeout + dt;
    if rS >= 1 && stationary
        dwell = dwell + dt;
    else
        dwell = 0;
    end
    if dwell >= cfg(5)
        phase = 0;
        failure = 0;
        readyCode = false;
        useTask = false;
        fullGrip = false;
        h = cfg(2);
        t = 0;
        rMode = 0; rS = 0; rDur = 0; rFF = 0;
        timeout = 0;
    elseif timeout >= cfg(6)
        phase = 200;
        failure = 6;
        readyCode = false;
        rMode = 2; rStart = actual(:); rGoal = actual(:); rS = 0; rDur = 0;
    end
end

state = phase;
homeClock = h;
taskClock = t;
taskReference = double(useTask);
gripAllowed = double(fullGrip);
disconnect = double(cut);
fault = failure;
homed = double(readyCode);
releaseActive = double( ...
    phase == 80 || phase == 90 || phase == 100 || ...
    phase == 230 || phase == 235 || phase == 240 || ...
    (phase == 200 && failure == 2 && ~fullGrip) || ...
    (phase == 210 && ~fullGrip && useTask));
clearElectrical = double(clearElecActive);
refMode = rMode;
qStart = rStart;
qGoal = rGoal;
splineS = rS;
splineDur = rDur;
heldForFF = rFF;
end
