function [source, motor, motorRequest, motorLimit, brake, engaged, capped, shaftRadS] = system_j2_drive( ...
    time, actualAngle, actualSpeed, outputRequest, setup, speedsRPM, pulloutNm, decodedSpeed, enabled, scale, brakeRelease)
% J2 powered envelope with normally-closed holding brake controlled by brakeRelease.
%#codegen
persistent motorState inhibitTime latchedAngle brakeLatched releaseTime
ratio = setup(1);
gain = ratio*setup(2)*setup(3);
beltCeiling = setup(4)*setup(3)*setup(5);
shaftRadS = decodedSpeed*ratio;
motorRPM = abs(shaftRadS)*60/(2*pi);
motorLimit = double(enabled>.5)*scale*min(setup(6), ...
    setup(7)*interp1(speedsRPM,pulloutNm,motorRPM,'linear',0));
staticScale = sqrt(2*exp(1))*(setup(16)-setup(17));
normalized = decodedSpeed/(sqrt(2)*setup(18));
friction = setup(19)*decodedSpeed + staticScale*normalized*exp(-normalized^2) ...
    + setup(17)*tanh(decodedSpeed/(setup(18)/10));
motorRequest = (outputRequest+friction)/gain;
limit = min(motorLimit,beltCeiling/gain);
target = min(limit,max(-limit,motorRequest));
capped = double(enabled>.5 && abs(motorRequest-target)>1e-7);
if isempty(motorState)
    motorState = target;
    inhibitTime = -1;
    latchedAngle = 0;
    brakeLatched = false;
    releaseTime = -1;
end
motorState = target+(motorState-target)*exp(-setup(8)/setup(9));
motorState = min(limit,max(-limit,motorState));
motor = motorState;
brake = 0;
engaged = 0;
if brakeRelease > 0.5
    inhibitTime = -1;
    if brakeLatched
        if releaseTime < 0
            releaseTime = time;
        end
        if time+1e-10 >= releaseTime+0.016
            brakeLatched = false;
            releaseTime = -1;
        else
            brakeLimit = min(setup(13)*gain,beltCeiling);
            brake = min(brakeLimit,max(-brakeLimit, ...
                -setup(14)*(actualAngle-latchedAngle)-setup(15)*actualSpeed));
            engaged = 1;
        end
    else
        releaseTime = -1;
    end
else
    releaseTime = -1;
    if inhibitTime < 0
        inhibitTime = time;
    end
    if time+1e-10 >= inhibitTime+setup(12)
        if ~brakeLatched
            latchedAngle = actualAngle;
            brakeLatched = true;
        end
        brakeLimit = min(setup(13)*gain,beltCeiling);
        brake = min(brakeLimit,max(-brakeLimit, ...
            -setup(14)*(actualAngle-latchedAngle)-setup(15)*actualSpeed));
        engaged = 1;
    end
end
source = min(beltCeiling,max(-beltCeiling,gain*motor+brake));
end
