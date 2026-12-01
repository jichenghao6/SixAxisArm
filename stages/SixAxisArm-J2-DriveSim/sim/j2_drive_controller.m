function [source, motor, motorRequest, motorLimit, brake, engaged, capped] = j2_drive_controller(...
    time, angle, speed, outputRequest, setup, speedsRPM, pulloutNm)
% A sampled torque envelope with a first-order current response and a delayed, finite brake.
%#codegen
persistent motorState latchedAngle brakeLatched
ratio=setup(1);
gain=ratio*setup(2)*setup(3);
beltCeiling=setup(4)*setup(3)*setup(5);
motorRPM=abs(speed)*ratio*60/(2*pi);
motorLimit=min(setup(6), setup(7)*interp1(speedsRPM,pulloutNm,motorRPM,'linear',0));
staticScale=sqrt(2*exp(1))*(setup(16)-setup(17));
normalized=speed/(sqrt(2)*setup(18));
friction=setup(19)*speed + staticScale*normalized*exp(-normalized^2) ...
    + setup(17)*tanh(speed/(setup(18)/10));
motorRequest=(outputRequest+friction)/gain;
if time<setup(10)
    target=max(-min(motorLimit,beltCeiling/gain),min(motorRequest,min(motorLimit,beltCeiling/gain)));
    capped=double(abs(motorRequest-target)>1e-7);
else
    motorRequest=0;
    target=0;
    capped=0;
end
if isempty(motorState)
    motorState=target;
    latchedAngle=0;
    brakeLatched=false;
end
motorState=target+(motorState-target)*exp(-setup(8)/setup(9));
motor=motorState;
brake=0;
engaged=0;
if setup(11)>0.5 && time+1e-10>=setup(20)+setup(12)
    if ~brakeLatched
        latchedAngle=angle;
        brakeLatched=true;
    end
    limit=min(setup(13)*gain,beltCeiling);
    brake=max(-limit,min(limit,-setup(14)*(angle-latchedAngle)-setup(15)*speed));
    engaged=1;
end
source=max(-beltCeiling,min(beltCeiling,gain*motor+brake));
end
