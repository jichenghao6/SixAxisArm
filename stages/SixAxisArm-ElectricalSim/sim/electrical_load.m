function [current, drivePower] = electrical_load(voltage, torque, speed, enabled, kt, resistance, config)
% DC input demand from estimated copper loss, positive shaft power and driver overhead.
%#codegen
drivePower = enabled(:).*((torque(:)./kt(:)).^2.*resistance(:) ...
    + max(0,torque(:).*speed(:))/config(1) + config(2));
power = sum(drivePower) + config(3) + config(4)*enabled(2);
current = power/max(voltage,config(5));
end
