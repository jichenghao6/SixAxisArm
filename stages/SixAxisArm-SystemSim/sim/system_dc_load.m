function [current, drivePower] = system_dc_load( ...
    voltage, torque, speed, enabled, kt, resistance, config, brakeRelease, brakeCoilW)
% DC bus load including all active brake coils when released, with low-voltage foldback.
%#codegen
budget = enabled(:).*((torque(:)./kt(:)).^2.*resistance(:) ...
    + max(0,torque(:).*speed(:))/config(1) + config(2));
floorV = config(5);
foldback = min(1,max(0,voltage/floorV));
drivePower = budget*foldback^2;
power = sum(budget) + config(3) + brakeCoilW*double(brakeRelease > 0.5);
current = power*foldback/max(voltage,floorV);
end
