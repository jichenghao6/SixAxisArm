function resistance = system_supply_contact(openCmd, busV, cfg)
% Soft-start pre-charge supply contactor model eliminating inrush surges upon reconnection.
% cfg = [ClosedOhm, PrechargeOhm, OpenOhm, PrechargeTimeS, BypassVoltageV, SampleTimeS]
% mode: 0 = CLOSED, 1 = OPEN, 2 = PRECHARGE
%#codegen
persistent mode timer prevOpen
if isempty(mode)
    mode = 0;
    timer = 0;
    prevOpen = false;
end
isOpen = openCmd > 0.5;
dt = cfg(6);
vValid = isfinite(busV);

if isOpen
    mode = 1;
    timer = 0;
    resistance = cfg(3);
else
    if prevOpen && mode == 1
        mode = 2;
        timer = 0;
    end
    if mode == 2
        timer = timer + dt;
        if (vValid && busV >= cfg(5)) || (timer + 1e-10 >= cfg(4))
            mode = 0;
            resistance = cfg(1);
        else
            resistance = cfg(2);
        end
    else
        mode = 0;
        resistance = cfg(1);
    end
end
prevOpen = isOpen;
end
