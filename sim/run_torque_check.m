function samples = run_torque_check()
%RUN_TORQUE_CHECK Hold the neutral pose using the CAD-derived gravity torques.
folder = fileparts(mfilename('fullpath'));
model = 'SixAxisDynamics';
load_system(fullfile(folder, [model '.slx']));
workspace = get_param(model, 'ModelWorkspace');
torque = getVariable(workspace, 'neutralHoldingTorque');
assert(numel(torque) == 6 && max(abs(torque)) > 0.05, 'Invalid holding torque.');
simulation = Simulink.SimulationInput(model);
simulation = setVariable(simulation, 'commandTorque', torque, 'Workspace', model);
output = sim(simulation);

time = output.q1.Time(:);
angles = zeros(numel(time), 6);
for index = 1:6
    signal = output.get(['q' num2str(index)]);
    assert(isequal(signal.Time(:), time), 'Inconsistent simulation time vectors.');
    angles(:, index) = rad2deg(signal.Data(:));
end
drift = max(abs(angles - angles(1,:)), [], 'all');
assert(time(end) >= 0.60 - 1e-8 && drift < 0.2, ...
    'Holding test failed. Maximum angular drift was %.3f deg.', drift);
samples = array2table([time, angles, repmat(torque(:)', numel(time), 1)], ...
    'VariableNames', {'Time_s','J1_deg','J2_deg','J3_deg','J4_deg','J5_deg','J6_deg', ...
    'J1_Nm','J2_Nm','J3_Nm','J4_Nm','J5_Nm','J6_Nm'});
writetable(samples, fullfile(folder, 'torque_check.csv'));
fprintf('Holding torque check to %.3f s. Maximum drift %.6f deg.\n', time(end), drift);
fprintf('Holding torque [Nm]: %s\n', num2str(torque(:)', '%.4f '));
end
