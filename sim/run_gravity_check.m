function samples = run_gravity_check()
%RUN_GRAVITY_CHECK Verify free motion under gravity and export six angles.
folder = fileparts(mfilename('fullpath'));
model = 'SixAxisDynamics';
load_system(fullfile(folder, [model '.slx']));
output = sim(model);
time = output.q1.Time(:);
angles = zeros(numel(time), 6);
for index = 1:6
    signal = output.get(['q' num2str(index)]);
    assert(isequal(signal.Time(:), time), 'Inconsistent simulation time vectors.');
    angles(:, index) = rad2deg(signal.Data(:));
end
assert(numel(time) > 20 && time(end) >= 0.60 - 1e-8, 'Simulation ended early.');
assert(all(isfinite(angles), 'all'), 'Nonfinite joint angles.');
assert(max(abs(angles(end, 2:3) - angles(1, 2:3))) > 0.5, ...
    'Gravity did not visibly move the shoulder or elbow.');
samples = array2table([time, angles], 'VariableNames', ...
    {'Time_s','J1_deg','J2_deg','J3_deg','J4_deg','J5_deg','J6_deg'});
writetable(samples, fullfile(folder, 'gravity_check.csv'));
fprintf('Solved %.3f s, %d samples. Shoulder %.2f deg; elbow %.2f deg.\n', ...
    time(end), length(time), angles(end, 2), angles(end, 3));
end
