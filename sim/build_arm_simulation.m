function model = build_arm_simulation()
%BUILD_ARM_SIMULATION Create a six-axis Simscape model from CAD mass data.
simulationFolder = fileparts(mfilename('fullpath'));
[robot, layout] = create_arm_robot(true);

model = 'SixAxisDynamics';
if bdIsLoaded(model)
    error('Close the model %s before rebuilding it.', model);
end
originalFolder = cd(simulationFolder);
folderCleanup = onCleanup(@() cd(originalFolder)); %#ok<NASGU>
smimport(robot, 'ModelName', model);
config = find_system(model, 'SearchDepth', 1, 'MaskType', 'Mechanism Configuration');
assert(numel(config) == 1, 'Expected one gravity configuration block.');
set_param(config{1}, 'UniformGravity', 'Constant', 'GravityVector', '[0 0 -9.81]');
set_param(model, 'StopTime', '0.60', 'MaxStep', '0.005', ...
    'SaveTime', 'on', 'ReturnWorkspaceOutputs', 'on');
modelWorkspace = get_param(model, 'ModelWorkspace');
assignin(modelWorkspace, 'commandTorque', zeros(numel(layout.Joints), 1));
assignin(modelWorkspace, 'neutralHoldingTorque', gravityTorque(robot, homeConfiguration(robot)));
wireJointInputsAndSensors(model, layout.Joints);
save_system(model, fullfile(simulationFolder, [model '.slx']));
end

function wireJointInputsAndSensors(model, joints)
load_system('nesl_utility');
toSimulink = find_system('nesl_utility', 'SearchDepth', 1, 'RegExp', 'on', ...
    'Name', '^PS-Simulink\s+Converter$');
toPhysical = find_system('nesl_utility', 'SearchDepth', 1, 'RegExp', 'on', ...
    'Name', '^Simulink-PS\s+Converter$');
assert(numel(toSimulink) == 1 && numel(toPhysical) == 1, ...
    'Simscape signal converters were not found.');
for index = 1:numel(joints)
    name = joints(index).Name;
    blocks = find_system(model, 'LookUnderMasks','none', 'Name', name);
    assert(numel(blocks) == 1, 'Joint block %s was not found.', name);
    joint = blocks{1};
    portsBefore = get_param(joint, 'PortHandles');
    dialog = fieldnames(get_param(joint, 'DialogParameters'));
    positionKey = dialog(endsWith(dialog, 'SensePosition'));
    torqueKey = dialog(endsWith(dialog, 'TorqueActuationMode'));
    assert(numel(positionKey) == 1 && numel(torqueKey) == 1, ...
        'Joint input or output is unavailable for %s.', name);
    set_param(joint, positionKey{1}, 'on', torqueKey{1}, 'InputTorque');
    portsAfter = get_param(joint, 'PortHandles');
    signal = setdiff(portsAfter.RConn, portsBefore.RConn);
    torqueInput = setdiff(portsAfter.LConn, portsBefore.LConn);
    assert(isscalar(signal) && isscalar(torqueInput), ...
        'Could not identify physical ports for %s.', name);

    row = 40 + index * 65;
    converter = add_block(toSimulink{1}, [model '/' name '_to_rad'], ...
        'Position', [870, row, 930, row+24]);
    sink = add_block('simulink/Sinks/To Workspace', [model '/' name '_record'], ...
        'VariableName', ['q' num2str(index)], 'SaveFormat', 'Timeseries', ...
        'Position', [990, row, 1090, row+24]);
    conversionPorts = get_param(converter, 'PortHandles');
    sinkPorts = get_param(sink, 'PortHandles');
    input = [conversionPorts.LConn conversionPorts.RConn];
    add_line(model, signal, input, 'autorouting', 'smart');
    add_line(model, conversionPorts.Outport, sinkPorts.Inport, 'autorouting', 'smart');
    source = add_block('simulink/Sources/Constant', [model '/' name '_TorqueNm'], ...
        'Value', sprintf('commandTorque(%d)', index), 'Position', [20, row, 100, row+24]);
    converter = add_block(toPhysical{1}, [model '/' name '_to_Nm'], ...
        'Unit', 'N*m', 'Position', [140, row, 205, row+24]);
    sourcePorts = get_param(source, 'PortHandles');
    conversionPorts = get_param(converter, 'PortHandles');
    add_line(model, sourcePorts.Outport, conversionPorts.Inport, 'autorouting', 'smart');
    add_line(model, [conversionPorts.LConn conversionPorts.RConn], torqueInput, 'autorouting', 'smart');
end
end
