function count = rebind_model_meshes(model, meshDir)
%REBIND_MODEL_MESHES Rebind Simscape File Solid STL paths relative to meshDir.
if nargin < 2 || ~isfolder(meshDir)
    error('rebind_model_meshes:MissingMeshDir', 'Mesh directory not found: %s', meshDir);
end
blocks = find_system(model, 'FollowLinks', 'on', 'LookUnderMasks', 'all', ...
    'RegExp', 'on', 'ExtGeomFileName', '\.stl$');
count = numel(blocks);
for k = 1:count
    oldPath = get_param(blocks{k}, 'ExtGeomFileName');
    parts = regexp(strtrim(oldPath), '[/\\]', 'split');
    fileName = parts{end};
    newPath = fullfile(meshDir, fileName);
    if ~isfile(newPath)
        error('rebind_model_meshes:MissingStl', 'STL file not found: %s', newPath);
    end
    if ~strcmp(oldPath, newPath)
        set_param(blocks{k}, 'ExtGeomFileName', newPath);
    end
end
end
