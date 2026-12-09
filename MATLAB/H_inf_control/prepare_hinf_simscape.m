function model = prepare_hinf_simscape(source_slx, design_mat, destination_slx, controller_kind)
% Create an H-infinity COPY of the 2-PWM LQR model without running simulations.
% The source model is not overwritten. Run this after synthesis.
if nargin < 4, controller_kind = 'hinf'; end
assert(any(strcmp(controller_kind,{'hinf','lqr'})), 'Use hinf or lqr.');
assert(isfile(source_slx) && isfile(design_mat), 'Source model or design file is missing.');
assert(~isfile(destination_slx), 'The destination already exists; choose a new name.');
s = load(design_mat,'p','Ak','Bk','Ck','Dk','result');
assert(s.result.measurement_delay_samples == 1, 'A one-sample delay is required.');
[~,model] = fileparts(destination_slx);
[~,source_name] = fileparts(source_slx);
assert(~strcmp(model,source_name), 'Use a name different from the source model.');
assert(~bdIsLoaded(source_name) && ~bdIsLoaded(model), ...
    'Close both models first to avoid unsaved changes.');
copyfile(source_slx,destination_slx);
load_system(destination_slx);
load_system('simulink');
mw = get_param(model,'ModelWorkspace');
names = fieldnames(s.p);
for j = 1:numel(names), assignin(mw,names{j},s.p.(names{j})); end
for name = {'Ak','Bk','Ck','Dk'}
    assignin(mw,name{1},s.(name{1}));
end
assignin(mw,'hinf_x0',zeros(size(s.Ak,1),1));
assert(strcmp(get_param([model '/Gain'],'Gain'),'-K_dlqr'), ...
    'Source model structure differs from the verified structure.');
assert(strcmp(get_param([model '/Unit Delay'],'SampleTime'),'dt'), ...
    'Check the external delay.');
% replace_block preserves the connections of the single-input/single-output block.
if strcmp(controller_kind,'hinf')
    replaced = replace_block(model,'SearchDepth',1,'BlockType','Gain', ...
        'Gain','-K_dlqr','simulink/Discrete/Discrete State-Space','noprompt');
    assert(numel(replaced)==1, 'Expected exactly one controller to replace.');
    set_param(replaced{1},'A','Ak','B','Bk','C','Ck','D','Dk', ...
        'InitialCondition','hinf_x0','SampleTime','dt');
end
% Portable STL paths in the copy. The original files remain unchanged.
% find_system may also include the root block_diagram: filter out
% non-block objects before reading DialogParameters.
blocks = find_system(model,'LookUnderMasks','all','FollowLinks','on','Type','Block');
blocks(strcmp(blocks,model)) = [];
source_dir = fileparts(source_slx);
mesh_dirs = {fullfile(source_dir,'STL_NEW - Copia'), ...
             fullfile(fileparts(source_dir),'STL_NEW - Copia')};
for j = 1:numel(blocks)
    try
        pars = get_param(blocks{j},'DialogParameters');
    catch
        continue
    end
    if isfield(pars,'ExtGeomFileName')
        original_mesh = get_param(blocks{j},'ExtGeomFileName');
        original_mesh = strrep(original_mesh,'\','/');
        [~,stem,ext] = fileparts(original_mesh);
        candidates = [{original_mesh}, cellfun(@(d) fullfile(d,[stem ext]), ...
            mesh_dirs,'UniformOutput',false)];
        mesh = '';
        for k = 1:numel(candidates)
            if isfile(candidates{k})
                mesh = candidates{k};
                break
            end
        end
        assert(~isempty(mesh), 'STL file not found for %s. Original path: %s', ...
            blocks{j},original_mesh);
        set_param(blocks{j},'ExtGeomFileName',mesh);
    end
end
save_system(model,destination_slx);
open_system(model);
fprintf('Prepared %s copy: %s\n',controller_kind,destination_slx);
fprintf('Check the estimator signs and compile the diagram before running the simulation.\n');
end

