function model = prepare_hinf_simscape_motor_diff(source_slx, design_mat, destination_slx, controller_kind)
% Prepare a copy of the differential-motor 2-PWM LQR model for H-infinity.
% The source SLX file is not overwritten and no simulation is run.
if nargin < 4, controller_kind = 'hinf'; end
assert(any(strcmp(controller_kind,{'hinf','lqr'})), 'Use hinf or lqr.');
assert(isfile(source_slx) && isfile(design_mat), 'Source model or design file is missing.');
assert(~isfile(destination_slx), 'The destination already exists; choose a new name.');
s = load(design_mat,'p','Ak','Bk','Ck','Dk','result');
assert(s.result.measurement_delay_samples == 1, 'A one-sample delay is required.');
required_motor_fields = {'rotor_inertia_R','rotor_inertia_L', ...
    'joint_damping_R','joint_damping_L','joint_friction_R','joint_friction_L'};
assert(all(isfield(s.p,required_motor_fields)), ...
    'Design file does not contain the side-specific motor parameters.');
[~,model] = fileparts(destination_slx);
[~,source_name] = fileparts(source_slx);
assert(~strcmp(model,source_name), 'Use a name different from the source model.');
assert(~bdIsLoaded(source_name) && ~bdIsLoaded(model), ...
    'Close both models first to avoid unsaved changes.');
copyfile(source_slx,destination_slx);
load_system(destination_slx);
load_system('simulink');
mw = get_param(model,'ModelWorkspace');
for name = fieldnames(s.p)'
    assignin(mw,name{1},s.p.(name{1}));
end
for name = {'Ak','Bk','Ck','Dk'}
    assignin(mw,name{1},s.(name{1}));
end
assignin(mw,'hinf_x0',zeros(size(s.Ak,1),1));
assert(strcmp(get_param([model '/Gain'],'Gain'),'-K_dlqr'), ...
    'Source model structure differs from the expected LQR structure.');
assert(strcmp(get_param([model '/Unit Delay'],'SampleTime'),'dt'), ...
    'Check the external measurement delay.');
if strcmp(controller_kind,'hinf')
    replaced = replace_block(model,'SearchDepth',1,'BlockType','Gain', ...
        'Gain','-K_dlqr','simulink/Discrete/Discrete State-Space','noprompt');
    assert(numel(replaced)==1, 'Expected exactly one controller to replace.');
    set_param(replaced{1},'A','Ak','B','Bk','C','Ck','D','Dk', ...
        'InitialCondition','hinf_x0','SampleTime','dt');
end
% Resolve external STL paths in the copied model while leaving the source untouched.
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
        original_mesh = strrep(get_param(blocks{j},'ExtGeomFileName'),'\','/');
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
fprintf('Prepared %s differential-motor model copy: %s\n',controller_kind,destination_slx);
fprintf(['Verify that the Simscape joint blocks use rotor_inertia_R/L, ', ...
    'joint_damping_R/L, and joint_friction_R/L before simulation.\n']);
end