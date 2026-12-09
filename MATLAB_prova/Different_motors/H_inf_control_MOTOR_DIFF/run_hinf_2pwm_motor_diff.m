function [out, fig] = run_hinf_2pwm_motor_diff(model_file)
% Run the H-infinity Simscape model and plot six states plus both PWM signals.
% The figure matches the 4-by-2 layout used by init_terasic_2PWM_MOTOR_DIFF.m.
%
% Usage:
%   [out, fig] = run_hinf_2pwm_motor_diff();
%   [out, fig] = run_hinf_2pwm_motor_diff('path/to/model.slx');
%
% The default model is the copy with separate right/left motor parameters.
% The model must already contain the H-infinity controller and logging outputs
% named x, u, and PWM.

if nargin < 1 || isempty(model_file)
    this_dir = fileparts(mfilename('fullpath'));
    model_file = fullfile(this_dir, 'generated', ...
        'Terasic_Hinf_2PWM_MOTOR_DIFF.slx');
end
assert(isfile(model_file), 'Simulink model not found: %s', model_file);

[~, model_name] = fileparts(model_file);
load_system(model_file);

out = sim(model_name);

required_outputs = {'x','u','PWM'};
available_outputs = who(out);
for k = 1:numel(required_outputs)
    assert(any(strcmp(available_outputs, required_outputs{k})), ...
        'Simulation output "%s" is missing. Check the model logging.', ...
        required_outputs{k});
end

state_time = out.x.Time(:);
state_data = squeeze(out.x.Data);
if size(state_data,1) ~= 6 && size(state_data,2) == 6
    state_data = state_data.';
end
assert(size(state_data,1) == 6, ...
    'The logged state signal x must contain six state trajectories.');
assert(size(state_data,2) == numel(state_time), ...
    'State data dimensions do not match the x time vector.');

control_time = out.u.Time(:);
control_data = squeeze(out.u.Data);
if size(control_data,1) ~= numel(control_time) && ...
        size(control_data,2) == numel(control_time)
    control_data = control_data.';
end
assert(size(control_data,1) == numel(control_time) && ...
       size(control_data,2) >= 2, ...
    'The logged u signal must contain two unsaturated PWM commands.');

pwm_time = out.PWM.Time(:);
pwm_data = squeeze(out.PWM.Data);
if size(pwm_data,1) ~= numel(pwm_time) && size(pwm_data,2) == numel(pwm_time)
    pwm_data = pwm_data.';
end
assert(size(pwm_data,1) == numel(pwm_time) && size(pwm_data,2) >= 2, ...
    'The logged PWM signal must contain two saturated motor commands.');

state_titles = {'Longitudinal position (\theta)', 'Pitch angle (\psi)', ...
    'Yaw angle (\phi)', 'Longitudinal velocity (\dot{\theta})', ...
    'Pitch rate (\dot{\psi})', 'Yaw rate (\dot{\phi})'};
state_ylabels = {'$\theta$ [rad equiv.]', '$\psi$ [rad]', '$\phi$ [rad]', ...
    '$\dot{\theta}$ [rad/s]', '$\dot{\psi}$ [rad/s]', ...
    '$\dot{\phi}$ [rad/s]'};

fig = figure('Name','H-infinity states and control signals', ...
    'NumberTitle','off');
clf(fig);
for i = 1:6
    subplot(4,2,i,'Parent',fig);
    plot(state_time, state_data(i,:), 'LineWidth',1.5);
    title(state_titles{i});
    xlabel('$t$ [s]','Interpreter','latex');
    ylabel(state_ylabels{i},'Interpreter','latex');
    grid on;
end

subplot(4,2,7,'Parent',fig);
plot(control_time, control_data(:,1), 'LineWidth',1.5);
hold on;
plot(control_time, control_data(:,2), 'LineWidth',1.5);
hold off;
title('Unsaturated PWM command');
xlabel('$t$ [s]','Interpreter','latex');
ylabel('$PWM$ [normalized]','Interpreter','latex');
legend('Right wheel','Left wheel','Location','best');
grid on;

subplot(4,2,8,'Parent',fig);
plot(pwm_time, pwm_data(:,1), 'LineWidth',1.5);
hold on;
plot(pwm_time, pwm_data(:,2), 'LineWidth',1.5);
hold off;
title('Saturated PWM commands');
xlabel('$t$ [s]','Interpreter','latex');
ylabel('PWM duty cycle','Interpreter','latex');
legend('Right wheel','Left wheel','Location','best');
p = terasic_hinf_parameters_motor_diff();
ylim(1.1*[-p.max_pwm p.max_pwm]);
grid on;

sgtitle('H-infinity states and control signals (two PWM inputs)', ...
    'FontSize',12);
end



