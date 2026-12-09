clc
clear
% =========================================================================
% Digital Twin Parameters - Terasic Self-Balancing Robot
% Initialization, linearization, and LQR design file (one PWM input)
% =========================================================================

%% 1. Environmental parameters
g = 9.81; % gravitational acceleration [m/s^2]

%% 2. Chassis parameters (skeleton)
chassis_mass = 0.752; % central body mass [kg]
chassis_com = [0.00030, 0.00053, 0.03503]; % center of mass [m]
chassis_I_diag = [0.000895, 0.001450, 0.000970]; % [Ixx Iyy Izz] [kg*m^2]
chassis_I_prod = [0.000009, -0.000004, 0.000021]; % [Ixy Ixz Iyz] [kg*m^2]

%% 3. Wheel geometry and position
wheel_mass = 0.049; % wheel mass [kg]
wheel_radius = 0.032; % wheel radius [m]
wheel_thickness = 0.028; % wheel thickness [m]
wheel_offset_x = 0.082; % distance of the wheels from the origin [m]
wheel_track = 0.1644; % distance between wheel centers [m]

%% 4. Motor and joint parameters
motor_max_torque = 0.441; % maximum/stall torque [N*m]
joint_damping = 0.0126; % estimated viscous damping [N*m/(rad/s)]
joint_friction = 0.01; % estimated static friction [N*m]
rotor_inertia = 0.005; % reflected rotor inertia [kg*m^2]

%% 5. Contact parameters
mu_static = 0.6;
mu_kinematic = 0.5;

%% 6. PWM -> torque
I_stall = 1; % stall current [A]
V_nom = 12; % nominal voltage [V]
R_int = V_nom/I_stall; % internal resistance [ohm]
gear = 30; % gear reduction ratio
k_t = motor_max_torque/(gear*I_stall); % torque constant [N*m/A]

%% 7. Time parameters
dt = 0.01; % controller sampling period [s]

%% 8. Linearization of the one-PWM model
model = 'Terasic_Simscape_linmod_1PWM';
load_system(model);

% Configure the operating point
opspec = operspec(model);
for i = 1:length(opspec.States)
    blkName = opspec.States(i).Block;
    if contains(blkName, 'Unit Delay') || contains(blkName, 'State_computation')
        opspec.States(i).Known = 1;
        opspec.States(i).SteadyState = 0;
    end
end

opt = findopOptions('DisplayReport', 'off');
op = findop(model, opspec, opt);
io(1) = linio([model '/Constant'], 1, 'input');
io(2) = linio([model '/State_computation'], 1, 'output');

% Display the nominal input value at the equilibrium point when
% Simulink records it as an InputPoint (typically for a model Inport).
fprintf('\n=== Equilibrium Input Check ===\n');
fprintf('Operating-point time: %.9g s\n', op.Time);
if isempty(op.Inputs)
    fprintf(['op.Inputs is empty: the model does not expose an InputPoint at ', ...
             'operating point. This alone does NOT prove that u_eq is zero.\n']);
else
    for k = 1:numel(op.Inputs)
        fprintf('InputPoint %d | block: %s | u value: ', k, op.Inputs(k).Block);
        disp(op.Inputs(k).u);
    end
end

% List the internal Step blocks and calculate their nominal value at
% op.Time using the Step block's standard Time, Before, and After parameters.
% This is a candidate for u_eq only if its signal reaches directly
% the linearization point, without a sum, gain, or other conversion.
stepBlocks = find_system(model, 'BlockType', 'Step');
if isempty(stepBlocks)
    fprintf('No internal Step blocks found.\n');
else
    fprintf(['Step block values at the operating-point time ', ...
             '(candidates; verify the signal path):\n']);
    for k = 1:numel(stepBlocks)
        stepTime = str2double(get_param(stepBlocks{k}, 'Time'));
        beforeValue = str2double(get_param(stepBlocks{k}, 'Before'));
        afterValue = str2double(get_param(stepBlocks{k}, 'After'));
        if op.Time < stepTime
            stepValueAtOp = beforeValue;
        else
            stepValueAtOp = afterValue;
        end
        fprintf('  %s | Nominal Step value = %.9g\n', ...
                stepBlocks{k}, stepValueAtOp);
    end
end

% Display the linearization points to connect the perturbed input
% to the correct nominal signal in the diagram.
disp('Linearization points from getlinio(model):');
disp(io);

[sys_raw, linReport] = linearize(model, io, op);
[A_raw, B_raw, C_raw, D_raw] = ssdata(sys_raw);
stateNames = string(sys_raw.StateName);

fprintf('Order of the full realization: %d states\n', order(sys_raw));
disp('State names of the full realization:');
disp(sys_raw.StateName);
disp('States reported by the linearization:');
disp(linReport.States);

% Mapping inferred from the model topology:
% Revolute_Joint  = inclinazione del corpo (psi)
% Revolute_Joint1 = left wheel (theta_L)
% Revolute_Joint2 = right wheel (theta_R)
% z = [theta_R; theta_L; psi; w_R; w_L; w_psi].
idx_R_q   = find(endsWith(stateNames, "Revolute_Joint2.Rz.q"));
idx_L_q   = find(endsWith(stateNames, "Revolute_Joint1.Rz.q"));
idx_psi_q = find(endsWith(stateNames, "Revolute_Joint.Rz.q"));
idx_R_w   = find(endsWith(stateNames, "Revolute_Joint2.Rz.w"));
idx_L_w   = find(endsWith(stateNames, "Revolute_Joint1.Rz.w"));
idx_psi_w = find(endsWith(stateNames, "Revolute_Joint.Rz.w"));
idx_prismatic = find(contains(stateNames, "Prismatic_Joint.Pz."));

nRotStates = [numel(idx_R_q), numel(idx_L_q), numel(idx_psi_q), ...
              numel(idx_R_w), numel(idx_L_w), numel(idx_psi_w)];
if any(nRotStates ~= 1)
    error('Unable to uniquely identify the six rotational states from the Simscape state names.');
end
if numel(idx_prismatic) ~= 2
    error('Expected two prismatic-joint states (position and velocity).');
end

idx_ang = [idx_R_q; idx_L_q; idx_psi_q; idx_R_w; idx_L_w; idx_psi_w];

% Check that, for the current linearization, the rotational equations
% do not depend on the position and velocity of the prismatic joint.
translationCoupling = norm(A_raw(idx_ang, idx_prismatic), 'fro');
fprintf('Angular-prismatic coupling norm: %.3g\n', translationCoupling);
if translationCoupling > 1e-9
    error(['The rotational equations depend on the prismatic states: ', ...
           'it is not valid to extract a six-state angular subsystem.']);
end

A_ang = A_raw(idx_ang, idx_ang);
B_ang = B_raw(idx_ang, :);

% Transformation to the requested coordinates:
% x = [theta; psi; phi; theta_dot; psi_dot; phi_dot]
% theta = (theta_R + theta_L)/2
% phi   = (wheel_radius/wheel_track)*(theta_R - theta_L)
k_yaw = wheel_radius / wheel_track;
T = [ 1/2,  1/2, 0,       0,       0, 0;
        0,    0, 1,       0,       0, 0;
     k_yaw, -k_yaw, 0,    0,       0, 0;
        0,    0, 0,     1/2,     1/2, 0;
        0,    0, 0,       0,       0, 1;
        0,    0, 0,   k_yaw,  -k_yaw, 0];

% Six-state angular realization. minreal is not used.
A = T * A_ang / T;
B = T * B_ang;
C = eye(6);
D = zeros(6, size(B, 2));
sys = ss(A, B, C, D);
sys.StateName = {'theta'; 'psi'; 'phi'; 'theta_dot'; 'psi_dot'; 'phi_dot'};
sys.OutputName = sys.StateName;

fprintf('Order of the angular subsystem: %d states\n', order(sys));
fprintf('Dimensione di A: %dx%d\n', size(A,1), size(A,2));
fprintf('Dimensione di B: %dx%d\n\n', size(B,1), size(B,2));
disp('A in the requested state vector:'); disp(A);
disp('B in the requested state vector:'); disp(B);
disp('C in the requested state vector:'); disp(C);
disp('D in the requested state vector:'); disp(D);
disp('Open-loop eigenvalues of the six-state subsystem:'); disp(eig(A));
fprintf('Controllability rank with one PWM input: %d out of 6\n', rank(ctrb(A, B)));

%% 9. Discrete LQR design for balancing
% Controlled states: [theta; psi; theta_dot; psi_dot]
idx_lqr = [1 2 4 5];
A_lqr = A(idx_lqr, idx_lqr);
B_lqr = B(idx_lqr, :);
C_lqr = eye(4);
D_lqr = zeros(4, size(B_lqr, 2));
sys_lqr = ss(A_lqr, B_lqr, C_lqr, D_lqr);

rank_ctrb = rank(ctrb(A_lqr, B_lqr));
fprintf('Controllability rank of the LQR subsystem: %d out of 4\n', rank_ctrb);
if rank_ctrb < 4
    error('The selected subsystem is not fully controllable.');
end

% Initial weights: prioritize tilt. Tune after the simulations.
% Q = diag([10, 11, 10, 7]);
r_1 = 40;
r_2 = 1.2e-2;
Q = r_1*C_lqr'*C_lqr + r_2*diag([10, 11, 10, 7]);
R = 20;
max_pwm = 0.13; % max PWM for saturation

% ZOH discretization and LQR at dt
sys_lqr_d = c2d(sys_lqr, dt, 'zoh');
Ad = sys_lqr_d.A;
Bd = sys_lqr_d.B;
[K_lqr, P_lqr, poles_lqr] = dlqr(Ad, Bd, Q, R);

% Standard dlqr convention: u[k] = -K_lqr*x[k].
% These poles describe the loop WITHOUT the external Unit Delay in the model.
poles_check = eig(Ad - Bd*K_lqr);
disp('Discrete LQR gain K (u_delta[k] = -K*x_delta[k]):');
disp(K_lqr);
disp('Discrete poles returned by dlqr:');
disp(poles_lqr);
disp('Poles without delay for the standard u=-K*x convention (Ad-Bd*K):');
disp(poles_check);
if any(abs(poles_check) >= 1)
    warning(['The standard loop without delay is not stable: ', ...
             'check the weights, signs, and model.']);
end


%% 10. Simulation
open('Terasic_Simscape_LQR_1PWM.slx')
sim('Terasic_Simscape_LQR_1PWM.slx')

%% 11. Combined plots: states and control signals
figure(1)
clf

stateTime = out.tout;

stateData = out.x.Data;
stateTitles = {'Longitudinal position (\theta)', 'Pitch angle (\psi)', ...
               'Yaw angle (\phi)', 'Longitudinal velocity (\dot{\theta})', ...
               'Pitch rate (\dot{\psi})', 'Yaw rate (\dot{\phi})'};
stateYLabels = {'$\theta$ [rad equiv.]', '$\psi$ [rad]', '$\phi$ [rad]', ...
                '$\dot{\theta}$ [rad/s]', '$\dot{\psi}$ [rad/s]', ...
                '$\dot{\phi}$ [rad/s]'};

% Six state trajectories
for i = 1:6
    subplot(4,2,i)
    plot(stateTime, stateData(i,:), 'LineWidth', 1.5)
    title(stateTitles{i})
    xlabel('$t$ [s]', 'Interpreter', 'latex')
    ylabel(stateYLabels{i}, 'Interpreter', 'latex')
    grid on
end

% Unsaturated PWM command
subplot(4,2,7)
controlTime = out.u.Time(:,1);
plot(controlTime, out.u.Data(:,1), 'LineWidth', 1.5)
title('Unsaturated PWM command')
xlabel('$t$ [s]', 'Interpreter', 'latex')
ylabel('$PWM$ [normalized]', 'Interpreter', 'latex')
grid on

% Saturated PWM command sent to the motor driver
subplot(4,2,8)
pwmTime = out.PWM.Time(:,1);
plot(pwmTime, out.PWM.Data(:,1), 'LineWidth', 1.5)
title('Saturated PWM command')
xlabel('$t$ [s]', 'Interpreter', 'latex')
ylabel('PWM duty cycle', 'Interpreter', 'latex')
ylim(1.1*[-max_pwm max_pwm])
grid on

sgtitle('LQR states and control signals (one PWM input)', 'FontSize', 12)
%% 12. Definition of the Standard Data Structure (Report Section 5)
dataset = struct();

% --- Metadata and General Information ---
dataset.metadata.experiment_id = 'SIM\_LQR\_01';
dataset.metadata.timestamp = char(datetime('now'));
dataset.metadata.scenario_type = 'Nominal Simulation (Simscape)';
dataset.metadata.model_version = 'LQR_v1.0';
dataset.metadata.success_label = true; % true = success, false = failure

% --- Parameters and Initial Conditions (Examples) ---
dataset.parameters.physical = struct('mass', 1.0, 'length', 0.5); % Enter your actual parameters
dataset.conditions.initial = [0; 0; 0; 0; 0; 0]; 
dataset.conditions.disturbances = 'None';

% --- Time Signals and Measurements/States ---
dataset.time = out.tout;

% System states (e.g., theta, psi, phi, etc.)
dataset.states.names = {'$\theta$', '$\psi$', '$\phi$', '$\dot{\theta}$', '$\dot{\psi}$', '$\dot{\phi}$'};
dataset.states.data = out.x.Data; % Rows or columns, depending on the format exported by Simulink

% Actuator commands (control law and PWM)
dataset.actuators.control_law = out.u.Data;
dataset.actuators.pwm = out.PWM.Data;

% (Optional) Save to a standard file for future comparisons
% save(['Dataset_' dataset.metadata.experiment_id '.mat'], 'dataset');

