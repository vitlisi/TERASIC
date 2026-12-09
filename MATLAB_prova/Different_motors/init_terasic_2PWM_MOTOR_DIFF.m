clc
clear
% =========================================================================
% Digital Twin Parameters - Terasic Self-Balancing Robot
% Initialization, linearization, and LQR design file (2 PWM inputs)
% Motor and joint parameters are defined separately for right and left sides.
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
% The values below are assigned separately to the right (R) and left (L) motors.
motor_max_torque_R = 0.441; % nominal maximum/stall torque [N*m]
motor_max_torque_L = 0.441; % nominal maximum/stall torque [N*m]

joint_damping_R = 0.01275; % right joint viscous damping [N*m*s/rad]
joint_damping_L = 0.01214; % left joint viscous damping [N*m*s/rad]

joint_friction_R = 0.01391; % right ON-friction parameter [N*m]
joint_friction_L = 0.01157; % left ON-friction parameter [N*m]

rotor_inertia_R = 0.000826; % right reflected rotor inertia [kg*m^2]
rotor_inertia_L = 0.000774; % left reflected rotor inertia [kg*m^2]

%% 5. Contact parameters
mu_static = 0.6;
mu_kinematic = 0.5;

%% 6. PWM -> torque
I_stall_R = 1; % right motor stall current [A]
I_stall_L = 1; % left motor stall current [A]
V_nom = 12; % nominal voltage [V]
R_int_R = V_nom/I_stall_R; % right motor equivalent internal resistance [ohm]
R_int_L = V_nom/I_stall_L; % left motor equivalent internal resistance [ohm]
gear = 30; % gear reduction ratio
k_t_R = motor_max_torque_R/(gear*I_stall_R); % right motor torque constant [N*m/A]
k_t_L = motor_max_torque_L/(gear*I_stall_L); % left motor torque constant [N*m/A]
torque_per_pwm_R = gear*k_t_R*(V_nom/R_int_R); % [N*m per unit PWM]
torque_per_pwm_L = gear*k_t_L*(V_nom/R_int_L); % [N*m per unit PWM]
torque_per_pwm = [torque_per_pwm_R, torque_per_pwm_L];

%% 7. Time parameters
dt = 0.01; % controller sampling period [s]

%% 8. Six-state analytical linearized model (2 PWM inputs)
% Generalized coordinates:
%   q = [theta; psi; phi]
%   theta = longitudinal displacement / wheel_radius [equivalent rad]
%   psi   = chassis pitch, positive forward [rad]
%   phi   = yaw [rad]
%
% No-slip rolling and identical wheel geometry are assumed.
% The encoder angle of each wheel is relative to the chassis. With the
% convention used here: qwheel_rel = theta + sigma_pitch_encoder*psi +/- d*phi.
% If the pitch direction in the Simscape model is opposite, change
% sigma_pitch_encoder from -1 to +1 and verify the signs with a short test.
%
% Parameter assumptions and limitations:
%   - rotor_inertia_R and rotor_inertia_L are reflected to the wheel axes;
%   - wheel inertia is estimated as a solid disk and is identical on both sides;
%   - PWM is normalized to [-1,1], with a linear torque relationship around PWM=0;
%   - ON-friction is nonlinear and is not included in the linearized A matrix;
%   - actuator saturation is applied separately and is not part of the linear model.

sigma_pitch_encoder = -1; % qwheel_rel = theta + sigma_pitch_encoder*psi +/- d*phi
wheel_inertia = 0.5 * wheel_mass * wheel_radius^2; % solid-disk estimate [kg*m^2]
half_track_over_radius = wheel_track / (2 * wheel_radius);

m = chassis_mass;
mw = wheel_mass;
r = wheel_radius;
b = wheel_track;
l = chassis_com(3); % COM height above the wheel axis [m]
Ip = chassis_I_diag(2); % pitch inertia Iyy [kg*m^2]
Iz = chassis_I_diag(3); % yaw inertia Izz [kg*m^2]
Jw = wheel_inertia;
d = half_track_over_radius;

Jm_R = rotor_inertia_R;
Jm_L = rotor_inertia_L;
c_R = joint_damping_R;
c_L = joint_damping_L;

% Generalized-coordinate direction vectors for the right and left wheel joints.
a_R = [1; sigma_pitch_encoder; d];
a_L = [1; sigma_pitch_encoder; -d];

% Base inertia matrix: chassis, translational wheel masses, and wheel inertias.
M_base = [r^2*(m + 2*mw) + 2*Jw, m*r*l, 0;
          m*r*l,                  Ip + m*l^2, 0;
          0,                      0, Iz + mw*b^2/2 + 2*Jw*d^2];

% Add each motor's reflected rotor inertia using its own joint axis.
% This retains the coupling terms caused by unequal right/left inertias.
M_rotor = Jm_R*(a_R*a_R') + Jm_L*(a_L*a_L');
M = M_base + M_rotor;

% Viscous damping from the two joints, assembled separately by motor.
D_mech = c_R*(a_R*a_R') + c_L*(a_L*a_L');

% Linearization of the gravitational potential around the unstable
% upright-pendulum equilibrium: K_mech(2,2) = -m*g*l.
K_mech = diag([0, -m*g*l, 0]);

% Generalized input mapping for [tau_R; tau_L].
% Input order: PWM_R, PWM_L.
G = [a_R, a_L];

% ON-friction values are retained for nonlinear simulations/model blocks.
% Coulomb/static friction is not differentiable at zero velocity, so it is
% not included in the local linear LQR model. Apply each value in its
% corresponding right/left nonlinear joint model if required.
friction_vector = [joint_friction_R, joint_friction_L];

% State-space realization x = [theta; psi; phi; theta_dot; psi_dot; phi_dot].
A = [zeros(3), eye(3);
     -(M\K_mech), -(M\D_mech)];
B = [zeros(3,2);
     M\(G*diag(torque_per_pwm))];
C = eye(6);          % output: all states
D = zeros(6,2);      % zero direct PWM-to-state feedthrough

% Map relative encoder readings to kinematic states using the convention above:
% theta = mean(theta_R,theta_L) - sigma_pitch_encoder*psi
% phi   = (wheel_radius/wheel_track)*(theta_R-theta_L)

fprintf('\n=== Analytical Linear Model with 2 PWM Inputs ===\n');
fprintf('States: [theta; psi; phi; theta_dot; psi_dot; phi_dot]\n');
fprintf('Inputs: [PWM_R; PWM_L]\n');
fprintf('Torque/PWM: right = %.6g N*m, left = %.6g N*m\n', torque_per_pwm_R, torque_per_pwm_L);
fprintf('Wheel inertia = %.6g kg*m^2\n', Jw);
fprintf('Reflected rotor inertia: right = %.6g, left = %.6g kg*m^2\n', Jm_R, Jm_L);
fprintf('Joint damping: right = %.6g, left = %.6g N*m*s/rad\n', c_R, c_L);
fprintf('ON friction parameters: right = %.6g, left = %.6g N*m\n', joint_friction_R, joint_friction_L);
disp('M_base ='); disp(M_base);
disp('M_rotor ='); disp(M_rotor);
disp('M ='); disp(M);
disp('D_mech ='); disp(D_mech);
disp('K_mech ='); disp(K_mech);
disp('G ='); disp(G);
disp('A ='); disp(A);
disp('B ='); disp(B);
disp('C ='); disp(C);
disp('D ='); disp(D);

%% 9. LQR design

%%% Controllability check
rank_ctrb = rank(ctrb(A,B));

if rank_ctrb == size(A,1)
    fprintf('\nThe system is fully controllable; an LQR controller can be designed using all states.\n\n')
else
    fprintf('\nThe system is NOT fully controllable.\n\n')
end

%%% LQR
sys_lqr = ss(A,B,C,D);
sys_dlqr = c2d(sys_lqr,dt,'zoh');

A_d = sys_dlqr.A;
B_d = sys_dlqr.B;
C_d = sys_dlqr.C;

R = 10*eye(2);
N = zeros(6,2);
r_1 = 40;
r_2 = 1.2e-2;
Q = r_1*C_d'*C_d + r_2*diag([10, 15, 10, 7, 4, 10]);
max_pwm = 0.15; % maximum PWM for saturation

[K_dlqr, P_dlqr, poles_dlqr] = dlqr(A_d,B_d,Q,R,N)

%% 10. Simulation
open('Terasic_Simscape_LQR_2PWM_MOTOR_DIFF.slx');
sim('Terasic_Simscape_LQR_2PWM_MOTOR_DIFF.slx');

%% 11. Combined plots: states and control signals
figure(1)
clf

stateTime = out.x.Time(:,1);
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

% Unsaturated PWM command from the two wheel controllers
subplot(4,2,7)
controlTime = out.u.Time(:,1);
plot(controlTime, out.u.Data(:,1), 'LineWidth', 1.5)
hold on
plot(controlTime, out.u.Data(:,2), 'LineWidth', 1.5)
hold off
title('Unsaturated PWM command')
xlabel('$t$ [s]', 'Interpreter', 'latex')
ylabel('$PWM$ [normalized]', 'Interpreter', 'latex')
legend('Right wheel', 'Left wheel', 'Location', 'best')
grid on

% Saturated PWM commands sent to the motor driver
subplot(4,2,8)
pwmTime = out.PWM.Time(:,1);
plot(pwmTime, out.PWM.Data(:,1), 'LineWidth', 1.5)
hold on
plot(pwmTime, out.PWM.Data(:,2), 'LineWidth', 1.5)
hold off
title('Saturated PWM commands')
xlabel('$t$ [s]', 'Interpreter', 'latex')
ylabel('PWM duty cycle', 'Interpreter', 'latex')
legend('Right wheel', 'Left wheel', 'Location', 'best')
ylim(1.1*[-max_pwm max_pwm])
grid on

sgtitle('LQR states and control signals (two PWM inputs)', 'FontSize', 12)