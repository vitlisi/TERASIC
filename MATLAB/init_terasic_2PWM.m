clc
clear
% =========================================================================
% Digital Twin Parameters - Terasic Self-Balancing Robot
% Initialization, linearization, and LQR design file (2 PWM inputs)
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

%% 8. Six-state analytical linearized model (2 PWM inputs)
% Generalized coordinates:
%   q = [theta; psi; phi]
%   theta = longitudinal displacement / wheel_radius [equivalent rad]
%   psi   = chassis pitch, positive forward [rad]
%   phi   = yaw [rad]
%
% No-slip rolling and identical wheels are assumed.
% Each wheel encoder angle is RELATIVE to the chassis. With the
% convention used here: qwheel_rel = theta - psi +/- d*phi.
% If the pitch direction in the Simscape model is opposite, change
% sigma_pitch_encoder from -1 to +1 and verify the signs with a short test.
%
% Parameter assumptions to verify:
%   - rotor_inertia is the reflected inertia of EACH motor at the wheel axis;
%   - wheel inertia is estimated as a solid disk;
%   - PWM is normalized to [-1,1], with a linear torque relationship around PWM=0;
%   - static friction and saturation are not linearized.

sigma_pitch_encoder = -1; % qwheel_rel = theta + sigma_pitch_encoder*psi +/- d*phi
wheel_inertia = 0.5 * wheel_mass * wheel_radius^2; % solid-disk estimate [kg*m^2]
rotor_inertia_per_wheel = rotor_inertia; % [kg*m^2], assumed value for each motor
half_track_over_radius = wheel_track / (2 * wheel_radius);

m = chassis_mass;
mw = wheel_mass;
r = wheel_radius;
b = wheel_track;
l = chassis_com(3); % COM height above the wheel axis [m]
Ip = chassis_I_diag(2); % Iyy pitch [kg*m^2]
Iz = chassis_I_diag(3); % Izz yaw [kg*m^2]
Jw = wheel_inertia;
Jm = rotor_inertia_per_wheel;
c = joint_damping;
d = half_track_over_radius;

% Inertia matrix for q = [theta; psi; phi].
% Includes chassis/wheel translation, chassis pitch,
% wheel rotation, and the reflected inertia of both rotors.
M = [r^2*(m + 2*mw) + 2*Jw + 2*Jm,  m*r*l + 2*sigma_pitch_encoder*Jm, 0;
     m*r*l + 2*sigma_pitch_encoder*Jm, Ip + m*l^2 + 2*Jm,                  0;
     0,                                  0, Iz + mw*b^2/2 + 2*(Jw+Jm)*d^2];

% Viscous damping at the two wheel joints. The relative velocities
% are theta_dot + sigma*psi_dot +/- d*phi_dot.
D_mech = 2*c * [1, sigma_pitch_encoder, 0;
                sigma_pitch_encoder, 1, 0;
                0, 0, d^2];

% Linearization of the gravitational potential around the
% unstable upright pendulum: K_mech(2,2) = -m*g*l.
K_mech = diag([0, -m*g*l, 0]);

% Generalized torques due to [tau_R; tau_L].
% Input order: PWM_R, PWM_L.
G = [1, 1;
     sigma_pitch_encoder, sigma_pitch_encoder;
     d, -d];

torque_per_pwm = gear * k_t * (V_nom / R_int); % [N*m per PWM unitario]

% State-space realization x = [theta; psi; phi; theta_dot; psi_dot; phi_dot].
A = [zeros(3), eye(3);
     -(M\K_mech), -(M\D_mech)];
B = [zeros(3,2);
     M\G] * torque_per_pwm;
C = eye(6);          % output: all states
D = zeros(6,2);      % zero direct PWM-to-state feedthrough

% Map relative encoder readings to kinematic states using the convention above:
% theta = mean(theta_R,theta_L) - sigma_pitch_encoder*psi
% phi   = (wheel_radius/wheel_track)*(theta_R-theta_L)

fprintf('\n=== Analytical Linear Model with 2 PWM Inputs ===\n');
fprintf('States: [theta; psi; phi; theta_dot; psi_dot; phi_dot]\n');
fprintf('Inputs: [PWM_R; PWM_L], torque/PWM = %.6g N*m\n', torque_per_pwm);
fprintf('Estimated wheel inertia = %.6g kg*m^2; reflected rotor inertia per wheel = %.6g kg*m^2\n', Jw, Jm);
disp('M ='); disp(M);
disp('D_mech ='); disp(D_mech);
disp('K_mech ='); disp(K_mech);
disp('G ='); disp(G);
disp('A ='); disp(A);
disp('B ='); disp(B);
disp('C ='); disp(C);
disp('D ='); disp(D);

%% 9. LQR design

%%% Controllability Check
rank_ctrb = rank(ctrb(A,B));

if rank_ctrb == size(A,1)
    fprintf('\nCompletely controllable system! LQR is possible to project with all states.\n\n')
else
    fprintf('\nNOT completely controllable system!\n\n')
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
max_pwm = 0.15; % max PWM for saturation

[K_dlqr, P_dlqr, poles_dlqr] = dlqr(A_d,B_d,Q,R,N)

%% 10. Simulation
open('Terasic_Simscape_LQR_2PWM.slx');
sim('Terasic_Simscape_LQR_2PWM.slx');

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

% Unsaturated control signal from the controller
subplot(4,2,7)
controlTime = out.u.Time(:,1);
plot(controlTime, out.u.Data(:,1), 'LineWidth', 1.5)
hold on
plot(controlTime, out.u.Data(:,2), 'LineWidth', 1.5)
hold off
title('Unsaturated PWM')
xlabel('$t$ [s]', 'Interpreter', 'latex')
ylabel('$PWM$ [normalized]', 'Interpreter', 'latex')
legend('Right wheel', 'Left wheel', 'Location', 'best')
grid on

% Saturated PWM command sent to the motor driver
subplot(4,2,8)
pwmTime = out.PWM.Time(:,1);
plot(pwmTime, out.PWM.Data(:,1), 'LineWidth', 1.5)
hold on
plot(pwmTime, out.PWM.Data(:,2), 'LineWidth', 1.5)
hold off
title('Saturated PWM command')
xlabel('$t$ [s]', 'Interpreter', 'latex')
ylabel('PWM duty cycle', 'Interpreter', 'latex')
legend('Right wheel', 'Left wheel', 'Location', 'best')
ylim(1.1*[-max_pwm max_pwm])
grid on

sgtitle('LQR states and control signals', 'FontSize', 12)