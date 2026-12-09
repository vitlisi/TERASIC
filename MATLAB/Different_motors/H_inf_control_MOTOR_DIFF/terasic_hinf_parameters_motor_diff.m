function p = terasic_hinf_parameters_motor_diff()
% Six-state analytical 2-PWM plant with separate right/left motor parameters.
% This is an analytical linearization, not a Simscape linearization.
% Coulomb/ON friction and actuator saturation are not included in the LTI plant.

%% Environmental and chassis parameters
g = 9.81;
chassis_mass = 0.752;
chassis_com = [0.00030, 0.00053, 0.03503];
chassis_I_diag = [0.000895, 0.001450, 0.000970];
chassis_I_prod = [0.000009, -0.000004, 0.000021];

%% Wheel geometry
wheel_mass = 0.049;
wheel_radius = 0.032;
wheel_thickness = 0.028;
wheel_offset_x = 0.082;
wheel_track = 0.1644;

%% Side-specific motor and joint parameters
motor_max_torque_R = 0.441;
motor_max_torque_L = 0.441;
I_stall_R = 1;
I_stall_L = 1;
rotor_inertia_R = 0.000826; % reflected right rotor inertia [kg*m^2]
rotor_inertia_L = 0.000774; % reflected left rotor inertia [kg*m^2]
joint_damping_R = 0.01275; % right viscous damping [N*m*s/rad]
joint_damping_L = 0.01214; % left viscous damping [N*m*s/rad]
joint_friction_R = 0.01391; % right ON-friction parameter [N*m]
joint_friction_L = 0.01157; % left ON-friction parameter [N*m]

%% Contact and actuator parameters
mu_static = 0.6;
mu_kinematic = 0.5;
V_nom = 12;
R_int_R = V_nom/I_stall_R;
R_int_L = V_nom/I_stall_L;
gear = 30;
k_t_R = motor_max_torque_R/(gear*I_stall_R);
k_t_L = motor_max_torque_L/(gear*I_stall_L);
torque_per_pwm_R = gear*k_t_R*(V_nom/R_int_R);
torque_per_pwm_L = gear*k_t_L*(V_nom/R_int_L);
torque_per_pwm = [torque_per_pwm_R, torque_per_pwm_L];
dt = 0.01;
max_pwm = 0.15;

%% Linearized 6-state model
% q = [theta; psi; phi], where theta is longitudinal displacement/radius,
% psi is chassis pitch, and phi is yaw. The encoder angles are relative
% to the chassis. sigma_pitch_encoder sets the pitch sign convention.
sigma_pitch_encoder = -1;
wheel_inertia = 0.5*wheel_mass*wheel_radius^2; % solid-disk estimate
half_track_over_radius = wheel_track/(2*wheel_radius);
m = chassis_mass;
mw = wheel_mass;
r = wheel_radius;
b = wheel_track;
l = chassis_com(3);
Ip = chassis_I_diag(2);
Iz = chassis_I_diag(3);
Jw = wheel_inertia;
d = half_track_over_radius;
Jm_R = rotor_inertia_R;
Jm_L = rotor_inertia_L;
c_R = joint_damping_R;
c_L = joint_damping_L;

a_R = [1; sigma_pitch_encoder; d];
a_L = [1; sigma_pitch_encoder; -d];

% Common chassis/wheel contribution and side-specific reflected rotor inertia.
M_base = [r^2*(m+2*mw)+2*Jw, m*r*l, 0;
          m*r*l, Ip+m*l^2, 0;
          0, 0, Iz+mw*b^2/2+2*Jw*d^2];
M_rotor = Jm_R*(a_R*a_R') + Jm_L*(a_L*a_L');
M = M_base + M_rotor;

% Side-specific viscous damping, mapped through each wheel-joint coordinate.
D_mech = c_R*(a_R*a_R') + c_L*(a_L*a_L');
K_mech = diag([0, -m*g*l, 0]);
G = [a_R, a_L];

A = [zeros(3), eye(3);
     -(M\K_mech), -(M\D_mech)];
B = [zeros(3,2);
     M\(G*diag(torque_per_pwm))];
C = eye(6);
D = zeros(6,2);

%% Discrete LQR baseline with matching motor asymmetry and one-sample-delay metadata
sys_dlqr = c2d(ss(A,B,C,D),dt,'zoh');
A_d = sys_dlqr.A;
B_d = sys_dlqr.B;
C_d = sys_dlqr.C;
R_lqr = 10*eye(2);
N_lqr = zeros(6,2);
Q_lqr = 40*C_d'*C_d + 1.2e-2*diag([10,15,10,7,4,10]);
[K_dlqr,P_dlqr,poles_dlqr] = dlqr(A_d,B_d,Q_lqr,R_lqr,N_lqr);

% Return physical parameters and model matrices needed by the synthesis and
% model-preparation functions. Side-specific names are exposed to Simulink.
p = struct( ...
    'g',g, ...
    'chassis_mass',chassis_mass,'chassis_com',chassis_com, ...
    'chassis_I_diag',chassis_I_diag,'chassis_I_prod',chassis_I_prod, ...
    'wheel_mass',wheel_mass,'wheel_radius',wheel_radius, ...
    'wheel_thickness',wheel_thickness,'wheel_offset_x',wheel_offset_x, ...
    'wheel_track',wheel_track,'wheel_inertia',wheel_inertia, ...
    'motor_max_torque_R',motor_max_torque_R,'motor_max_torque_L',motor_max_torque_L, ...
    'I_stall_R',I_stall_R,'I_stall_L',I_stall_L, ...
    'rotor_inertia_R',rotor_inertia_R,'rotor_inertia_L',rotor_inertia_L, ...
    'joint_damping_R',joint_damping_R,'joint_damping_L',joint_damping_L, ...
    'joint_friction_R',joint_friction_R,'joint_friction_L',joint_friction_L, ...
    'mu_static',mu_static,'mu_kinematic',mu_kinematic, ...
    'V_nom',V_nom,'R_int_R',R_int_R,'R_int_L',R_int_L,'gear',gear, ...
    'k_t_R',k_t_R,'k_t_L',k_t_L, ...
    'torque_per_pwm_R',torque_per_pwm_R,'torque_per_pwm_L',torque_per_pwm_L, ...
    'torque_per_pwm',torque_per_pwm,'dt',dt,'max_pwm',max_pwm, ...
    'sigma_pitch_encoder',sigma_pitch_encoder,'half_track_over_radius',half_track_over_radius, ...
    'M_base',M_base,'M_rotor',M_rotor,'M',M,'D_mech',D_mech, ...
    'K_mech',K_mech,'G',G,'A',A,'B',B,'C',C,'D',D, ...
    'A_d',A_d,'B_d',B_d,'C_d',C_d, ...
    'Q_lqr',Q_lqr,'R_lqr',R_lqr,'N_lqr',N_lqr, ...
    'K_dlqr',K_dlqr,'P_dlqr',P_dlqr,'poles_dlqr',poles_dlqr);
end