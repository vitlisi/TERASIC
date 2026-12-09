H-INFINITY CONTROL WITH SIDE-SPECIFIC MOTOR PARAMETERS

This folder contains a separate analytical H-infinity design using the measured right/left motor parameters:
- Reflected rotor inertia: right 0.000826 kg m^2; left 0.000774 kg m^2.
- Joint viscous damping: right 0.01275 N m s/rad; left 0.01214 N m s/rad.
- ON-friction parameter: right 0.01391 N m; left 0.01157 N m.

Files
- terasic_hinf_parameters_motor_diff.m: constructs the six-state continuous/discrete plant and the matching LQR baseline.
- design_hinf_2pwm_motor_diff.m: synthesizes and exports the H-infinity controller and design metadata.
- prepare_hinf_simscape_motor_diff.m: copies a supplied SLX model, loads the motor-specific workspace parameters, and replaces its discrete LQR block with the H-infinity controller.

Workflow (from this folder in MATLAB)
1. Run:
   result = design_hinf_2pwm_motor_diff();
   The controller files are saved under generated/.
2. Prepare a separate Simulink copy, for example:
   prepare_hinf_simscape_motor_diff( ...
       '../Different_motors/Terasic_Simscape_LQR_2PWM_MOTOR_DIFF.slx', ...
       'generated/hinf_2pwm_motor_diff.mat', ...
       'Terasic_Simscape_HINF_2PWM_MOTOR_DIFF.slx', ...
       'hinf');
3. In the copied Simscape model, connect the right and left joint/actuator blocks to the matching workspace parameters: rotor_inertia_R/L, joint_damping_R/L, joint_friction_R/L, and the matching right/left torque scaling where applicable. The preparation function injects these variables into the model workspace but cannot infer or rewire the individual physical blocks.
4. Compile and inspect the copied model before running it. The source model is left untouched.

Modeling notes
- The asymmetric rotor inertias and viscous damping are included in the analytical LTI matrices M and D, and therefore affect A, B, the discrete plant, and the synthesized H-infinity controller.
- Coulomb/ON friction is nonlinear at zero speed. Its separate right/left values are exported to Simulink but are not included in the local linear H-infinity plant.
- Both motors retain the same nominal maximum torque and stall current because separate measured torque/current values were not provided.
- The H-infinity result is a nominal linear design. Synthesis does not by itself validate the Simscape model or the physical robot.
5. After preparing the H-infinity model and confirming that the model logs `x`, `u`, and `PWM`, run:
   `[out, fig] = run_hinf_2pwm_motor_diff();`
   This simulates `generated/Terasic_Hinf_2PWM_MOTOR_DIFF.slx` and creates the same combined 4-by-2 figure as the two-PWM LQR script: six state plots, both unsaturated commands, and both saturated PWM signals. To simulate another prepared model, pass its SLX path as an argument.
