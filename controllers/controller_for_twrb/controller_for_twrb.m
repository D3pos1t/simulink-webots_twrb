% MATLAB controller for Webots
% File:          simulink_controller.m
% Date:
% Description:
% Author:
% Modifications:

% uncomment the next two lines if you want to use
% MATLAB's desktop to interact with the controller:
desktop;
%keyboard;
[rb_params,s_desire,Klqr1,Klqr2]=lqr_and_initial();
addpath('E:\WORK\webot\my_two_wheel\controllers\controller_for_twrb\controller\NMPC_for');
addpath('E:\WORK\webot\my_two_wheel\controllers\controller_for_twrb\function\dynamic');
load('L_lookup.mat');
TIME_STEP = 5;
alpha_pitch=0.85;
phi_roll=0.85;
psi_yaw=0.85;
lqr_and_initial()
%%获得电机句柄
coder.extrinsic('calllib');
coder.extrinsic('get');
front_steer_motor = wb_robot_get_device('front_steer_revolute');

rear_steer_motor = wb_robot_get_device('rear_steer_revolute');

front_drive_motor=wb_robot_get_device('front_wheel_rotation');

rear_drive_motor=wb_robot_get_device('rear_wheel_rotation');
%%获得传感器设备句柄
acc_sens=wb_robot_get_device('acc');
gyro_sens=wb_robot_get_device('dimu');
gps_sens=wb_robot_get_device('gps');
imu_sens=wb_robot_get_device('imu');

front_steer_p_sens=wb_robot_get_device('front_steer_revolute_sensor');
rear_steer_p_sens=wb_robot_get_device('rear_steer_revolute_sensor');
front_drive_p_sens=wb_robot_get_device('front_wheel_rotation_sensor');
rear_drive_p_sens=wb_robot_get_device('rear_wheel_rotation_sensor');
%传感器使能
wb_accelerometer_enable(acc_sens,TIME_STEP);
wb_gyro_enable(gyro_sens,TIME_STEP);
wb_gps_enable(gps_sens,TIME_STEP);
wb_inertial_unit_enable(imu_sens,TIME_STEP)

wb_position_sensor_enable(front_steer_p_sens,TIME_STEP);
wb_position_sensor_enable(rear_steer_p_sens,TIME_STEP);
wb_position_sensor_enable(front_drive_p_sens,TIME_STEP);
wb_position_sensor_enable(rear_drive_p_sens,TIME_STEP);

%%读取电机转速
% front_steer_v_sens=wb_motor_get_velocity('front_steer_motor');
% rear_steer_v_sens=wb_motor_get_velocity('rear_steer_motor');
% 
% front_drive_v_sens=wb_motor_get_velocity('front_wheel_motor');
% rear_drive_v_sens=wb_motor_get_velocity('rear_wheel_motor');
% left_IR = wb_robot_get_device('left_ir');
% right_IR = wb_robot_get_device('right_ir');

% wb_distance_sensor_enable("left_ir", sampling_period)
% 
% wb_distance_sensor_enable(left_IR,TIME_STEP);
% wb_distance_sensor_enable(right_IR,TIME_STEP);






open_system('twowheel');
load_system('twowheel');

% cleanup code goes here: write data to files, etc.
