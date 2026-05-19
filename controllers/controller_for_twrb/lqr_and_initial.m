function [rb_params,s_desire,Klqr1,Klqr2]=lqr_and_initial()%尺寸质量参数定义
rb_params = init_rb_params();
M=rb_params.M;%总质量
M_gs=rb_params.M_gs;%转子质量
g=rb_params.g;%重力加速度



l_g=rb_params.l_g;%后轮到质心的距离
h_g=rb_params.h_g;%质心高度
l=rb_params.l;%轴距
R_1=rb_params.R_1;%轮胎半径
R_gs=rb_params.R_gs;%转子半径
h_gs=rb_params.h_gs;%转子厚度
l_t=rb_params.l_t;%尾迹
eta=rb_params.eta;%前叉角弧度
a=rb_params.a;%高度矫正系数

J_cx=rb_params.J_cx;%整体绕质心x轴
J_cz=rb_params.J_cz;%整体绕质心x轴
J_f=rb_params.J_f;%整体绕质心x轴
J_kx=rb_params.J_kx;%绕转子x轴
J_ky=rb_params.J_ky;%绕转子x轴
J_kz=rb_params.J_kz;%绕转子质心x轴

Omega=rb_params.Omega ;%转子自转角速度6000专每分钟，这里rad/s
% M=65;
% h_G=0.41;
% l_G=0.65;
% l=1.2;
% l_t=0.11074;
% yita=0.454;
% J_cz=10.38;
% J_cx=6.83;
% J_f=1.123;
% g=9.8;
% v_rx=0;
% v_ry=0;
% R_1=0.3;
% y_dott=0;
% x_dott=0;
% a=0.1629;
%%
%期望
s_desire=state_init();
%手动设置期望值
phi_init=0;%侧倾角期望弧度
fs_angle_init=pi/4;
rs_angle_init=0;

phi_des=0;
dphi_des=0;
delta_f_des=0;
ddelta_f_des=0;
delta_r_des=0;
ddelta_r_des=0;
prec_ang=0;
dprec_ang=0;
fd_w=0;
rd_w=-8;%rad/s
%%
model_type='variable';
%%lqr离线计算
k=zeros(2000,4);
L_table = zeros(5,4,1000);
v_grid=1:0.01:10;
 for i=1:1000
    v_rx=0.01*i;
    % E=(cos(yita)/(l*h_G^2))*(h_G*v_rx^2+g*l_t*l_G*cos(yita)-R_1*a*g*l_G*l);
    % D=(cos(yita)/(l*h_G^2))*(-h_G*v_rx^2+g*l_t*l_G*cos(yita)-R_1*a*g*l_G*l);
    % F=l_G/(l*h_G)*cos(yita)*v_rx;
%     E=(v_rx^2/(l*h_G)+g*l_G*l_t*(cos(yita))^2/(l*h_G^2)-l_G*R_1*a*g*cos(yita)/(l*h_G^2));
%     G=l_G*cos(yita)*v_rx/(l*h_G);
%     D=g/h_G;%simple
    E=(v_rx^2/(l*h_g)+g*l_g*l_t*(cos(eta))^2/(l*h_g^2)-l_g*R_1*a*g*cos(eta)/((l*h_g^2)*(2+J_cx/(M*h_g^2))));
    G=(l_g*cos(eta)*v_rx/(l*h_g)*(2+J_cx/(M*h_g^2)));
    D=g/(h_g*(2+J_cx/(M*h_g^2))); %%complete
    Ed=[0;1;0;0];%选取dphi通道
    A=[0 1 0 0;

        D 0 E -E;
        0 0 0 0;
        0 0 0 0];

    B=[0 0;
        G -G;
        1 0;                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                          
        0 1];
    Q1=diag([180,150 ... 
        ,5,5]);%180 150 5 5
    R1=5;
    Q2=diag([180,75 ... 
        ,60,60]); %完美参数 200 150 3 3 高速会抖动，正comp，高抗扰 %150 120 30 30 带上-u_comp，可以跑5m
    R2=5;
    %%第二套参数q 90 150 30 30 r 1 好像还行有待考察
    %%在试一套200 150 30 30 R2也不错
    %%按照第一套简化版方程，转向容易打死
    
    jc1=lqr(A,B,Q1,R1);
    jc2=lqr(A,B,Q2,R2);
    k_1(2*i-1,:)=jc1(1,:);
    k_1(2*i,:)=jc1(2,:);
    k_2(2*i-1,:)=jc2(1,:);
    k_2(2*i,:)=jc2(2,:);
    %%极点配置
    Aaug = [A, Ed; zeros(1,4),0];
    Caug = [eye(4), zeros(4,1)];
    poles = [-2 -4 -6 -6 -10]; % 给定极点 %%完美-2 -4-6 -6 -10
    L = place(Aaug.', Caug.', poles).';
    L_table(:,:,i) = L;
 
 end
 L_table=cat(3,zeros(5,4,1), L_table);
%%创建lqr结构体
Klqr1=struct();
Klqr1.k1=k_1(:,1);
Klqr1.k2=k_1(:,2);
Klqr1.k3=k_1(:,3);
Klqr1.k4=k_1(:,4);
Klqr2=struct();
Klqr2.k1=k_2(:,1);
Klqr2.k2=k_2(:,2);
Klqr2.k3=k_2(:,3);
Klqr2.k4=k_2(:,4);

% % grid surface definition (if using uneven terrain)
% make sure to switch to "Mesh Grid Surface" in Hector model
% sine wave (example)
% x_grid = -1:0.01:5;
% y_grid = -1:0.01:1;
% [X,Y] = meshgrid(x_grid,y_grid);
% z_heights = [0.05*cos(2*pi*X)-0.05]';
%%点云
% %% 摩托车轮胎基本参数
% R = 0.3;      % 轮胎半径 (m)
% W = 0.15;     % 轮胎宽度 (m)
% r_crown = 0.1; % 胎冠截面半径 (m)
% r_side = 0.05; % 胎侧截面半径 (m)
% tire_points =generateEllipticalTirePoints(0.24, 0.15, 0.06, 0.065, 72, 12); 
% tire_points = enhanceContactZone(tire_points, R, deg2rad(30));
% tire_points = addTireTreadPattern(tire_points, R, 0.002, 4);
% % visual_point(tire_points);
% tire_points=tire_points';
%%
% mpcobj = tracking_adaptive_mpc(0.005, 12, 10,rb_params);
%%生成路谱
% load('L_lookup.mat');


save('L_lookup.mat','v_grid','L_table');
end

%%添加路径
% addpath ('D:\doc_work_study\matlab\sim_for_new_moto\two_wheel_rb_new\meshes\function');
%%