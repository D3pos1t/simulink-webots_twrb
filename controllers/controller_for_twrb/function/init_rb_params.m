function params = init_rb_params()
    params = struct();
    params.M = 64;
    params.M_b=17;% kg
    params.M_gs = 6;
    params.M_w=9;% kg
    params.M_fork=4.8;
    params.g = 9.8;   % m/s2
    
    params.l_g = 0.6;%m
    params.h_g=0.467;%m
    params.l=1.2;%m
    params.R_1=0.3;%m
    params.R_gs=0.07;%m
    params.h_gs=0.05;%m
    params.l_t=0.112;%m
    params.eta=0.432;%rad
    params.a=0.1629;%1
    
    params.J_bxx=0.533;
    params.J_byy=1.05;
    params.J_bzz=0.914;

    params.J_fkxx=0.235;
    params.J_fkyy=0.254;
    params.J_fkzz=0.022;

    params.J_fyy=0.549;
    params.J_w=0.6;
    params.J_cx=3.267;%kg*m2
    params.J_cz=10.731;
    params.J_f=0.46;
    params.J_kx=0.001;
    params.J_ky=0.006;
    params.J_kz=0.005;
    params.Omega=628;%rad/s
    % ...添加更多参数...

    params.ddelta_max=deg2rad(120);
%     M=64;%总质量
%     M_gs=6;%转子质量
%     g=9.81;%重力加速度
%     
%     l_g=0.6;%后轮到质心的距离
%     h_g=0.467;%质心高度
%     l=1.2;%轴距
%     R_1=0.3;%轮胎半径
%     R_gs=0.07;%转子半径
%     h_gs=0.05;%转子厚度
%     l_t=0.112;%尾迹
%     eta=0.432;%前叉角弧度
%     a=0.1629;%高度矫正系数
%     
%     J_cx=3.267;%整体绕质心x轴
%     J_cz=10.731;%整体绕质心x轴
%     J_f=0.46;%整体绕质心x轴
%     J_kx=0.001;%绕转子x轴
%     J_ky=0.006;%绕转子x轴
%     J_kz=0.005;%绕转子质心x轴
%     
%     Omega=628 ;%转子自转角速度6000专每分钟，这里rad/s
end