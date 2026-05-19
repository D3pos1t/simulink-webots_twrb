function x_next = RK4_dynamic_traj(x, u, dt, rb_params, p)
    % 统一RK4积分器 - 支持不同维度模型
    k1 = dynamics_bike_traj(x, u, dt,rb_params, p);
    
    % 根据输入维度调整中间状态
    k2 = dynamics_bike_traj(x + dt/2*k1, u,dt, rb_params, p);
    k3 = dynamics_bike_traj(x + dt/2*k2, u,dt, rb_params, p);
    k4 = dynamics_bike_traj(x + dt*k3, u, dt,rb_params, p);
    
    x_next = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end%解析d中元素


function dxdt = dynamics_bike_traj(x, u, dt,rb_params, p)

% 统一动力学模型 - 支持4维和6维切换
%     import casadi.*
    


 % 1. 提取状态与参数
        M = rb_params.M; % 总质量（对称假设）
        g = rb_params.g;        l_g = rb_params.l_g;
        h_g = rb_params.h_g;    l = rb_params.l;
        l_t=rb_params.l_t;      a=rb_params.a;
        R_1 = rb_params.R_1;    eta = rb_params.eta;
        
        J_cx=rb_params.J_cx;
        J_bxx = rb_params.J_bxx;    J_byy = rb_params.J_byy;
        J_bzz = rb_params.J_bzz;    J_fkxx = rb_params.J_fkxx;
        J_fkyy = rb_params.J_fkyy;  J_fkzz = rb_params.J_fkzz;
        J_w = rb_params.J_fyy;
   
        % 4维模型 -取[phi，dphi ，ed，epsi]
        phi = x(1);         dphi = x(2);
        delta_f=x(3);       delta_r=x(4);
        e_d = x(5);     e_psi = x(6);
        
        vx=p(1);
%         ddelta_f=p(2);
%         ddelta_r=p(3);
        kf=p(2);
        ts=dt;
        

        X= [phi; dphi;delta_f;delta_r;e_d;e_psi];
%         dX = [dphi; ddphi;de_d;de_psi];
        tau = [u(1); u(2)]; % 只使用u 1 2
   
    E=(vx^2/(l*h_g)+g*l_g*l_t*(cos(eta))^2/(l*h_g^2)-l_g*R_1*a*g*cos(eta)/((l*h_g^2)*(2+J_cx/(M*h_g^2))));
    G=(l_g*cos(eta)*vx/(l*h_g)*(2+J_cx/(M*h_g^2)));
    D=g/(h_g*(2+J_cx/(M*h_g^2)));
A=[0 1 0 0 0 0;
    D 0 E -E 0 0;
    0 0 1/ts 0 0 0;
    0 0 0  1/ts 0 0; 
    0 0 0 0 0 vx;
    0 0 -vx/l vx/l 0 0];
B=[0 0;
    G -G;
    -1/ts 0;
    0 -1/ts;
    0 0;
    0 0];
% H=[0;G*ddelta_f-G*ddelta_r;0;0;0;vx*kf];
H=[0;0;0;0;0;vx*kf];
%定义C
dxdt=A*X+B*tau+H;
%计算加速度

end
