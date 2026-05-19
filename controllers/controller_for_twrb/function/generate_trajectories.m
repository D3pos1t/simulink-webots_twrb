% function generate_trajectories(Ts, T_total)
% % 生成离线路径点 (circle, S, 8字)
% % 输入:
% %   Ts      - 采样时间 (s)
% %   T_total - 总时长 (s)
% %
% % 输出:
% %   保存到 trajectory.mat 文件:
% %     traj_circle, traj_s, traj_eight (结构体)
% 
% if nargin < 1, Ts = 0.05; end
% if nargin < 2, T_total = 2*pi*10; end
% 
% t = 0:Ts:T_total;
% 
% %% 1. 圆形轨迹
% R = 6;        % 半径
% w = 0.1;      % 角速度 (rad/s)
% x = R * cos(w*t);
% y = R * sin(w*t);
% psi = wrapToPi(w*t + pi/2); % 切向方向
% traj_circle = struct('t',t,'x',x,'y',y,'psi',psi);
% 
% %% 2. S 弯轨迹 (正弦函数 y = A*sin(kx))
% A = 3;        % 振幅
% k = 0.2;      % 波数
% vx = 1;       % 假设平均速度
% x = vx*t;
% y = A * sin(k*x);
% dy_dx = A*k*cos(k*x);
% psi = atan2(dy_dx, ones(size(x))); % 航向角
% traj_s = struct('t',t,'x',x,'y',y,'psi',wrapToPi(psi));
% 
% %% 3. "8" 字轨迹 (李萨如曲线)
% R = 6;
% w = 0.1;
% x = R * sin(w*t);
% y = R * sin(2*w*t) / 2;
% dx = R * w * cos(w*t);
% dy = R * w * cos(2*w*t);
% psi = atan2(dy, dx);
% traj_eight = struct('t',t,'x',x,'y',y,'psi',wrapToPi(psi));
% 
% %% 保存到 MAT 文件
% save('trajectory.mat','traj_circle','traj_s','traj_eight');
% 
% fprintf('✅ 已生成轨迹并保存到 trajectory.mat\n');
% end
function generate_trajectories(Ts, T_total)
% 轨迹生成（圆弧拼接版，修正连续性问题）
% 生成三条轨迹并保存 trajectory_fixed.mat
% 默认：Ts=0.05s, T_total=60s

if nargin<1, Ts = 0.05; end
if nargin<2, T_total = 18.84; end

v = 1.0;  % 假定巡航速度 m/s（用于时间分配）
t_circle = 0:Ts:T_total;

%% 1) 圆形轨迹（直径 >= 5m）
R_circle = 3.0; % 半径3m -> 直径6m >=5
omega_c = v / R_circle;
theta = omega_c * t_circle;
x_c =R_circle+ R_circle * cos(theta);
y_c = R_circle * sin(theta);
psi_c = wrapToPi(theta + pi/2);
traj_circle = struct('t',t_circle,'x',x_c,'y',y_c,'psi',psi_c);

%% 2) S 弯（左右交替圆弧 + 直线拼接）
% 要求：曲率半径 >= 5 m -> R_S >= 5
R_S = 5.0;          % S弯圆弧半径（满足 >=5）
phi_arc = pi;     % 每段圆弧转角 (90度)
omega_s = v / R_S;
T_arc = phi_arc / omega_s;
% 直线连接长度，选择 >=1m (宽度要求)，这里用2m
L_line = 2.0;
T_line = L_line / v;

% 起始位姿
x0 = 0; y0 = 0; psi0 = 0;

x_s_all = [];
y_s_all = [];
psi_s_all = [];
centers = []; % 存圆心用于绘制和检查

N_arcs = 3; % 左右交替拼3段（可修改）
for i = 1:N_arcs
    dir = (-1)^(i+1);   % 1: 左转, -1: 右转 (交替)
    % 计算圆心：C = p0 + dir * R * normal_left
    % 左法线 = [-sin(psi0); cos(psi0)]
    Cx = x0 - dir * R_S * sin(psi0);
    Cy = y0 + dir * R_S * cos(psi0);
    centers = [centers; Cx, Cy];
    % 计算起始角 theta_start s.t. p0 = C + R*[cos theta_start; sin theta_start]
    theta_start = atan2(y0 - Cy, x0 - Cx);
    % 时间/采样数
    n_arc = max(3, ceil(T_arc / Ts) + 1);
    theta = theta_start + dir * linspace(0, phi_arc, n_arc); % 顺/逆方向
    x_arc = Cx + R_S * cos(theta);
    y_arc = Cy + R_S * sin(theta);
    psi_arc = wrapToPi(theta + dir * pi/2);  % 切向航向：psi = theta + dir*pi/2

    % 拼接：第一个段保留全部点，后续段去掉首点以避免重复
    if isempty(x_s_all)
        x_s_all = x_arc;
        y_s_all = y_arc;
        psi_s_all = psi_arc;
    else
        x_s_all = [x_s_all, x_arc(2:end)];
        y_s_all = [y_s_all, y_arc(2:end)];
        psi_s_all = [psi_s_all, psi_arc(2:end)];
    end

    % 更新末端位姿（用于直线段）
    x0 = x_arc(end);
    y0 = y_arc(end);
    psi0 = psi_arc(end);

    % 直线段（除了最后一个弧段可选择不加直线）
    tline = 0:Ts:T_line;
    x_line = x0 + v * cos(psi0) * tline;
    y_line = y0 + v * sin(psi0) * tline;
    psi_line = psi0 * ones(size(tline));
    % 去掉第一个点避免重复
    x_s_all = [x_s_all, x_line(2:end)];
    y_s_all = [y_s_all, y_line(2:end)];
    psi_s_all = [psi_s_all, psi_line(2:end)];

    % 更新 for next arc
    x0 = x_line(end);
    y0 = y_line(end);
    psi0 = psi_line(end);
end

% time vector for S
t_s = 0:Ts:(length(x_s_all)-1)*Ts;
traj_s = struct('t',t_s,'x',x_s_all,'y',y_s_all,'psi',wrapToPi(psi_s_all),'centers',centers,'R',R_S);

%% 3) "8" 字（两个对称圆环拼接）
R=3;
x_cl=R;
y_cl=0;
x_cr=3*R;
y_cr=0;
theta = omega_c*t_circle;
x_left = x_cl + R*cos(theta);
y_left = y_cl+R*sin(theta);
x_right = x_cr - R*cos(theta);
y_right = y_cr-R*sin(theta);

x = [x_left, x_right];
y = [y_left, y_right];
psi = atan2(diff([y,y(end)]), diff([x,x(end)]));

traj_eight = struct('t',(0:Ts:(length(x)-1)*Ts), ...
    'x',x,'y',y,'psi',wrapToPi(psi),'centers',[x_cl,y_cl;x_cr,y_cr],'R',R);
%% 保存
traj=struct();
traj.traj_circle=traj_circle;
traj.traj_s=traj_s;
traj.traj_eight=traj_eight;
%% 保存
save('trajectory_fixed.mat','traj');
fprintf('✅ 已生成轨迹并保存到 trajectory_fixed.mat\n');
end

function a = wrapToPi(a)
    a = mod(a + pi, 2*pi) - pi;
end

