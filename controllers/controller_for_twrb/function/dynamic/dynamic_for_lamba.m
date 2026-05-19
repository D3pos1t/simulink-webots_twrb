%%定义参数
syms lambda dx
%%定义状态量
% x=[phi;
%     phi_dot;
%     delta_f;
%     delta_f_dot;
%     delta_r;
%     delta_r_dot;
%     gamma;
%     gamma_dot];
% %%定义广义坐标
% q=[phi;
%     delta_f;
%     delta_r;
%     gamma];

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

Omega=rb_params.Omega ;

% dx=2;
delta_f=0;
delta_r=0;
gamma=0;
dphi=0;
dgamma=0;
ddx=0;
%动力学方程可以写成m*q_dott+C*q_dot+k_q=t
M11=(2*M*h_g^2 + J_kx*cos(gamma)^2 + J_ky*sin(gamma)^2 + ...
             M_gs*R_gs^2/2 + (M_gs*cos(gamma)^2*(3*R_gs^2+h_gs^2))/12);
M22=J_f;
M33=J_f;
M44=J_ky+M_gs*(3*R_gs^2+h_gs^2)/12;
%%
C11=-sin(2*gamma)* ...
            (J_kx - J_kz -  M_gs*R_gs^2/4 + M_gs*h_gs^2/12)*dgamma;
C12=-(M*h_g*l_g*cos(eta)*dx)/l;
C13=-C12;
C14=-M*Omega*R_gs^2*cos(gamma)/2;
C41=sin(2*gamma)*dphi*(J_kx/2 - J_kz/2 - M_gs*R_gs^2/8 + ...
     M_gs*h_gs^2/24) + ...
     (M*Omega*R_gs^2*cos(gamma))/2;
%%
% K11=M*g*(h_g - (R_1*l_g(cos(2*eta*cos(eta)*(delta_f - delta_r))/pi) - 1)/l);
K11=-M*g*h_g;
K12=-(M*l_g*cos(eta)/l)  ...    
     *(h_g*ddx + g*l_t*cos(eta) - R_1*a*eta*g)...
    -(M*h_g*cos(eta)*dx^2/l);
K13=-K12;
K21=-(M*g*l_g*cos(eta)*(l_t*cos(eta) - R_1*a*eta))/l ;
K22=dx^2*cos(eta)*(M*l_g^2+J_cz)*(1-cos(eta))/l^2+4*M*R_1*eta^2*g*l_g*cos(eta)/(l*pi^2);
%%定义质量矩阵
M_=[M11 0 0 0;
    0 M22 0 0;
    0 0  M33 0 ;
    0 0 0 M44];
C_=[C11 C12 C13 C14;
    0 0 0 0;
    0 0 0 0;
    C41 0 0 0];
K_=[K11 K12 K13 0;
    K21 K22 -K22 0;
    -K21 -K22 K22 0;
    0 0 0 0];
% T=[0;
%     T_delta_f;
%     T_delta_r;
%     T_gamma];
% syms lambda dx
% omega=5000*pi/30;

% M=[M,zeros(2,1);0 0 Igyy];
% K=[g*K0+v^2*K2,zeros(2,1);0 0 0];
% C=[v*C1,[2*Igzz*w;0];-Igzz*omega 0 0];


det_eq=det(M_*lambda^2+C_*lambda+K_); %考虑CMG动力学

% det_eq=det(M*lambda^2+v*C1*lambda+g*K0+v^2*K2);  %不考虑CMG动力学

v_range = 0:0.05:10;
lambda_results = cell(length(v_range), 1);

for i = 1:length(v_range)
    v_val = v_range(i);
    % 替换速度v的值到方程
    eq_v = subs(det_eq, dx, v_val);
    % 解特征值（λ）
    lambda_solutions = solve(eq_v, lambda);
    % 将符号结果转为数值形式
    lambda_results{i} = double(lambda_solutions);
end

% 打印结果
% disp('速度 v 和对应的特征值 λ：');
% for i = 1:length(v_range)
%     fprintf('v = %.2f m/s, λ = ', v_range(i));
%     disp(lambda_results{i}');
% end

% 将 λ 的实部和虚部分别整理成矩阵形式
max_solutions = max(cellfun(@length, lambda_results));  % 最大解数量
lambda_real = NaN(length(v_range), max_solutions);  % 初始化实部矩阵
lambda_imag = NaN(length(v_range), max_solutions);  % 初始化虚部矩阵

for i = 1:length(v_range)
    lambda_values = lambda_results{i};
    lambda_real(i, 1:length(lambda_values)) = real(lambda_values);  % 实部
    lambda_imag(i, 1:length(lambda_values)) = imag(lambda_values);  % 虚部
end

% 加入特征值矩阵排序代码以平滑特征值曲线
% 初始化排序后的特征值矩阵
sorted_real = NaN(size(lambda_real));  % 实部矩阵
sorted_imag = NaN(size(lambda_imag));  % 虚部矩阵

% 第一行特征值直接复制
sorted_real(1, :) = lambda_real(1, :);
sorted_imag(1, :) = lambda_imag(1, :);

% 遍历速度范围，从第二行开始排序
for i = 2:length(v_range)
    % 当前行的特征值
    current_real = lambda_real(i, :);
    current_imag = lambda_imag(i, :);
    
    % 上一行的特征值
    previous_real = sorted_real(i-1, :);
    previous_imag = sorted_imag(i-1, :);

    % 跳过 NaN（当前行或上一行为空）
    if all(isnan(current_real)) || all(isnan(previous_real))
        sorted_real(i, :) = current_real;
        continue;
    end
        % 跳过 NaN（当前行或上一行为空）
    if all(isnan(current_imag)) || all(isnan(previous_imag))
        sorted_imag(i, :) = current_imag;
        continue;
    end

    % 初始化匹配结果
    valid_indices_current = find(~isnan(current_real));  % 当前行非 NaN 索引
    valid_indices_previous = find(~isnan(previous_real));  % 上一行非 NaN 索引

    valid_imag_current = find(~isnan(current_imag));  % 当前行非 NaN 索引
    valid_imag_previous = find(~isnan(previous_imag));  % 上一行非 NaN 索引

    matched_real = NaN(1, length(current_real));
    matched_imag = NaN(1, length(current_imag));

    % 贪心匹配(实部)
    for j = valid_indices_current
        % 当前特征值
        cr = current_real(j);

        % 计算距离到上一行未匹配特征值
            distances = abs(cr - previous_real(valid_indices_previous)); 

        % 找到最近的特征值
        [~, min_idx] = min(distances);
        best_match_idx = valid_indices_previous(min_idx);

        % 记录匹配结果
        matched_real(best_match_idx) = current_real(j);

        % 移除已匹配的索引
        valid_indices_previous(min_idx) = [];
    end

        % 贪心匹配（虚部）
    for j = valid_imag_current
        % 当前特征值
        ci = current_imag(j);

        % 计算距离到上一行未匹配特征值
            distances = abs(ci - previous_imag(valid_imag_previous)); 

        % 找到最近的特征值
        [~, min_idx] = min(distances);
        best_match_idx = valid_imag_previous(min_idx);

        % 记录匹配结果
        matched_imag(best_match_idx) = current_imag(j);

        % 移除已匹配的索引
        valid_imag_previous(min_idx) = [];
    end

    % 更新排序后的特征值矩阵
    sorted_real(i, valid_indices_current) = matched_real(valid_indices_current);
    sorted_imag(i, valid_imag_current) = matched_imag(valid_imag_current);
end
figure;
hold on;
for j = 1:max_solutions  % 每个特征值分量
    plot(v_range,  sorted_real(:, j), 'LineWidth', 1.5,'LineStyle', '-');
end
for j = 1:max_solutions
    plot(v_range, sorted_imag(:, j), 'LineWidth', 1.5, 'LineStyle', '--');  % 虚部虚线
end

yline(0,'k-');
xlim([0, 10]);  % X 轴范围：速度从 0 到 10
ylim([-10, 10]);  % Y 轴范围：特征值 λ 的范围从 -10 到 10
xlabel('\fontname{宋体}速度\fontname{Times new roman} v (m/s)');
ylabel('\fontname{宋体}特征值\fontname{Times new roman} λ');
% title('速度 v 与特征值 λ 的关系');

valid_v = [];  % 用于存储所有实部均小于零的速度值

% 遍历每个速度，检查实部是否均小于零
for i = 1:length(v_range)
    if all(lambda_real(i, :) <= 0 | isnan(lambda_real(i, :)))  % 检查所有实部是否小于0（忽略NaN值）
        valid_v = [valid_v, v_range(i)];  % 将满足条件的速度添加到数组中
    end
end
% 获取速度范围的最小值和最大值
if ~isempty(valid_v)
    min_v = min(valid_v);
    max_v = max(valid_v);
    fprintf('渐近稳定的速度范围为：[%f, %f]\n', min_v, max_v);
else
    disp('没有找到满足条件的速度范围。');
end

% x1 = 2.40156048;
% x2 = 3.38677595;
x1=2.6207;
x2=10;
plot([x1, x1], [-10, 10], 'k-', 'LineWidth', 0.5);
hold on
plot([x2, x2], [-10, 10], 'k-', 'LineWidth', 0.5);
fill([x1, x2, x2, x1], [-10, -10, 10, 10], [0.8, 0.8, 0.8], 'EdgeColor', 'none', 'FaceAlpha', 0.25);
% xline(2.3, 'k-', 'LineWidth', 1);  % 添加垂直线 x = 4.3，红色虚线
% xline(2.587, 'k-', 'LineWidth', 1);  % 添加垂直线 x = 6.02，蓝色虚线

% legend_labels = [arrayfun(@(x) ['实部 解 ', num2str(x)], 1:max_solutions, 'UniformOutput', false), ...
%                  arrayfun(@(x) ['虚部 解 ', num2str(x)], 1:max_solutions, 'UniformOutput', false)];
% legend(legend_labels, 'Location', 'Best');
% grid on;
ax = gca; % 获取当前坐标轴的句柄
ax.Box = 'on'; % 开启边框显示
% ax.LineWidth = 1; % 设置边框的线宽
hold off;
