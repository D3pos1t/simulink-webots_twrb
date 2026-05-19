function plot_trajectories()
% 画出 generate_trajectories_arc_fixed 生成的轨迹并标注圆心与拼接点

load('trajectory_fixed.mat');
traj_circle = traj.traj_circle;
traj_s      = traj.traj_s;
traj_eight  = traj.traj_eight;

figure('Name','轨迹（修正后）','NumberTitle','off'); clf;
tiledlayout(2,2);

% 圆
nexttile;
plot(traj_circle.x, traj_circle.y,'b-','LineWidth',1.2); hold on;
plot(traj_circle.x(1),traj_circle.y(1),'ro','MarkerFaceColor','r');
axis equal; grid on;
title('圆形轨迹');

% S
nexttile;
plot(traj_s.x, traj_s.y,'g-','LineWidth',1.2); hold on;
plot(traj_s.x(1),traj_s.y(1),'ro','MarkerFaceColor','r');
axis equal; grid on;
title('S 弯轨迹（圆弧拼接）');

% 标注 S 的圆心
centers = traj_s.centers;
for i=1:size(centers,1)
    plot(centers(i,1), centers(i,2), 'kx','MarkerSize',10,'LineWidth',1.5);
    text(centers(i,1)+0.1, centers(i,2)+0.1, sprintf('C_%d',i));
    % 画出圆圈参考
    th = linspace(0,2*pi,120);
    plot(centers(i,1) + traj_s.R*cos(th), centers(i,2) + traj_s.R*sin(th), ':','Color',[0.6 0.6 0.6]);
end

% 标注拼接点（若需要）
% Find approximate join indices by checking curvature jumps (optional)
% 简单标注前后若干点：
plot(traj_s.x(1:10:end), traj_s.y(1:10:end), '.','Color',[0.2 0.6 0.2]);

% 8字
nexttile([1 2]);
plot(traj_eight.x, traj_eight.y,'m-','LineWidth',1.2); hold on;
plot(traj_eight.x(1),traj_eight.y(1),'ro','MarkerFaceColor','r');
axis equal; grid on;
title('"8" 字轨迹');
for i=1:size(traj_eight.centers,1)
    plot(traj_eight.centers(i,1), traj_eight.centers(i,2), 'kx','MarkerSize',10,'LineWidth',1.5);
    text(traj_eight.centers(i,1)+0.1, traj_eight.centers(i,2)+0.1, sprintf('C_%d',i));
    th = linspace(0,2*pi,120);
    plot(traj_eight.centers(i,1)+traj_eight.R*cos(th), traj_eight.centers(i,2)+traj_eight.R*sin(th), ':','Color',[0.6 0.6 0.6]);
end

sgtitle('轨迹（圆弧拼接-修正）');
end
