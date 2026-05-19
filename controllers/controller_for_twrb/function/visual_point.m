function visual_point(points)
    scatter3(points(1,:), points(2,:), points(3,:), 10, 'filled');
    axis equal;
    xlabel('X'); ylabel('Y'); zlabel('Z');
    title('摩托车轮胎点云');
    grid on;
    rotate3d on;
    
    % 添加轮胎轮廓
    hold on;
    [X,Z,Y] = cylinder([0.12 0.12], 50);
    Y = Y*0.15 - 0.075;
    surf(X, Z, Y, 'FaceAlpha', 0.3, 'EdgeColor', 'none');
    hold off;
     % 添加参考平面
%     hold on;
%     [X,Y] = meshgrid(linspace(-0.4,0.4,20), linspace(-0.4,0.4,20));
%     Z = zeros(size(X))-R; % 地面位置
%     surf(X,Y,Z, 'FaceAlpha', 0.3, 'EdgeColor', 'none');
%     hold off;
end
