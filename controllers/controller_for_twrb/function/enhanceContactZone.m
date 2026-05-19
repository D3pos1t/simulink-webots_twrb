% 在可能接触地面的区域增加点密度
function points = enhanceContactZone(points, R, contact_angle_range)
    % 识别底部区域 (接触区)
    contact_points = [];
    for i = 1:size(points, 2)
        point = points(:, i);
        angle_from_bottom = atan2(point(2), point(1));
        height_ratio = norm(point)/R;
        
        % 检查是否在接触角度范围内且接近轮胎外缘
        if (abs(angle_from_bottom) < contact_angle_range || ...
           abs(angle_from_bottom - pi) < contact_angle_range) && ...
           height_ratio > 0.95
            
            contact_points = [contact_points, point];
        end
    end
    
    % 在接触区域添加中间点
    new_points = [];
    for i = 1:size(contact_points,2)-1
        p1 = contact_points(:,i);
        p2 = contact_points(:,i+1);
        mid = (p1 + p2)/2;
        new_points = [new_points, mid];
    end
    
    points = [points, new_points];
end
