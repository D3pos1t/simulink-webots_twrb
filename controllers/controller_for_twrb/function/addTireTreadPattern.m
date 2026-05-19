% 添加简单的轮胎花纹效果
function points = addTireTreadPattern(points, R, depth, pattern_density)
    % depth: 花纹深度 (米)
    % pattern_density: 花纹密度 (点数/弧度)
    
    for i = 1:size(points,2)
        point = points(:,i);
        r = norm(point(1:2)); % 径向距离
        
        % 只在外层添加花纹
        if r > R*0.95
            angle = atan2(point(2), point(1));
            
            % 根据角度创建花纹 (正弦波模式)
            pattern_offset = depth * sin(angle * pattern_density);
            
            % 沿径向向内偏移
            direction = point(1:2)/r;
            points(1:2,i) = point(1:2) + pattern_offset * direction;
        end
    end
end

% 使用示例 (2mm深花纹，每弧度4个周期)
