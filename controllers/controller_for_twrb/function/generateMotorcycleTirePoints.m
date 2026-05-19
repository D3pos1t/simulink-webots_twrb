function points = generateRealisticTirePoints(R, W, crown_radius, side_radius, n_circ, n_radial)
    % R: 轮胎半径 (轮毂中心到地面距离)
    % W: 轮胎宽度
    % crown_radius: 胎冠截面半径
    % side_radius: 胎侧截面半径
    % n_circ: 圆周方向点数
    % n_radial: 径向方向点数
    
    points = [];
    
    % 1. 计算胎冠和胎侧分界点
    alpha = asin(W/(2*(crown_radius + side_radius)));
    crown_width = 2 * crown_radius * sin(alpha);
    side_width = (W - crown_width)/2;
    
    % 2. 圆周方向角度
    theta = linspace(0, 2*pi, n_circ);
    
    % 3. 径向方向采样（从轮毂到胎面）
    radial_fraction = linspace(0, 1, n_radial).^0.7; % 非线性采样
    
    for i = 1:n_circ
        for k = 1:n_radial
            r_frac = radial_fraction(k);
            
            % 胎冠区域（中心部分）
            for j = 1:floor(n_radial/3)
                s = linspace(-alpha, alpha, floor(n_radial/3));
                phi = s(j);
                
                % 当前径向位置的实际半径
                current_r = R * r_frac + crown_radius * (1 - r_frac);
                
                x = current_r * cos(theta(i)) - crown_radius * cos(phi) * cos(theta(i)) * r_frac;
                y = current_r * sin(theta(i)) - crown_radius * cos(phi) * sin(theta(i)) * r_frac;
                z = crown_radius * sin(phi) * r_frac;
                points = [points; x, y, z];
            end
            
            % 胎侧区域（两侧）
            for m = 1:ceil(n_radial/3)
                % 左侧胎侧
                t = linspace(0, 1, ceil(n_radial/3));
                beta = t(m) * pi/2;
                
                current_r = R * r_frac + side_radius * (1 - r_frac);
      
                x_left = current_r * cos(theta(i)) + side_radius * sin(beta) * cos(theta(i) + pi) * r_frac;
                y_left = current_r * sin(theta(i)) + side_radius * sin(beta) * sin(theta(i) + pi) * r_frac;
                z_left = crown_width/2 + side_radius * (1 - cos(beta)) * r_frac;
                points = [points; x_left, y_left, z_left];
                
                % 右侧胎侧
                x_right = current_r * cos(theta(i)) + side_radius * sin(beta) * cos(theta(i)) * r_frac;
                y_right = current_r * sin(theta(i)) + side_radius * sin(beta) * sin(theta(i)) * r_frac;
                z_right = -crown_width/2 - side_radius * (1 - cos(beta)) * r_frac;
                points = [points; x_right, y_right, z_right];
            end
        end
    end
    
    % 转换为列向量
    points = points';
end