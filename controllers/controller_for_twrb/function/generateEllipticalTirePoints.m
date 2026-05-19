function points = generateEllipticalTirePoints(R, W, a, b, n_circ, n_rad)
    % 生成椭圆截面摩托车轮胎点云
    % R: 轮胎半径, W: 轮胎宽度, a: 椭圆长半轴, b: 椭圆短半轴
    % n_circ: 圆周方向点数, n_rad: 径向方向点数
    
    points = [];
    theta = linspace(0, 2*pi, n_circ);
    phi = linspace(-pi/2, pi/2, n_rad); % 只生成上半椭圆
    
    for i = 1:n_circ
        for j = 1:n_rad
            % 椭圆参数方程
            z = b * sin(phi(j));
            r_local = a * cos(phi(j));
            
            % 转换为3D坐标
            x = (R + r_local) * cos(theta(i));
            y = (R + r_local) * sin(theta(i));
           
            
            points = [points; x, y, z];
        end
    end
    
    points = points';
end

