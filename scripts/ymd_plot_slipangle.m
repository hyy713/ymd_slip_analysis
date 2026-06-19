%% 散点图 — 侧向加速度/横摆力矩 vs 侧偏角（固定方向盘转角，扫掠质心侧偏角 β）
clear; close all;

%% 参数设置
Vx     = 10;                                              % 纵向速度 (m/s)
Sw_vec = linspace(-pi/5, pi/5, 11);                        % 方向盘转角 (rad)，从-90°到90°取21个值
beta_vec = linspace(-pi/25, pi/25, 10);                   % 质心侧偏角 (rad)
R     = 0;                                               % 转弯半径 (m)，极大值使 r≈0，消除左右不对称
iter   = 2;                                              % 最大迭代次数

%% 计算
M     = zeros(length(Sw_vec), length(beta_vec));
latg  = zeros(length(Sw_vec), length(beta_vec));
alpha = zeros(length(Sw_vec), length(beta_vec));  % 存储前轴平均侧偏角

total = length(Sw_vec) * length(beta_vec);
wb = waitbar(0, '计算中... 0%');
cnt = 0;

for k = 1:length(Sw_vec)
    for i = 1:length(beta_vec)
        [yaw, fourwheel_angle] = mainmeasure(Vx, beta_vec(i), Sw_vec(k), R, iter);
        M(k,i)    = yaw.M;
        latg(k,i) = yaw.latg;
        alpha(k,i) = (fourwheel_angle.FL + fourwheel_angle.FR) / 2;

        cnt = cnt + 1;
        pct = floor(100 * cnt / total);
        waitbar(cnt / total, wb, sprintf('计算中... %d%%', pct));
    end
end

close(wb);

%% 绘图设置
Sw_deg = rad2deg(Sw_vec);
nSw    = length(Sw_vec);
cmap   = repmat([0.05, 0.15, 0.55], nSw, 1);  % 深蓝
markList = {'o', 's', '^', 'd', 'v', 'p', 'h', '*', 'x', '+'};

%% 合并图: 两组曲线绘制在同一坐标系中
beta_deg = rad2deg(beta_vec);
nBeta    = length(beta_vec);
cmap_beta = repmat([0.55, 0.08, 0.08], nBeta, 1);  % 深红

figure('Position', [100, 100, 750, 550]);
hold on;

% --- 第1组: 固定 Sw，扫掠 β（实线） ---
h1 = gobjects(nSw, 1);
for k = 1:nSw
    mk = markList{mod(k-1, length(markList)) + 1};
    plot(latg(k,:), M(k,:), '-', 'Color', cmap(k,:), 'LineWidth', 1.2);
    scatter(latg(k,:), M(k,:), 15, mk, ...
        'MarkerEdgeColor', cmap(k,:), 'MarkerFaceColor', cmap(k,:), ...
        'MarkerFaceAlpha', 0.6, 'LineWidth', 0.8);
end
% 创建图例条目（只取第一条曲线为代表）
h1(1) = plot(NaN, NaN, '-k', 'LineWidth', 1.5);
h1(2) = plot(NaN, NaN, '--k', 'LineWidth', 1.5);

% --- 第2组: 固定 β，扫掠 Sw（虚线） ---
for i = 1:nBeta
    mk = markList{mod(i-1, length(markList)) + 1};
    plot(latg(:,i), M(:,i), '--', 'Color', cmap_beta(i,:), 'LineWidth', 1.5);
    scatter(latg(:,i), M(:,i), 20, mk, ...
        'MarkerEdgeColor', cmap_beta(i,:), 'MarkerFaceColor', cmap_beta(i,:), ...
        'MarkerFaceAlpha', 0.6, 'LineWidth', 0.8);
end

plot(xlim, [0, 0], 'k:', 'LineWidth', 0.8);
hold off;
xlabel('侧向加速度 a_y (m/s^2)', 'FontSize', 12);
ylabel('横摆力矩 M (N·m)', 'FontSize', 12);
title('横摆力矩 vs 侧向加速度', 'FontSize', 13);
legend([h1(1), h1(2)], ...
    '固定 Sw，扫掠 β', '固定 β，扫掠 Sw', ...
    'Location', 'best');
grid on; box on;
set(gca, 'FontSize', 11);


