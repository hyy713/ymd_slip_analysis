%% 黑色背景 + 白色线图 — 横摆力矩 vs 侧向加速度（变速度 → 视频）
clear; close all;

%% 参数设置
Vx_vec   = 5:2:40;                                       % 速度 5~40 (m/s)，步长2
Sw_vec   = linspace(-pi/5, pi/5, 11);
beta_vec = linspace(-pi/25, pi/25, 20);
R     = 0;
iter   = 2;

nSw    = length(Sw_vec);
nBeta  = length(beta_vec);
nVx    = length(Vx_vec);
markList = {'o', 's', '^', 'd', 'v', 'p', 'h', '*', 'x', '+'};

%% 创建输出文件夹
outDir = 'frames';
if ~exist(outDir, 'dir'), mkdir(outDir); end

%% 预计算：遍历所有速度，获取全局统一的坐标轴范围
fprintf('预计算坐标轴范围...\n');
latg_all = [];
M_all    = [];
for v_idx = 1:nVx
    Vx = Vx_vec(v_idx);
    M_tmp    = zeros(nSw, nBeta);
    latg_tmp = zeros(nSw, nBeta);
    for k = 1:nSw
        for i = 1:nBeta
            [yaw, ~] = mainmeasure(Vx, beta_vec(i), Sw_vec(k), R, iter);
            M_tmp(k,i)    = yaw.M;
            latg_tmp(k,i) = yaw.latg;
        end
    end
    latg_all = [latg_all; latg_tmp(:)];
    M_all    = [M_all;    M_tmp(:)];
end
x_lim = [min(latg_all), max(latg_all)];
y_lim = [min(M_all),    max(M_all)];
% 稍微留边距
x_lim = x_lim + [-0.05, 0.05] * range(x_lim);
y_lim = y_lim + [-0.05, 0.05] * range(y_lim);

wb = waitbar(0, '生成图片中... 0%');

%% 逐速度计算 + 绘图 + 保存
for v_idx = 1:nVx
    Vx = Vx_vec(v_idx);

    % —— 计算 ——
    M    = zeros(nSw, nBeta);
    latg = zeros(nSw, nBeta);

    for k = 1:nSw
        for i = 1:nBeta
            [yaw, ~] = mainmeasure(Vx, beta_vec(i), Sw_vec(k), R, iter);
            M(k,i)    = yaw.M;
            latg(k,i) = yaw.latg;
        end
    end

    % —— 绘图 ——
    figure('Position', [100, 100, 750, 550], 'Color', 'k', 'Visible', 'off');
    hold on;

    for k = 1:nSw
        mk = markList{mod(k-1, length(markList)) + 1};
        plot(latg(k,:), M(k,:), '-', 'Color', [1,1,1], 'LineWidth', 1.2);
        scatter(latg(k,:), M(k,:), 15, mk, ...
            'MarkerEdgeColor', [1,1,1], 'MarkerFaceColor', [1,1,1], ...
            'MarkerFaceAlpha', 0.5, 'LineWidth', 0.6);
    end

    for i = 1:nBeta
        mk = markList{mod(i-1, length(markList)) + 1};
        plot(latg(:,i), M(:,i), '-', 'Color', [1,1,1], 'LineWidth', 1.5);
        scatter(latg(:,i), M(:,i), 20, mk, ...
            'MarkerEdgeColor', [1,1,1], 'MarkerFaceColor', [1,1,1], ...
            'MarkerFaceAlpha', 0.5, 'LineWidth', 0.6);
    end

    plot(xlim, [0, 0], ':', 'Color', [1,1,1]*0.4, 'LineWidth', 0.8);

    % 图例句柄
    h_leg(1) = plot(NaN, NaN, '-', 'Color', [1,1,1], 'LineWidth', 1.5);
    h_leg(2) = plot(NaN, NaN, '-', 'Color', [1,1,1], 'LineWidth', 1.5);
    hold off;

    % 坐标轴标签
    xlabel('侧向加速度 a_y (m/s^2)', 'FontSize', 13, 'Color', 'w', 'FontWeight', 'bold');
    ylabel('横摆力矩 M (N·m)', 'FontSize', 13, 'Color', 'w', 'FontWeight', 'bold');
    title(sprintf('横摆力矩 vs 侧向加速度  (Vx = %d m/s)', Vx), ...
        'FontSize', 14, 'Color', 'w', 'FontWeight', 'bold');

    % 固定坐标轴范围，保证所有图片比例一致
    xlim(x_lim);
    ylim(y_lim);

    % 坐标轴样式
    set(gca, 'Color', 'k', 'XColor', 'w', 'YColor', 'w', ...
        'GridColor', 'w', 'GridAlpha', 0.2, ...
        'LineWidth', 1.2, 'TickDir', 'out', ...
        'Box', 'on', 'FontSize', 11, 'FontWeight', 'bold');

    % —— 在曲线上标注数值 ——
    % 在固定Sw的第1、6、11条曲线的末端标注 (ay, M)
    sw_label_idx = [1, round(nSw/2), nSw];
    for li = 1:length(sw_label_idx)
        k = sw_label_idx(li);
        x_val = latg(k, end);
        y_val = M(k, end);
        str = sprintf('(%.1f, %.0f)', x_val, y_val);
        text(x_val, y_val, ['  ' str], ...
            'Color', [1,1,1], 'FontSize', 8, ...
            'HorizontalAlignment', 'left', 'VerticalAlignment', 'bottom');
    end

    % 在固定β的第1、10、20条曲线的末端标注 (ay, M)
    beta_label_idx = [1, round(nBeta/2), nBeta];
    for li = 1:length(beta_label_idx)
        i = beta_label_idx(li);
        x_val = latg(end, i);
        y_val = M(end, i);
        str = sprintf('(%.1f, %.0f)', x_val, y_val);
        text(x_val, y_val, ['  ' str], ...
            'Color', [1,1,1]*0.75, 'FontSize', 8, ...
            'HorizontalAlignment', 'left', 'VerticalAlignment', 'top');
    end

    legend(h_leg, {'固定 Sw，扫掠 β', '固定 β，扫掠 Sw'}, ...
        'Location', 'best', 'TextColor', 'w', 'Color', 'none', ...
        'FontSize', 10, 'FontWeight', 'bold');
    grid on;

    % —— 保存图片 ——
    fname = fullfile(outDir, sprintf('Vx_%02d.png', Vx));
    exportgraphics(gcf, fname, 'Resolution', 150);
    close(gcf);

    % 进度
    pct = floor(100 * v_idx / nVx);
    waitbar(v_idx / nVx, wb, sprintf('生成图片中... %d%%', pct));
end

close(wb);

%% 合成视频
fprintf('正在合成视频...\n');
vidFile = 'output.mp4';
vw = VideoWriter(vidFile, 'MPEG-4');
vw.FrameRate = 2;   % 每秒2帧
vw.Quality = 95;
open(vw);

for v_idx = 1:nVx
    Vx = Vx_vec(v_idx);
    fname = fullfile(outDir, sprintf('Vx_%02d.png', Vx));
    img = imread(fname);
    writeVideo(vw, img);
end

close(vw);
fprintf('视频已保存至: %s\n', vidFile);

%% 清理临时图片（取消注释可删除 frames 文件夹）
% rmdir(outDir, 's');
