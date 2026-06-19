function result = vehicle_parameter_sensitivity(varargin)
%VEHICLE_PARAMETER_SENSITIVITY 最大侧向加速度点的横摆力矩敏感度分析。
%
% 对每个车辆参数做 50%~150% 扫描。每一个参数取值下，先在
% SwVec × BetaVec 网格中寻找最大侧向加速度点，然后记录该点的横摆力矩。
%
% 汇总敏感度定义为：
%   S = 横摆力矩变化百分比 / 参数变化百分比
%
% 默认按比例生成扫描值；也可以用 SweepValues 按实际参数值扫描。

p = inputParser;
addParameter(p, 'Parameters', defaultParameterList(), @(x) iscellstr(x) || isstring(x));
addParameter(p, 'SweepScale', [0.50 0.75 1.00 1.25 1.50], @(x) isnumeric(x) && isvector(x) && numel(x) >= 2);
addParameter(p, 'SweepValues', struct(), @(x) isstruct(x));
addParameter(p, 'Vx', 10, @(x) isnumeric(x) && isscalar(x));
addParameter(p, 'SwVec', linspace(-pi/5, pi/5, 3), @(x) isnumeric(x) && isvector(x));
addParameter(p, 'BetaVec', linspace(-pi/25, pi/25, 3), @(x) isnumeric(x) && isvector(x));
addParameter(p, 'R', 0, @(x) isnumeric(x) && isscalar(x));
addParameter(p, 'MaxIter', 20, @(x) isnumeric(x) && isscalar(x));
addParameter(p, 'OutputDir', 'sensitivity_output', @(x) ischar(x) || isstring(x));
addParameter(p, 'MakePlot', true, @(x) islogical(x) || isnumeric(x));
parse(p, varargin{:});
opts = p.Results;
opts.Parameters = cellstr(opts.Parameters);
opts.SweepScale = sort(opts.SweepScale(:)');
opts.SwVec = opts.SwVec(:)';
opts.BetaVec = opts.BetaVec(:)';
opts.OutputDir = char(opts.OutputDir);

baseCar = data();
baseline = evaluateMaxLatAccelPoint(baseCar, opts);
baseM = baseline.YawMomentAtMaxLatAccel_Nm;
baseAy = baseline.MaxLatAccel_mps2;

n = numel(opts.Parameters);
summaryRows = cell(n, 1);
scanRows = {};

for i = 1:n
    name = opts.Parameters{i};
    if ~isfield(baseCar, name)
        error('vehicle_parameter_sensitivity:UnknownParameter', ...
            '车辆参数 %s 不存在于 susp_database.csv。', name);
    end

    baseValue = baseCar.(name);
    [values, valueSource] = parameterSweepValues(name, baseValue, opts);
    scales = values ./ max(abs(baseValue), eps);
    maxAy = zeros(numel(values), 1);
    momentAtMaxAy = zeros(numel(values), 1);

    for j = 1:numel(values)
        car = baseCar;
        car.(name) = values(j);

        point = evaluateMaxLatAccelPoint(car, opts);
        maxAy(j) = point.MaxLatAccel_mps2;
        momentAtMaxAy(j) = point.YawMomentAtMaxLatAccel_Nm;

        scanRows(end+1, :) = {string(name), baseValue, scales(j), values(j), ...
            point.MaxLatAccel_mps2, point.YawMomentAtMaxLatAccel_Nm, ...
            point.SwAtMaxLatAccel_rad, point.BetaAtMaxLatAccel_rad, ...
            (point.MaxLatAccel_mps2 - baseAy) / max(abs(baseAy), eps), ...
            (point.YawMomentAtMaxLatAccel_Nm - baseM) / max(abs(baseM), eps)}; %#ok<AGROW>
    end

    lowIdx = 1;
    highIdx = numel(scales);
    dParamFrac = (values(highIdx) - values(lowIdx)) / max(abs(baseValue), eps);
    S_M = ((momentAtMaxAy(highIdx) - momentAtMaxAy(lowIdx)) / max(abs(baseM), eps)) / dParamFrac;
    S_AyMax = ((maxAy(highIdx) - maxAy(lowIdx)) / max(abs(baseAy), eps)) / dParamFrac;

    summaryRows{i} = table(string(name), baseValue, scales(lowIdx), scales(highIdx), ...
        values(lowIdx), values(highIdx), string(valueSource), maxAy(lowIdx), maxAy(highIdx), ...
        momentAtMaxAy(lowIdx), momentAtMaxAy(highIdx), S_M, S_AyMax, ...
        'VariableNames', {'Parameter','BaseValue','LowScale','HighScale', ...
        'LowValue','HighValue','SweepSource','MaxLatAccelLow_mps2','MaxLatAccelHigh_mps2', ...
        'YawMomentAtMaxLatAccelLow_Nm','YawMomentAtMaxLatAccelHigh_Nm', ...
        'YawMomentAtMaxLatAccelSensitivity','MaxLatAccelSensitivity'});
end

summary = vertcat(summaryRows{:});
scan = cell2table(scanRows, 'VariableNames', {'Parameter','BaseValue','Scale','Value', ...
    'MaxLatAccel_mps2','YawMomentAtMaxLatAccel_Nm','SwAtMaxLatAccel_rad', ...
    'BetaAtMaxLatAccel_rad','MaxLatAccelChangeFrac','YawMomentAtMaxLatAccelChangeFrac'});

projectRoot = fileparts(fileparts(mfilename('fullpath')));
outDir = fullfile(projectRoot, opts.OutputDir);
if ~exist(outDir, 'dir')
    mkdir(outDir);
end
writetable(summary, fullfile(outDir, 'vehicle_parameter_sensitivity.csv'));
writetable(scan, fullfile(outDir, 'vehicle_parameter_sensitivity_sweep.csv'));

result = struct();
result.options = opts;
result.baseline = baseline;
result.summary = summary;
result.scan = scan;
result.outputDir = outDir;

if opts.MakePlot
    plotSensitivity(summary, scan, baseline, outDir);
end
end

function point = evaluateMaxLatAccelPoint(car, opts)
bestAy = -inf;
point = struct('MaxLatAccel_mps2', NaN, 'YawMomentAtMaxLatAccel_Nm', NaN, ...
    'SwAtMaxLatAccel_rad', NaN, 'BetaAtMaxLatAccel_rad', NaN);

for k = 1:numel(opts.SwVec)
    for i = 1:numel(opts.BetaVec)
        yaw = mainmeasure(opts.Vx, opts.BetaVec(i), opts.SwVec(k), opts.R, opts.MaxIter, car);
        if yaw.latg > bestAy
            bestAy = yaw.latg;
            point.MaxLatAccel_mps2 = yaw.latg;
            point.YawMomentAtMaxLatAccel_Nm = yaw.M;
            point.SwAtMaxLatAccel_rad = opts.SwVec(k);
            point.BetaAtMaxLatAccel_rad = opts.BetaVec(i);
        end
    end
end
end

function params = defaultParameterList()
params = { ...
    'wheelbase', ...
    'frontTrackWidth', ...
    'rearTrackWidth', ...
    'ackermannRate', ...
    'sprungMass', ...
    'unsprungmass', ...
    'frontRollStiffness', ...
    'rearRollStiffness', ...
    'frontRollCenterHeight', ...
    'rearRollCenterHeight', ...
    'cogHeight', ...
    'frontAxleLoadRatio'};
end

function [values, source] = parameterSweepValues(name, baseValue, opts)
if isfield(opts.SweepValues, name)
    values = opts.SweepValues.(name);
    source = 'value';
else
    values = baseValue .* opts.SweepScale;
    source = 'scale';
end

values = values(:);
values = sort(values(isfinite(values)));
if strcmp(name, 'frontAxleLoadRatio')
    keep = values >= 0.05 & values <= 0.95;
    values = values(keep);
end
if any(strcmp(name, {'wheelbase','frontTrackWidth','rearTrackWidth', ...
        'sprungMass','unsprungmass','frontRollStiffness','rearRollStiffness', ...
        'frontRollCenterHeight','rearRollCenterHeight','cogHeight'}))
    values = values(values > 0);
end

if numel(values) < 2
    error('vehicle_parameter_sensitivity:NoValidSweepValue', ...
        '参数 %s 的扫描实际值不足 2 个合法点。', name);
end
end

function plotSensitivity(summary, scan, baseline, outDir)
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 1300, 760]);

subplot(2,2,1);
bar(categorical(summary.Parameter), summary.YawMomentAtMaxLatAccelSensitivity);
grid on;
ylabel('Sensitivity [-]');
title(sprintf('M at max ay sensitivity, baseline M %.2f N*m', baseline.YawMomentAtMaxLatAccel_Nm));
xtickangle(45);

subplot(2,2,2);
bar(categorical(summary.Parameter), summary.MaxLatAccelSensitivity);
grid on;
ylabel('Sensitivity [-]');
title(sprintf('Max ay sensitivity, baseline %.3f m/s^2', baseline.MaxLatAccel_mps2));
xtickangle(45);

subplot(2,2,3);
hold on; grid on;
params = unique(scan.Parameter, 'stable');
for i = 1:numel(params)
    d = scan(scan.Parameter == params(i), :);
    plot(d.Scale, d.YawMomentAtMaxLatAccel_Nm, '-o', 'DisplayName', char(params(i)));
end
xlabel('Scale to base value [-]');
ylabel('M at max ay [N*m]');
title('Yaw moment at maximum lateral acceleration');
legend('Location', 'eastoutside');

subplot(2,2,4);
hold on; grid on;
for i = 1:numel(params)
    d = scan(scan.Parameter == params(i), :);
    plot(d.Scale, d.MaxLatAccel_mps2, '-o', 'DisplayName', char(params(i)));
end
xlabel('Scale to base value [-]');
ylabel('Max ay [m/s^2]');
title('Maximum lateral acceleration');

exportgraphics(fig, fullfile(outDir, 'vehicle_parameter_sensitivity.png'), 'Resolution', 180);
savefig(fig, fullfile(outDir, 'vehicle_parameter_sensitivity.fig'));
close(fig);
end
