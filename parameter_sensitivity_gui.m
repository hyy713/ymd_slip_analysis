function parameter_sensitivity_gui()
%PARAMETER_SENSITIVITY_GUI 最大侧向加速度点横摆力矩敏感度分析 GUI。
%
% 这个界面按“实际参数值”定义扫描范围，不再用统一比例定义。

ymd_setup();
baseCar = data();
paramNames = defaultGuiParameterList(baseCar);
paramConfig = buildParamConfig(baseCar, paramNames);

fig = uifigure('Name', 'YMD 敏感度分析 - 实际值范围', ...
    'Position', [80, 80, 1280, 760]);

mainGrid = uigridlayout(fig, [1, 2]);
mainGrid.ColumnWidth = {560, '1x'};
mainGrid.RowHeight = {'1x'};
mainGrid.Padding = [12 12 12 12];
mainGrid.ColumnSpacing = 12;

left = uipanel(mainGrid, 'Title', '分析设置');
leftGrid = uigridlayout(left, [13, 2]);
leftGrid.ColumnWidth = {130, '1x'};
leftGrid.RowHeight = {260, 24, 24, 24, 24, 24, 24, 24, 24, 30, 30, 80, '1x'};
leftGrid.Padding = [10 10 10 10];

paramTable = uitable(leftGrid, ...
    'Data', paramConfig, ...
    'ColumnEditable', [true false true true true], ...
    'ColumnName', {'Use','Parameter','MinValue','MaxValue','Points'});
paramTable.Layout.Row = 1;
paramTable.Layout.Column = [1 2];

addLabel(leftGrid, 2, '速度 Vx [m/s]');
vxField = uieditfield(leftGrid, 'numeric', 'Value', 10, 'Limits', [0.1 Inf]);
vxField.Layout.Row = 2; vxField.Layout.Column = 2;

addLabel(leftGrid, 3, 'Sw 下限 [deg]');
swMin = uieditfield(leftGrid, 'numeric', 'Value', -36);
swMin.Layout.Row = 3; swMin.Layout.Column = 2;

addLabel(leftGrid, 4, 'Sw 上限 [deg]');
swMax = uieditfield(leftGrid, 'numeric', 'Value', 36);
swMax.Layout.Row = 4; swMax.Layout.Column = 2;

addLabel(leftGrid, 5, 'Sw 点数');
swN = uieditfield(leftGrid, 'numeric', 'Value', 3, 'RoundFractionalValues', 'on', 'Limits', [2 101]);
swN.Layout.Row = 5; swN.Layout.Column = 2;

addLabel(leftGrid, 6, 'Beta 下限 [deg]');
betaMin = uieditfield(leftGrid, 'numeric', 'Value', -7.2);
betaMin.Layout.Row = 6; betaMin.Layout.Column = 2;

addLabel(leftGrid, 7, 'Beta 上限 [deg]');
betaMax = uieditfield(leftGrid, 'numeric', 'Value', 7.2);
betaMax.Layout.Row = 7; betaMax.Layout.Column = 2;

addLabel(leftGrid, 8, 'Beta 点数');
betaN = uieditfield(leftGrid, 'numeric', 'Value', 3, 'RoundFractionalValues', 'on', 'Limits', [2 101]);
betaN.Layout.Row = 8; betaN.Layout.Column = 2;

addLabel(leftGrid, 9, '迭代次数');
iterField = uieditfield(leftGrid, 'numeric', 'Value', 10, 'RoundFractionalValues', 'on', 'Limits', [1 500]);
iterField.Layout.Row = 9; iterField.Layout.Column = 2;

runButton = uibutton(leftGrid, 'push', 'Text', '运行敏感度分析', ...
    'ButtonPushedFcn', @runAnalysis);
runButton.Layout.Row = 10; runButton.Layout.Column = [1 2];

openButton = uibutton(leftGrid, 'push', 'Text', '在 MATLAB 中打开结果变量', ...
    'ButtonPushedFcn', @openResultTable);
openButton.Layout.Row = 11; openButton.Layout.Column = [1 2];
openButton.Enable = 'off';

statusBox = uitextarea(leftGrid, 'Editable', 'off');
statusBox.Layout.Row = 12;
statusBox.Layout.Column = [1 2];
statusBox.Value = {'等待运行。请在表格中用实际参数值设置 MinValue / MaxValue。'};

right = uipanel(mainGrid, 'Title', '结果');
rightGrid = uigridlayout(right, [2, 1]);
rightGrid.RowHeight = {110, '1x'};
rightGrid.Padding = [10 10 10 10];

summaryText = uitextarea(rightGrid, 'Editable', 'off');
summaryText.Value = {
    '说明：'
    '1. Use=true 的参数会参与分析。'
    '2. MinValue / MaxValue 是实际参数值，不是比例。'
    '3. 每个参数值下，会在 Sw × Beta 网格中寻找最大侧向加速度点。'
    '4. 汇总表敏感度是最大侧向加速度点横摆力矩对参数变化的敏感度。'
    };

resultTable = uitable(rightGrid);
resultTable.Data = table();

lastResult = [];

    function runAnalysis(~, ~)
        try
            cfg = paramTable.Data;
            selectedRows = find(cfg.Use);
            if isempty(selectedRows)
                uialert(fig, '至少选择一个车辆参数。', '参数为空');
                return;
            end

            sweepValues = struct();
            selectedParams = cell(numel(selectedRows), 1);
            for ii = 1:numel(selectedRows)
                row = selectedRows(ii);
                name = char(cfg.Parameter(row));
                minVal = cfg.MinValue(row);
                maxVal = cfg.MaxValue(row);
                nVal = round(cfg.Points(row));

                if ~isfinite(minVal) || ~isfinite(maxVal) || maxVal <= minVal
                    error('参数 %s 的 MaxValue 必须大于 MinValue。', name);
                end
                if nVal < 2
                    error('参数 %s 的 Points 至少为 2。', name);
                end

                selectedParams{ii} = name;
                sweepValues.(name) = linspace(minVal, maxVal, nVal);
            end

            if swMax.Value <= swMin.Value
                uialert(fig, 'Sw 上限必须大于 Sw 下限。', 'Sw 范围错误');
                return;
            end
            if betaMax.Value <= betaMin.Value
                uialert(fig, 'Beta 上限必须大于 Beta 下限。', 'Beta 范围错误');
                return;
            end

            runButton.Enable = 'off';
            openButton.Enable = 'off';
            statusBox.Value = {'正在计算，请等待...'};
            drawnow;

            swVec = deg2rad(linspace(swMin.Value, swMax.Value, swN.Value));
            betaVec = deg2rad(linspace(betaMin.Value, betaMax.Value, betaN.Value));

            lastResult = parameter_sensitivity( ...
                'Parameters', selectedParams, ...
                'SweepValues', sweepValues, ...
                'Vx', vxField.Value, ...
                'SwVec', swVec, ...
                'BetaVec', betaVec, ...
                'MaxIter', iterField.Value, ...
                'MakePlot', true);

            resultTable.Data = lastResult.summary;
            summaryText.Value = {
                sprintf('基准最大侧向加速度: %.4f m/s^2', lastResult.baseline.MaxLatAccel_mps2)
                sprintf('基准最大侧向加速度点横摆力矩: %.4f N*m', lastResult.baseline.YawMomentAtMaxLatAccel_Nm)
                sprintf('基准点 Sw: %.3f deg', rad2deg(lastResult.baseline.SwAtMaxLatAccel_rad))
                sprintf('基准点 Beta: %.3f deg', rad2deg(lastResult.baseline.BetaAtMaxLatAccel_rad))
                sprintf('结果目录: %s', lastResult.outputDir)
                };
            statusBox.Value = {
                '计算完成。'
                '已导出 vehicle_parameter_sensitivity.csv'
                '已导出 vehicle_parameter_sensitivity_sweep.csv'
                };
            openButton.Enable = 'on';
        catch ME
            statusBox.Value = {'计算失败：', ME.message};
            uialert(fig, ME.message, '计算失败');
        end
        runButton.Enable = 'on';
    end

    function openResultTable(~, ~)
        if isempty(lastResult)
            return;
        end
        assignin('base', 'ymd_sensitivity_result', lastResult);
        openvar('ymd_sensitivity_result');
    end
end

function addLabel(grid, row, text)
label = uilabel(grid, 'Text', text);
label.Layout.Row = row;
label.Layout.Column = 1;
end

function params = defaultGuiParameterList(baseCar)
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
params = params(isfield(baseCar, params));
end

function cfg = buildParamConfig(baseCar, paramNames)
n = numel(paramNames);
use = true(n, 1);
param = strings(n, 1);
minValue = zeros(n, 1);
maxValue = zeros(n, 1);
points = 5 * ones(n, 1);

for i = 1:n
    name = paramNames{i};
    baseValue = baseCar.(name);
    param(i) = string(name);
    minValue(i) = defaultMinValue(name, baseValue);
    maxValue(i) = defaultMaxValue(name, baseValue);
end

cfg = table(use, param, minValue, maxValue, points, ...
    'VariableNames', {'Use','Parameter','MinValue','MaxValue','Points'});
end

function value = defaultMinValue(name, baseValue)
value = 0.5 * baseValue;
if strcmp(name, 'frontAxleLoadRatio')
    value = max(value, 0.05);
elseif baseValue > 0
    value = max(value, eps);
end
end

function value = defaultMaxValue(name, baseValue)
value = 1.5 * baseValue;
if strcmp(name, 'frontAxleLoadRatio')
    value = min(value, 0.95);
end
end
