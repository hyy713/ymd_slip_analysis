function d = data()
%DATA 读取 YMD 项目的车辆参数数据库。
%
% 输出：
%   d - 车辆参数结构体，字段名与 data/susp_database.csv 的列名一致。

csvPath = findProjectFile(fullfile('data', 'susp_database.csv'));
if ~isfile(csvPath)
    error('data:MissingDatabase', '未找到车辆参数数据库文件: %s', csvPath);
end

T = readtable(csvPath);
for i = 1:numel(T.Properties.VariableNames)
    d.(T.Properties.VariableNames{i}) = T{1, i};
end
end

function path = findProjectFile(relativePath)
baseDir = fileparts(mfilename('fullpath'));
candidates = {
    fullfile(baseDir, relativePath)
    fullfile(baseDir, '..', relativePath)
    fullfile(baseDir, '..', '..', relativePath)
    };
path = candidates{1};
for i = 1:numel(candidates)
    if isfile(candidates{i})
        path = candidates{i};
        return;
    end
end
end
