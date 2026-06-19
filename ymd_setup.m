function projectRoot = ymd_setup()
%YMD_SETUP 配置 YMD 项目的 MATLAB 路径。
%
% 从项目根目录或任意子目录运行本函数后，可以直接调用：
%   mainmeasure
%   ymd_plot_slipangle
%   parameter_sensitivity
%   latforce

projectRoot = fileparts(mfilename('fullpath'));
addpath(projectRoot);
addpath(fullfile(projectRoot, 'core'));
addpath(fullfile(projectRoot, 'vehicle'));
addpath(fullfile(projectRoot, 'tire'));
addpath(fullfile(projectRoot, 'analysis'));
addpath(fullfile(projectRoot, 'scripts'));
end
