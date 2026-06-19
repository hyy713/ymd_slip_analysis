# YMD 横摆力矩分析项目

本项目用于分析车辆在不同方向盘转角 `Sw` 和质心侧偏角 `beta` 下，横摆力矩 `M` 与侧向加速度 `ay` 的关系。当前轮胎模型已经从原来的魔术公式替换为 Hoosier 18.0 x 7.5 10 R25B (Item 43105) 的 Unitire 工程模型。

## 快速开始

在 MATLAB 中进入项目目录并初始化路径：

```matlab
cd('D:\AAA_NUT2026\tire\round6\codex_tiremodle\ymd_slip_analysis')
ymd_setup
```

运行 YMD 扫描图：

```matlab
ymd_plot_slipangle
```

运行黑底速度扫描视频脚本：

```matlab
black_white_plot
```

运行车辆参数敏感度分析。该分析会先扫描 `SwVec × BetaVec`，找到最大侧向加速度点，再分析该点横摆力矩对车辆参数的敏感度：

```matlab
result = parameter_sensitivity();
```

打开敏感度分析 GUI：

```matlab
parameter_sensitivity_gui
```

## 项目结构

```text
ymd_slip_analysis/
  ymd_setup.m                         路径初始化
  ymd_plot_slipangle.m                顶层绘图入口
  black_white_plot.m                  顶层黑底动态图入口
  parameter_sensitivity.m             顶层敏感度分析入口
  parameter_sensitivity_gui.m         敏感度分析 GUI
  README.md                           项目总说明

  core/
    mainmeasure.m                     YMD 主计算函数
    data.m                            车辆参数读取

  vehicle/
    steer.m                           前轮转向几何
    rearsteer.m                       后轮转向相关函数
    tireangle.m                       四轮侧偏角计算
    latload.m                         四轮垂向载荷计算
    yawmeasure.m                      整车横摆力矩计算

  tire/
    latforce.m                        Unitire 轮胎模型适配器
    predict_hoosier43105_unitire.m    稳态 Unitire 预测
    simulate_hoosier43105_unitire.m   瞬态 Unitire 仿真
    unitire_output/                   已拟合轮胎参数

  analysis/
    vehicle_parameter_sensitivity.m   车辆参数敏感度分析核心函数

  scripts/
    ymd_plot_slipangle.m              原 YMD 绘图脚本
    black_white_plot.m                原黑底视频脚本

  data/
    susp_database.csv                 车辆参数数据库
```

## 核心调用关系

```text
ymd_plot_slipangle / black_white_plot
  -> mainmeasure
      -> data
      -> steer
      -> tireangle
      -> latload
      -> latforce
          -> predict_hoosier43105_unitire
      -> yawmeasure
```

`mainmeasure.m` 的常用调用：

```matlab
[yaw, angle, load, force] = mainmeasure(10, 0, 0.05, 0, 2);
```

输出中：

- `yaw.M`：横摆力矩 [N*m]
- `yaw.latg`：侧向加速度 [m/s^2]
- `angle`：四轮侧偏角
- `load`：四轮垂向载荷
- `force`：四轮轮胎力和力矩

## Unitire 轮胎模型集成

YMD 项目中的 `tire/latforce.m` 已经是 Unitire 模型适配器。上层调用方式保持不变：

```matlab
fourwheel_latforce = latforce(fourwheel_load, fourwheel_angle);
```

也可以传入滑移率、外倾角、胎压和速度：

```matlab
lat = latforce(wheelload, wheelangle, slipratio, gamma, pressure_kPa, speed_kph);
```

Unitire 模型运行文件位于：

```text
tire/predict_hoosier43105_unitire.m
tire/simulate_hoosier43105_unitire.m
tire/unitire_output/hoosier_43105_unitire_model.mat
tire/unitire_output/hoosier_43105_unitire_model.json
tire/unitire_output/hoosier_43105_unitire_model.tir
```

YMD 项目内只保留轮胎模型运行文件，不包含重新拟合工具。若需要重新拟合 Unitire 参数，请在上一级项目目录中使用原始拟合脚本。

### 轮胎模型输出

`latforce.m` 输出结构体包含：

- `Fy`：侧向力 [N]
- `Fx`：纵向力 [N]
- `Mx`：翻转力矩 [N*m]
- `My`：滚动阻力矩 [N*m]
- `Mz`：回正力矩 [N*m]
- `sumFy`：四轮侧向力总和 [N]
- `sumFx`：四轮纵向力总和 [N]

其中 `mainmeasure.m` 和 `yawmeasure.m` 主要使用 `Fy` 和 `Mz`。

### 符号约定

当前 Unitire 模型保持 TTC/Calspan 约定，也与 YMD 原始 `latforce.m` 约定一致：

- 正侧偏角 `alpha > 0` 产生负侧向力 `Fy < 0`
- 负侧偏角 `alpha < 0` 产生正侧向力 `Fy > 0`
- 正滑移率 `kappa > 0` 产生正纵向力 `Fx > 0`

## 稳态与瞬态轮胎模型

YMD 当前主流程是准稳态横摆力矩分析，因此 `latforce.m` 默认调用稳态预测：

```matlab
predict_hoosier43105_unitire(...)
```

如果要做转向阶跃、扫频或时域响应，应直接使用瞬态函数：

```matlab
simulate_hoosier43105_unitire(...)
```

瞬态函数会使用模型中的松弛长度：

```text
sigma_x ≈ 0.278 m
sigma_y ≈ 0.708 m
```

## 最大侧向加速度点横摆力矩敏感度分析

该模块回答的问题是：

> 当某个车辆参数从现有值的 50% 扫到 150% 时，车辆在可达到的最大侧向加速度工况下，横摆力矩会如何变化？

它不是固定某一个 `Sw` 和 `beta` 工况做敏感度，而是每次改变车辆参数后，重新搜索该车辆参数下的最大侧向加速度点。这样得到的横摆力矩更接近“极限横向能力附近”的横摆力矩敏感性。

分析流程如下：

1. 读取 `data/susp_database.csv` 中的基准车辆参数。
2. 对一个目标参数生成比例扫描值，默认是 `50%`、`75%`、`100%`、`125%`、`150%`。
3. 在每一个参数取值下，对 `SwVec × BetaVec` 网格逐点调用 `mainmeasure`。
4. 找到该网格中侧向加速度 `yaw.latg` 最大的点。
5. 记录该点的侧向加速度、横摆力矩、方向盘转角和质心侧偏角。
6. 用 50% 和 150% 两端点计算横摆力矩敏感度。

默认运行：

```matlab
result = parameter_sensitivity();
```

也可以使用图形界面选择参数、变化范围和搜索网格：

```matlab
parameter_sensitivity_gui
```

GUI 中可以设置：

- 需要分析的车辆参数
- 每个参数的实际值下限、实际值上限和点数
- 速度 `Vx`
- `Sw` 搜索范围和点数
- `Beta` 搜索范围和点数
- 迭代次数 `MaxIter`
- 是否生成结果图

指定扫描范围和工况：

```matlab
result = parameter_sensitivity( ...
    'SweepScale', linspace(0.5, 1.5, 9), ...
    'Vx', 10, ...
    'SwVec', linspace(-pi/5, pi/5, 11), ...
    'BetaVec', linspace(-pi/25, pi/25, 10), ...
    'MaxIter', 10);
```

如果希望直接用实际参数值定义范围，可以使用 `SweepValues`。例如只分析轴距，并把轴距从 `1.0 m` 扫到 `2.0 m`：

```matlab
sv = struct();
sv.wheelbase = linspace(1.0, 2.0, 5);

result = parameter_sensitivity( ...
    'Parameters', {'wheelbase'}, ...
    'SweepValues', sv);
```

多个参数可以分别设置不同实际值范围：

```matlab
sv = struct();
sv.wheelbase = linspace(1.0, 2.0, 5);
sv.cogHeight = linspace(0.20, 0.45, 6);

result = parameter_sensitivity( ...
    'Parameters', {'wheelbase','cogHeight'}, ...
    'SweepValues', sv);
```

只分析部分参数：

```matlab
result = parameter_sensitivity( ...
    'Parameters', {'wheelbase','cogHeight','frontAxleLoadRatio'});
```

输出文件：

```text
sensitivity_output/vehicle_parameter_sensitivity.csv
sensitivity_output/vehicle_parameter_sensitivity_sweep.csv
sensitivity_output/vehicle_parameter_sensitivity.png
sensitivity_output/vehicle_parameter_sensitivity.fig
```

命令行默认扫描范围为现有参数值的 50%、75%、100%、125%、150%。GUI 中则默认把这些比例转换为实际值显示，你可以直接修改每个参数的实际值范围。每个参数取值下，程序会先在 `SwVec × BetaVec` 网格中寻找最大侧向加速度点，然后记录该点的横摆力矩。汇总敏感度采用扫描范围两端点割线：

```text
S = 最大侧向加速度点横摆力矩变化百分比 / 参数变化百分比
```

例如 `YawMomentAtMaxLatAccelSensitivity = -1` 表示该参数增加 1% 时，最大侧向加速度点的横摆力矩约下降 1%。

### 输出表说明

`vehicle_parameter_sensitivity.csv` 是汇总表，每个参数一行：

- `Parameter`：被扫描的车辆参数名
- `BaseValue`：参数当前基准值
- `LowScale` / `HighScale`：用于汇总敏感度的低/高比例，默认 0.5 和 1.5
- `LowValue` / `HighValue`：低/高比例对应的实际参数值
- `SweepSource`：扫描来源，`scale` 表示由比例生成，`value` 表示由实际值直接指定
- `MaxLatAccelLow_mps2` / `MaxLatAccelHigh_mps2`：低/高参数值下搜索到的最大侧向加速度
- `YawMomentAtMaxLatAccelLow_Nm` / `YawMomentAtMaxLatAccelHigh_Nm`：低/高参数值下最大侧向加速度点的横摆力矩
- `YawMomentAtMaxLatAccelSensitivity`：最大侧向加速度点横摆力矩敏感度
- `MaxLatAccelSensitivity`：最大侧向加速度本身的敏感度

`vehicle_parameter_sensitivity_sweep.csv` 是完整扫描表，每个参数的每个比例一行：

- `Scale`：当前比例，例如 0.5、0.75、1.0、1.25、1.5
- `Value`：当前扫描实际参数值
- `MaxLatAccel_mps2`：该参数值下搜索到的最大侧向加速度
- `YawMomentAtMaxLatAccel_Nm`：最大侧向加速度点对应横摆力矩
- `SwAtMaxLatAccel_rad`：该点方向盘转角
- `BetaAtMaxLatAccel_rad`：该点质心侧偏角
- `MaxLatAccelChangeFrac`：相对基准最大侧向加速度的变化比例
- `YawMomentAtMaxLatAccelChangeFrac`：相对基准最大侧向加速度点横摆力矩的变化比例

### 结果解读

敏感度的符号表示变化方向：

- 正值：参数增大时，该指标倾向于增大
- 负值：参数增大时，该指标倾向于减小
- 绝对值越大：该指标对该参数越敏感

需要注意，最大侧向加速度点可能会随着参数变化而移动，即 `SwAtMaxLatAccel_rad` 和 `BetaAtMaxLatAccel_rad` 不一定保持不变。因此这里分析的是“极限点随参数变化后的结果”，不是同一个固定工况点的局部导数。

为控制运行时间，默认 `SwVec` 和 `BetaVec` 是 3×3 快速网格。若需要更精细的最大侧向加速度搜索，可显式传入：

```matlab
result = parameter_sensitivity( ...
    'SwVec', linspace(-pi/5, pi/5, 11), ...
    'BetaVec', linspace(-pi/25, pi/25, 10));
```

## 车辆参数数据库

车辆参数位于：

```text
data/susp_database.csv
```

当前字段包括：

- `wheelbase`
- `frontTrackWidth`
- `rearTrackWidth`
- `steeringRatio`
- `ackermannRate`
- `sprungMass`
- `unsprungmass`
- `frontRollStiffness`
- `rearRollStiffness`
- `frontRollCenterHeight`
- `rearRollCenterHeight`
- `cogHeight`
- `frontAxleLoadRatio`

`mainmeasure.m` 支持可选参数 `cardataOverride`，用于敏感度分析临时覆盖车辆参数。原有调用方式不变。

## 主要脚本参数

`scripts/ymd_plot_slipangle.m` 中常用参数：

- `Vx`：纵向速度 [m/s]
- `Sw_vec`：方向盘转角扫描范围 [rad]
- `beta_vec`：质心侧偏角扫描范围 [rad]
- `R`：转弯半径参数
- `iter`：侧向加速度迭代次数

`scripts/black_white_plot.m` 中常用参数：

- `Vx_vec`：速度扫描范围 [m/s]
- `Sw_vec`：方向盘转角扫描范围 [rad]
- `beta_vec`：质心侧偏角扫描范围 [rad]

## 注意事项

- 顶层 `ymd_plot_slipangle.m` 和 `black_white_plot.m` 是入口脚本，实际代码在 `scripts/` 目录中。
- 每次从新 MATLAB 会话运行前，建议先执行 `ymd_setup`。
- YMD 主流程目前仍是准稳态分析；瞬态轮胎模型函数已经集成，但不会自动改变当前 YMD 网格图的物理含义。
