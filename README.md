# HW3：Eq-LIO — 面向退化与常规场景的一体化 FAST-LIO2 前端优化、3D 建图与先验地图重定位

> **基于小组基线仓库 [`Robotic-SLAM`](https://github.com/Chasingnothing/Robotic-SLAM)（提交 `faaccaac`）的算法层深度优化与全场景泛化交付版（默认运行 `Eq-LIO`，对应代码参数 `mode:=R1`）**

---

## 0. 实验算法命名与含义定义

为避免实验表中出现难以理解的内部代号，本仓库中所有对比算法统一命名如下（括号内为代码复现时的 `LIO_MODE` / `mode:=` 参数值）：

| 算法名称 | 代码参数 | 全称 / 核心含义 | 定位说明 |
| :--- | :---: | :--- | :--- |
| **Baseline** | `B` | 原仓库固定阈值退化抑制版 FAST-LIO2 | 原始基线（提交 `faaccaac`），含固定特征值子空间投影与退化时停更地图 |
| **Gate-LIO** | `F1` | 几何门控退化保护版（Geometry-Gated FAST-LIO2） | 在 Baseline 上引入环境几何可信度门控，仅在退化走廊开启强化保护，常规道路回退标准更新 |
| **Smooth-LIO** | `T2.smooth` | 早期紧耦合约束 + 输出层航向平滑版 | **仅作历史对照**：含非建图输出层航向后处理，且在无人机飞行测试中误触发 121 帧 |
| **Uncert-LIO** | `U2` | 局部平面不确定度与混合后验前端（Uncertainty-Aware Hybrid-ESKF LIO） | 本项目阶段性前端：引入中心化 PCA 平面不确定度模型 + Schur 补可观性感知与运动失配混合后验 ESKF |
| **Eq-LIO（本文最终版）** | **`R1`** | **各向异性信息均衡与不确定度感知 FAST-LIO2**（Anisotropic-Equalized Uncertainty-Aware LIO） | **本分支默认交付版本**：在 `Uncert-LIO` 基础上新增**零超参保序各向异性信息均衡**与**精确扫描边界 IMU 插值**，全部输出均为直接参与建图的原始 ESKF 位姿（无任何后处理） |

---

## 1. 一眼看懂我的核心贡献（**Eq-LIO** vs. **Baseline**）

| 核心任务维度 | 原始 **Baseline** 表现 | **我的最终版 Eq-LIO 表现** | 核心提升 | 对应源码位置 |
| :--- | :--- | :--- | :---: | :--- |
| **退化长走廊定位**（Gazebo 5 种工况） | `0.54 – 41.35 m`（严重拉伸/倒滑） | **`0.018 – 0.123 m`**（全工况厘米级） | **误差降低 96.7% – 99.8%** | `corridor.hpp`, `structure.hpp`, `tracker.hpp` |
| **真实道路抗失跟**（KITTI / NCLT） | `k0016` `113.3 m` 失跟、`k0011/0051` `17.1 m` | **`k0016` `0.598 m`、`k0011` `0.615 m`** | **彻底消灭失跟，误差最高降 99.5%** | `joint.hpp` (`plane_model`) |
| **常规场景精度与百米漂移**（8 条 KITTI） | 高密度地面点压制 IMU 重力与墙面约束 | **零超参保序主轴信息均衡 + 边界插值** | **相对 `Uncert-LIO`：ATE -6.0%、百米漂移 -7.7%** | `laserMapping.cpp`, `IMU_Processing.hpp` |
| **跨平台安全性**（NTU VIRAL 无人机） | `spms_03` `0.368 m`；`Smooth-LIO` 误触发 121 帧 | **`spms_03` `0.090 m`、`sbs_02` `0.034 m`** | **0 误触发，`sbs_02` 相对 `Uncert-LIO` 降 46.4%** | `joint.hpp` (`geometry` / `step`) |
| **3D 建图与先验地图重定位闭环** | 走廊地图严重重影 | **103,915 点无重影地图，自动重定位 `2.15 cm`** | **内点率 1.00，位姿—地图偏差 `< 1.05 μm`** | `mapping_r1.launch` + `fast_lio_reloc` |

---

## 2. 核心可视化对比结果

### 2.1 Gazebo 105 m 退化走廊：**Baseline** 严重漂移 vs. **Eq-LIO** 厘米级贴合真值
- 覆盖 **5 种运动工况**：标准巡航 `std1`、反向行驶 `rev1`、中途停走 `blindstop`、连续变速弯行 `blindwave`、三次停车留出工况 `stdmix`。**Eq-LIO** 相对 **Baseline** 误差全部降低 **96.7% – 99.8%**。

![Gazebo 105m Degenerate Corridor Comparison](results/r1_evaluation/figures/fig1_gazebo_corridor_comparison.png)

### 2.2 KITTI 真实城市道路泛化：消灭失跟 & 全面对比 Baseline / Gate-LIO / Uncert-LIO / Eq-LIO
- 在 `k0016` 上消除 **Baseline** `113.3 m` 失跟（降至 `0.598 m`）；在冻结留出序列 `k0011` 上将误差从 **Baseline** `17.05 m` / **Gate-LIO** `31.42 m` / **Uncert-LIO** `1.59 m` 压低至 **`0.615 m`（相对 `Uncert-LIO` 再降 61.4%）**。

![KITTI Real-World Road Generalization](results/r1_evaluation/figures/fig2_kitti_real_world_comparison.png)

### 2.3 零超参创新消融收益 & 跨平台飞行器零误触发验证
- **左图**：在 **Uncert-LIO** 基础上加入零超参保序各向异性信息均衡与精确扫描边界 IMU 插值得到 **Eq-LIO**，在全部 8 条 KITTI 序列的几何均值上实现 **ATE -6.0%、密集百米漂移 -7.7%、不重叠百米漂移 -6.4%、1 秒平移 RPE -7.5%、旋转 RPE -3.8%** 全面改善。
- **右图**：在非地面机器人（NTU VIRAL 无人机）压力测试中，车辆运动约束误触发为 **0 帧**，且 `sbs_02` 误差相对 **Uncert-LIO** 骤降 **46.4%**（`0.0629 → 0.0337 m`）。

![Ablation Efficiency and Cross-Platform Safety](results/r1_evaluation/figures/fig3_ablation_and_cross_platform.png)

### 2.4 3D 先验地图构建 & 在线全局重定位闭环验证（**Eq-LIO**）
- **左图**：**Eq-LIO** 在 `blindwave` 工况下构建的 3D 先验点云地图（`prior_map.pcd`，103,915 点，84 个关键帧），105 m 走廊与两端房间结构锐利无重影。
- **中/右图**：基于该先验地图在 `stdmix` 上运行 **Eq-LIO** + `fast_lio_reloc` 在线重定位，自动全局收敛（`inlier = 1.00`），重定位轨迹 APE RMSE = **`2.15 cm`**（优于纯前端 `2.50 cm`），全程误差稳定在 4 cm 以内。

![3D Prior Mapping and Online Relocalization Closed-Loop](results/r1_evaluation/figures/fig4_3d_mapping_and_relocalization.png)

---

## 3. 我的算法创新设计（相对原始 **Baseline**）

原仓库 **Baseline**（`faaccaac`）仅采用固定特征值阈值对激光雅可比进行子空间投影，存在局部地图窗口参数冲突（55 m 边长 vs. 67.5 m 移窗条件）、真实道路误触发失跟、以及常规道路高密度地面点压制 IMU 重力与水平墙面约束等问题。**Eq-LIO** 在 23 维 ESKF 前端内实现了一体化优化：

1. **局部几何不确定度驱动的中心化平面观测模型**（[`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp) `Joint::plane_model`）
   - 将非中心化最小二乘平面拟合替换为**中心化 PCA 正交回归**，根据邻域特征值与谱间隔自动剔除线状/病态邻域，并将局部点云散度与查询点切向外推杠杆误差解析传播为预测方差，同步加权残差与整行雅可比，显著提升弱几何道路鲁棒性。

2. **零超参保序各向异性信息均衡 + 精确扫描边界 IMU 插值**（[`laserMapping.cpp`](catkin_ws/src/FAST_LIO/src/laserMapping.cpp)、[`IMU_Processing.hpp`](catkin_ws/src/FAST_LIO/src/IMU_Processing.hpp)）
   - 对平移信息矩阵进行特征分解：

     $$H_{tt} = V \cdot \mathrm{diag}(\lambda_0, \lambda_1, \lambda_2) \cdot V^T, \qquad \lambda_0 \le \lambda_1 \le \lambda_2$$

   - 均衡策略严格保持特征值顺序，**100% 保留最弱与次弱约束轴**，仅将过度冗余的主导轴（通常为高密度水平地面点）均衡至次主轴水平：

     $$\tilde{\lambda}_0 = \lambda_0, \qquad \tilde{\lambda}_1 = \lambda_1, \qquad \tilde{\lambda}_2 = \lambda_1$$

   - 该策略**零新增超参**（无魔法阈值、无传感器尺度依赖），不削弱墙面与弱约束方向，同时避免冗余地面点压制 IMU 重力约束；并同步恢复精确扫描起止边界 IMU 截断插值（`clip` + `meas.right`），系统性降低常规道路 ATE 与百米漂移。

3. **几何可观性感知与运动失配风险联合建模的混合后验 ESKF**（[`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp) `Joint::geometry` & `Joint::step`）
   - 使用 Schur 补消去旋转耦合，按激光侧向有效信息动态调节非完整车辆约束（NHC）观测方差；结合近场地面支撑与 1.55 s 运动一致性窗口构造混合假设，在先验切空间做一二阶矩匹配后直接写回 23 维 ESKF 状态与协方差，实现跨平台 **0 误触发** 与 **位姿—地图严格一致**（偏差 `< 1.05 μm`）。

4. **条件化退化保护与局部地图窗口修正**（[`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp)、[`structure.hpp`](catkin_ws/src/FAST_LIO/src/structure.hpp)、[`tracker.hpp`](catkin_ws/src/FAST_LIO/src/tracker.hpp)）
   - 修正原仓库局部地图边长与探测距离冲突；在长退化走廊中按环境几何可信度条件化启用地面/墙面约束与弱方向运动补偿，避免在常规室外道路产生负作用。

---

## 4. 完整定量实验对比表（统一参数、原始 ESKF 前端位姿）

完整可机读指标汇总见 [`results/r1_evaluation/summary_metrics.csv`](results/r1_evaluation/summary_metrics.csv)。

### 4.1 Gazebo 退化走廊仿真（世界坐标 3D APE RMSE [m]）

| 仿真工况 | 说明 | Baseline (`B`) | Gate-LIO (`F1`) | Uncert-LIO (`U2`) | **Eq-LIO (`R1`)** | 相对 Baseline 降幅 |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| `std1` | 标准巡航穿越 105 m 走廊 | 16.2119 | 0.0361 | 0.0359 | **0.0355** | **-99.78%** |
| `rev1` | 反向行驶穿越走廊 | 0.5350 | 0.0185 | 0.0183 | **0.0179** | **-96.65%** |
| `blindstop` | 走廊内中途停走再起步 | 19.2897 | 0.0580 | 0.0571 | **0.0571** | **-99.70%** |
| `blindwave` | 走廊内连续变速弯行 | 20.7237 | 0.0764 | 0.0759 | **0.0757** | **-99.63%** |
| `stdmix`（留出） | 三次停车混合工况 | 41.3464 | 0.1319 | 0.1256 | **0.1232** | **-99.70%** |

### 4.2 公开真实数据集（SE(3) 对齐 ATE RMSE [m] 与百米漂移 [%]）

| 数据集 | 序列 | Baseline ATE | Gate-LIO ATE | Uncert-LIO ATE | **Eq-LIO ATE** | Uncert-LIO 密集百米 | **Eq-LIO 密集百米** | Uncert-LIO 不重叠百米 | **Eq-LIO 不重叠百米** |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| KITTI 开发 | `k0016` | 113.2634 (失跟) | 0.5931 | 0.6108 | **0.5980** | 0.757% | 0.767% | 0.718% | **0.704%** |
| KITTI 开发 | `k0020` | 2.2043 | 0.9614 | 0.9620 | **0.9559** | 0.688% | **0.685%** | 0.706% | 0.734% |
| KITTI 开发 | `k0027` | 0.9703 | 0.8001 | 0.6301 | 0.6491 | 0.689% | **0.688%** | 0.691% | **0.689%** |
| KITTI 开发 | `k0034` | 2.5478 | 2.3300 | 2.2809 | **2.2526** | 0.850% | 0.852% | 0.804% | **0.801%** |
| KITTI 留出 | `k0091` | 0.2602 | 0.2588 | 0.2647 | 0.2648 | 2.617% | **2.607%** | 2.501% | **2.495%** |
| KITTI 留出 | `k0011` | 17.0483 | 31.4150 | 1.5917 | **0.6147** | 6.063% | **2.690%** | 5.804% | **2.852%** |
| KITTI 留出 | `k0051` | 17.1362 | 41.6503 | 1.2083 | 1.5777 | 1.944% | 2.229% | 6.731% | 7.686% |
| KITTI 留出 | `k0033` | 5.5771 | 2.1671 | 2.0311 | 2.4794 | 0.849% | 0.876% | 1.071% | 1.111% |
| KITTI 补充 | `k0018` | 0.2210 | 0.2199 | 0.2178 | **0.2155** | 0.830% | **0.823%** | 0.966% | 0.966% |
| NCLT 实车 | `n5full` (3.2 km) | 1.2997 | 1.3586 | 1.4082 | 1.4135 | 1.394% | 1.395% | 1.401% | 1.414% |
| NCLT 实车 | `n9` (1.1 km) | 0.8832 | 0.8726 | 0.8648 | 0.8945 | 1.341% | 1.357% | 0.984% | 1.008% |
| VIRAL 飞行 | `spms_03` | 0.3684 | 0.0850 | 0.0907 | **0.0901** | — | — | — | — |
| VIRAL 飞行 | `sbs_02` | 0.0342 | 0.0352 | 0.0629 | **0.0337** | — | — | — | — |

---

## 5. 目录结构

```text
Robotic-SLAM/ (branch: feat/r1-lio-optimization)
├── README.md                                  # 本说明文档（算法命名定义、核心贡献、对比图表与复现入口）
├── catkin_ws/src/
│   ├── FAST_LIO/                              # [核心改进] 升级版 FAST-LIO2 前端（默认运行 Eq-LIO / R1）
│   │   ├── src/
│   │   │   ├── laserMapping.cpp               # 保序各向异性信息均衡、混合前端调度、关键帧导出
│   │   │   ├── joint.hpp                      # 中心化 PCA 不确定度 + Schur 补可观性 + 混合后验 ESKF
│   │   │   ├── IMU_Processing.hpp             # 精确扫描边界 IMU 截断插值与去畸变
│   │   │   ├── corridor.hpp                   # 运行模式切换（默认 R1 = Eq-LIO）
│   │   │   ├── structure.hpp / tracker.hpp / fuse.hpp / tight.hpp
│   │   │   └── replay.cpp                     # 确定性离线 rosbag 评测读取器
│   │   ├── config/                            # sim.yaml / kitti.yaml / k26.yaml / n9.yaml / viral.yaml
│   │   └── launch/
│   │       ├── mapping_r1.launch              # [新增] 一键启动 Eq-LIO (R1) 前端与 3D 地图导出
│   │       └── joint.launch                   # 兼容启动入口（默认 mode=R1）
│   ├── fast_lio_reloc/                        # 原仓库 Scan Context + NDT/ICP 先验地图重定位包
│   ├── hw3_sim/                               # 原仓库 Gazebo 105 m 退化走廊仿真环境
│   └── livox_ros_driver/                      # Livox 消息定义依赖
├── results/r1_evaluation/
│   ├── figures/                               # 4 张 Baseline vs. Eq-LIO 对比与 3D 建图/重定位可视化图
│   ├── summary_metrics.csv                    # 全部 18 组实验定量指标汇总
│   └── reloc_check.json / reloc_errors.json   # Eq-LIO 在线重定位与位姿—地图一致性实测报告
├── scripts/
│   ├── plot_r1_visualizations.py              # [新增] 一键复现全部 4 张对比可视化图
│   └── ...                                    # 原仓库 Gazebo 录包、评测与重定位脚本
├── docker/                                    # 原仓库 Docker 环境配置
└── docs/                                      # 原仓库设计文档与复现手册
```

---

## 6. 编译与复现说明（ROS 1 Noetic）

### 6.1 编译工作区

```bash
source /opt/ros/noetic/setup.bash
cd catkin_ws
catkin_make -j4
source devel/setup.bash
```

### 6.2 运行 **Eq-LIO** 前端与 3D 建图导出

```bash
roslaunch fast_lio mapping_r1.launch \
  config:=$(rospack find fast_lio)/config/sim.yaml \
  mode:=R1 \
  save:=true \
  map_dir:=/tmp/eq_lio_map \
  output:=/tmp/eq_lio_track
```

- **一键消融切换**（修改 `mode:=` 参数或环境变量 `LIO_MODE`）：
  - `B`：**Baseline**（原仓库固定阈值子空间投影）
  - `F1`：**Gate-LIO**（几何门控退化保护）
  - `U2`：**Uncert-LIO**（局部平面不确定度 + 混合后验 ESKF）
  - `R1`：**Eq-LIO**（**默认**，完整优化版）
- **多数据集配置**：KITTI 用 `kitti.yaml` / `k26.yaml`（`floor:=-1.73`）；NCLT 用 `n9.yaml`（`floor:=-1.20`）；NTU VIRAL 用 `viral.yaml`（`floor:=0.0`）。

### 6.3 基于先验地图的在线重定位

```bash
# 终端 1：启动 Eq-LIO 前端
roslaunch fast_lio mapping_r1.launch config:=$(rospack find fast_lio)/config/sim.yaml mode:=R1

# 终端 2：启动重定位节点（指向 Eq-LIO 导出的先验地图目录）
rosrun fast_lio_reloc relocalization_node _map_dir:=/tmp/eq_lio_map

# 终端 3：回放 rosbag 或运行 Gazebo 自动驾驶
rosbag play data.bag --topics /velodyne_points /imu/data
```

### 6.4 一键重新生成对比可视化图表

```bash
python3 scripts/plot_r1_visualizations.py
```
