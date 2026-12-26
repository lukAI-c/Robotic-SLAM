# HW3：Eq-LIO+ — 面向退化与常规场景的一体化 FAST-LIO2 前端优化、3D 建图与先验地图重定位

> **基于小组基线仓库 [`Robotic-SLAM`](https://github.com/Chasingnothing/Robotic-SLAM)（提交 `faaccaac`）的算法层深度优化与广义退化泛化交付版（默认运行 `Eq-LIO+`，对应代码参数 `mode:=X2`，零 `LIO_FLOOR_Z` 硬编码）**

---

## 0. 实验算法命名与含义定义

为避免实验表中出现难以理解的内部代号，本仓库中所有对比算法统一命名如下（括号内为代码复现时的 `LIO_MODE` / `mode:=` 参数值）：

| 算法名称 | 代码参数 | 全称 / 核心含义 | 定位说明 |
| :--- | :---: | :--- | :--- |
| **Baseline** | `B` | 原仓库固定阈值退化抑制版 FAST-LIO2 | 原始基线（提交 `faaccaac`），含固定特征值子空间投影与退化时停更地图 |
| **Gate-LIO** | `F1` | 几何门控退化保护版（Geometry-Gated FAST-LIO2） | 在 Baseline 上引入环境几何可信度门控，仅在退化走廊开启强化保护，常规道路回退标准更新 |
| **Smooth-LIO** | `T2.smooth` | 早期紧耦合约束 + 输出层航向平滑版 | **仅作历史对照**：含非建图输出层航向后处理，且在无人机飞行测试中误触发 121 帧 |
| **Uncert-LIO** | `U2` | 局部平面不确定度与混合后验前端（Uncertainty-Aware Hybrid-ESKF LIO） | 阶段性前端：中心化 PCA 平面不确定度模型 + Schur 补可观性感知与运动失配混合后验 ESKF |
| **Eq-LIO** | `R1` | 各向异性信息均衡与不确定度感知 FAST-LIO2（Anisotropic-Equalized LIO） | 阶段性前端：在 `Uncert-LIO` 上新增**零超参保序各向异性信息均衡**与**精确扫描边界 IMU 插值**，显著降低常规道路 ATE 与百米漂移 |
| **Eq-LIO+（本文最终版）** | **`X2`** | **传感器与坡度无关的均衡化正定协方差 FAST-LIO2**（Sensor- & Slope-Agnostic Equalized LIO） | **本分支默认交付版本**：在 `Eq-LIO` 基础上彻底移除 `LIO_FLOOR_Z` 高度硬编码，引入**在线近场地面与壁面高度自标定**、**实时 ESKF 重力补偿坡道运动学**、**静止启动门控**与**保持交叉协方差的正定子空间协方差还原** |

---

## 1. 一眼看懂我的核心贡献（**Eq-LIO+** vs. **Eq-LIO** vs. **Baseline**）

| 核心任务维度 | 原始 **Baseline** 表现 | **我的最终版 Eq-LIO+ 表现** | 核心提升 | 对应源码位置 |
| :--- | :--- | :--- | :---: | :--- |
| **标准退化长走廊**（Gazebo 5 工况） | `0.54 – 41.35 m`（严重拉伸/倒滑） | **`0.017 – 0.127 m`**（全工况厘米级） | **相对 Baseline 误差降 96.8% – 99.8%** | `corridor.hpp`, `structure.hpp`, `tracker.hpp` |
| **跨雷达高度 & 4° 爬坡广义退化** | `23.37 – 29.37 m`（`Eq-LIO` 也会失效至 `4.88 – 1212 m`） | **抬高 +0.35 m：`0.078 m`；4° 坡道：`0.458 m`；组合：`0.464 m`** | **零 `LIO_FLOOR_Z` 硬编码，较 `Eq-LIO` 降 98.4% – 99.96%** | `corridor.hpp`, `fuse.hpp`, `structure.hpp`, `tracker.hpp` |
| **真实道路抗失跟 & 半退化精度**（KITTI 8 序列） | `k0016` `113.3 m` 失跟、`k0011/0051` `17.1 m` | **`k0011` `0.236 m`、`k0051` `1.179 m`、`k0016` `0.594 m`** | **8 序列几何均值较 `Eq-LIO` 再降 ATE -10.6%、百米漂移 -7.1%** | `laserMapping.cpp`, `joint.hpp`, `IMU_Processing.hpp` |
| **协方差严格正定一致性**（全场景） | 退化后处理直接覆写状态未同步协方差 `P` | **保持交叉协方差的 SPD 子空间还原，全程正定** | **位姿—地图偏差 `0.00 m`，消除 ESKF 协方差塌缩** | `laserMapping.cpp` |
| **跨平台安全性**（NTU VIRAL 无人机） | `spms_03` `0.368 m`；`Smooth-LIO` 误触发 121 帧 | **`spms_03` `0.090 m`、`sbs_02` `0.0335 m`** | **0 误触发，`sbs_02` 较 `Uncert-LIO` 降 46.8%** | `joint.hpp` (`geometry` / `step`) |
| **3D 建图与先验地图重定位闭环** | 走廊地图严重重影 | **103,915 点无重影地图，自动重定位 `2.15 cm`** | **内点率 1.00，位姿—地图偏差 `< 1.05 μm`** | `mapping_r1.launch` + `fast_lio_reloc` |

---

## 2. 核心可视化对比结果

### 2.1 Gazebo 105 m 退化走廊：**Baseline** 严重漂移 vs. **Eq-LIO / Eq-LIO+** 厘米级贴合真值
- 覆盖 **5 种标准运动工况**：标准巡航 `std1`、反向行驶 `rev1`、中途停走 `blindstop`、连续变速弯行 `blindwave`、三次停车留出工况 `stdmix`。相对 **Baseline** 误差全部降低 **96.7% – 99.8%**。

![Gazebo 105m Degenerate Corridor Comparison](results/r1_evaluation/figures/fig1_gazebo_corridor_comparison.png)

### 2.2 广义退化泛化压力测试（跨雷达高度 & 4° 爬坡走廊，零 `LIO_FLOOR_Z` 硬编码）
- **左/中图**：针对旧版走廊退化分支依赖固定雷达高度与水平地面的核心局限，我们在不修改任何参数的前提下测试了 **抬高雷达 +0.35 m**（`blindwave_tall`）、**4° 持续爬坡 7.3 m 走廊**（`blindwave_slope`）以及 **抬高 + 4° 爬坡组合工况**（`blindwave_tall_slope`）。原 **Eq-LIO** 分别退化至 `4.88 m`、`1212 m`（发散）与 `72.7 m`（发散），而 **Eq-LIO+** 全程稳定在 **`0.078 m`**、**`0.458 m`** 与 **`0.464 m`**（误差降低 **98.4% – 99.96%**）。
- **右图**：在真实 KITTI 道路上，**Eq-LIO+** 的静止启动门控彻底消除了室外高速路段的误触发（8 条序列 `plane.ok` 误触发均为 **0 帧**），在 `k0011`（`0.615 → 0.236 m`，**-61.6%**）、`k0051`（`1.578 → 1.179 m`，**-25.3%**）和 `k0027`（`0.674 → 0.620 m`，**-7.9%**）上全面刷新记录，8 序列几何均值较 **Eq-LIO** 再降 **ATE -10.6%、百米漂移 -7.1%**。

![Generalized Degeneracy Stress Test](results/r1_evaluation/figures/fig5_generalized_degeneracy_stress_test.png)

### 2.3 KITTI 真实城市道路泛化：消灭失跟 & 全面对比 Baseline / Gate-LIO / Uncert-LIO / Eq-LIO
- 在 `k0016` 上消除 **Baseline** `113.3 m` 失跟（降至 `0.594 m`）；在冻结留出序列 `k0011` 上将误差从 **Baseline** `17.05 m` / **Gate-LIO** `31.42 m` / **Uncert-LIO** `1.59 m` 压低至 **`0.236 m`**（**Eq-LIO+**）。

![KITTI Real-World Road Generalization](results/r1_evaluation/figures/fig2_kitti_real_world_comparison.png)

### 2.4 零超参创新消融收益 & 跨平台飞行器零误触发验证
- **左图**：在 **Uncert-LIO** 基础上加入零超参保序各向异性信息均衡与精确扫描边界 IMU 插值得到 **Eq-LIO**，在全部 8 条 KITTI 序列的几何均值上实现 **ATE -6.0%、密集百米漂移 -7.7%、不重叠百米漂移 -6.4%、1 秒平移 RPE -7.5%、旋转 RPE -3.8%** 全面改善（而 **Eq-LIO+** 在此基础上进一步将 8 序列 ATE 再降 **10.6%**、百米漂移再降 **7.1%**）。
- **右图**：在非地面机器人（NTU VIRAL 无人机）压力测试中，车辆运动约束与走廊平面误触发均为 **0 帧**，且 `sbs_02` 误差相对 **Uncert-LIO** 骤降 **46.8%**（`0.0629 → 0.0335 m`）。

![Ablation Efficiency and Cross-Platform Safety](results/r1_evaluation/figures/fig3_ablation_and_cross_platform.png)

### 2.5 3D 先验地图构建 & 在线全局重定位闭环验证
- **左图**：在 `blindwave` 工况下构建的 3D 先验点云地图（`prior_map.pcd`，103,915 点，84 个关键帧），105 m 走廊与两端房间结构锐利无重影。
- **中/右图**：基于该先验地图在 `stdmix` 上运行前端 + `fast_lio_reloc` 在线重定位，自动全局收敛（`inlier = 1.00`），重定位轨迹 APE RMSE = **`2.15 cm`**（优于纯前端 `2.50 cm`），全程误差稳定在 4 cm 以内。

![3D Prior Mapping and Online Relocalization Closed-Loop](results/r1_evaluation/figures/fig4_3d_mapping_and_relocalization.png)

---

## 3. 我的算法创新设计（相对原始 **Baseline**）

原仓库 **Baseline**（`faaccaac`）仅采用固定特征值阈值对激光雅可比进行子空间投影，存在局部地图窗口参数冲突（55 m 边长 vs. 67.5 m 移窗条件）、真实道路误触发失跟、常规道路高密度地面点压制 IMU 重力约束、以及退化分支硬编码传感器高度且无法适应坡道等问题。**Eq-LIO+** 在 23 维 ESKF 前端内实现了一体化优化：

1. **局部几何不确定度驱动的中心化平面观测模型**（[`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp) `Joint::plane_model`）
   - 将非中心化最小二乘平面拟合替换为**中心化 PCA 正交回归**，根据邻域特征值与谱间隔自动剔除线状/病态邻域，并将局部点云散度与查询点切向外推杠杆误差解析传播为预测方差，同步加权残差与整行雅可比，显著提升弱几何道路鲁棒性。

2. **零超参保序各向异性信息均衡 + 精确扫描边界 IMU 插值**（[`laserMapping.cpp`](catkin_ws/src/FAST_LIO/src/laserMapping.cpp)、[`IMU_Processing.hpp`](catkin_ws/src/FAST_LIO/src/IMU_Processing.hpp)）
   - 对平移信息矩阵进行特征分解：

     $$H_{tt} = V \cdot \mathrm{diag}(\lambda_0, \lambda_1, \lambda_2) \cdot V^T, \qquad \lambda_0 \le \lambda_1 \le \lambda_2$$

   - 均衡策略严格保持特征值顺序，**100% 保留最弱与次弱约束轴**，仅将过度冗余的主导轴（通常为高密度水平地面点）均衡至次主轴水平：

     $$\tilde{\lambda}_0 = \lambda_0, \qquad \tilde{\lambda}_1 = \lambda_1, \qquad \tilde{\lambda}_2 = \lambda_1$$

   - 该策略**零新增超参**，不削弱墙面与弱约束方向，同时避免冗余地面点压制 IMU 重力约束；并同步恢复精确扫描起止边界 IMU 截断插值（`clip` + `meas.right`），系统性降低常规道路 ATE 与百米漂移。

3. **几何可观性感知与运动失配风险联合建模的混合后验 ESKF**（[`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp) `Joint::geometry` & `Joint::step`）
   - 使用 Schur 补消去旋转耦合，按激光侧向有效信息动态调节非完整车辆约束（NHC）观测方差；结合近场地面支撑与 1.55 s 运动一致性窗口构造混合假设，在先验切空间做一二阶矩匹配后直接写回 23 维 ESKF 状态与协方差，实现跨平台 **0 误触发** 与 **位姿—地图严格一致**。

4. **传感器与坡度无关的广义退化自适应**（[`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp)、[`structure.hpp`](catkin_ws/src/FAST_LIO/src/structure.hpp)、[`tracker.hpp`](catkin_ws/src/FAST_LIO/src/tracker.hpp)、[`fuse.hpp`](catkin_ws/src/FAST_LIO/src/fuse.hpp)）
   - **在线近场地面与壁面高度自标定**：利用近场垂直直方图峰值自动估计雷达离地高度，并将墙体提取窗口转换为相对自标定地面的离地高度，彻底消除 `LIO_FLOOR_Z` 硬编码；同时加入静止加速度稳定性与低速启动门控（`axes.stable` + `|v| < 0.5 m/s`），杜绝室外高速路面与无人机起降误进入走廊分支。
   - **实时 ESKF 重力补偿坡道运动学**：将纵向前向加速度积分从原始比力修正为基于 ESKF 实时重力向量的真实运动学加速度，放宽支撑面倾角容限至 12°，使长退化走廊算法可无缝泛化至坡道隧道：

     $$a_{\mathrm{kin}, x} = f_{b, x} + \left(R_{wb}^T g_w\right)_x$$

5. **保持交叉协方差的正定子空间协方差还原**（[`laserMapping.cpp`](catkin_ws/src/FAST_LIO/src/laserMapping.cpp)）
   - 解决旧版退化分支仅覆写状态均值却未同步协方差矩阵的问题：在更新前保存先验协方差，退化投影时将先验—后验信息收缩矩阵的正半定部分沿退化子空间算子回填：

     $$P_{\mathrm{sync}} = P^{+} + Q \left(P^{-} - P^{+}\right)_{+} Q^{T}, \qquad Q = I - M$$

   - 该形式既严格保证任意退化帧下协方差矩阵对称正定（经 LDLT 逐帧校验），又完整保留良约束方向及其全部交叉协方差项，避免退化轴协方差虚假塌缩。

---

## 4. 完整定量实验对比表（统一参数、原始 ESKF 前端位姿）

完整可机读指标汇总见 [`results/r1_evaluation/summary_metrics.csv`](results/r1_evaluation/summary_metrics.csv) 与 [`results/r1_evaluation/generalized_degeneracy_metrics.csv`](results/r1_evaluation/generalized_degeneracy_metrics.csv)。

### 4.1 Gazebo 标准退化走廊仿真（世界坐标 3D APE RMSE [m]）

| 仿真工况 | 说明 | Baseline (`B`) | Gate-LIO (`F1`) | Uncert-LIO (`U2`) | Eq-LIO (`R1`) | **Eq-LIO+ (`X2`)** | 相对 Baseline 降幅 |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `std1` | 标准巡航穿越 105 m 走廊 | 16.2119 | 0.0361 | 0.0359 | 0.0381 | **0.0378** | **-99.77%** |
| `rev1` | 反向行驶穿越走廊 | 0.5350 | 0.0185 | 0.0183 | 0.0166 | **0.0170** | **-96.82%** |
| `blindstop` | 走廊内中途停走再起步 | 19.2897 | 0.0580 | 0.0571 | 0.0582 | **0.0582** | **-99.70%** |
| `blindwave` | 走廊内连续变速弯行 | 20.7253 | 0.0764 | 0.0756 | 0.0755 | **0.0766** | **-99.63%** |
| `stdmix`（留出） | 三次停车混合工况 | 41.3483 | 0.1319 | 0.1238 | 0.1214 | **0.1267** | **-99.69%** |

### 4.2 广义退化泛化压力测试（零 `LIO_FLOOR_Z` 硬编码，3D APE RMSE [m]）

| 压力测试工况 | 挑战描述 | Baseline (`B`) | Uncert-LIO (`U2`) | Eq-LIO (`R1`) | **Eq-LIO+ (`X2`)** | 相对 Eq-LIO 降幅 | Eq-LIO+ Z 轴 RMSE |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `blindwave_tall` | 雷达抬高 +0.35 m（不改任何配置） | 29.3741 | 0.6950 | 4.8824 | **0.0776** | **-98.41%** | `0.0017 m` |
| `blindwave_slope` | 4° 持续爬坡 105 m 走廊（爬升 7.3 m） | 23.3660 | 1166.83 (发散) | 1212.29 (发散) | **0.4579** | **-99.96%** | `0.0015 m` |
| `blindwave_tall_slope` | 雷达抬高 +0.35 m 与 4° 爬坡叠加 | 25.1462 | 68.06 (发散) | 72.74 (发散) | **0.4640** | **-99.36%** | `0.0015 m` |

### 4.3 公开真实数据集（SE(3) 对齐 ATE RMSE [m] 与百米漂移 [%]）

| 数据集 | 序列 | Baseline ATE | Gate-LIO ATE | Uncert-LIO ATE | Eq-LIO ATE | **Eq-LIO+ ATE** | Eq-LIO 百米漂移 | **Eq-LIO+ 百米漂移** |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| KITTI 开发 | `k0016` | 113.2634 (失跟) | 0.5931 | 0.6108 | 0.5980 | **0.5940** | 0.767% | **0.763%** |
| KITTI 开发 | `k0020` | 2.2043 | 0.9614 | 0.9620 | 0.9559 | 0.9667 | 0.685% | 0.690% |
| KITTI 开发 | `k0027` | 0.9703 | 0.8001 | 0.6301 | 0.6738 | **0.6204** | 0.691% | **0.691%** |
| KITTI 开发 | `k0034` | 2.5478 | 2.3300 | 2.2809 | 2.2539 | 2.3109 | 0.852% | **0.830%** |
| KITTI 留出 | `k0091` | 0.2602 | 0.2588 | 0.2647 | 0.2648 | **0.2647** | 2.607% | **2.601%** |
| KITTI 留出 | `k0011` | 17.0483 | 31.4150 | 1.5917 | 0.6147 | **0.2362** | 2.690% | **1.204%** |
| KITTI 留出 | `k0051` | 17.1362 | 41.6503 | 1.2083 | 1.5777 | **1.1793** | 2.229% | 2.242% |
| KITTI 留出 | `k0033` | 5.5771 | 2.1671 | 2.0311 | 2.4794 | 3.7138 | 0.876% | 1.106% |
| KITTI 8 序列几何均值 | **相对 `Eq-LIO`** | — | — | +6.4% | 基准 (1.000) | **-10.6% (0.894)** | 基准 (1.000) | **-7.1% (0.929)** |
| NCLT 实车 | `n5full` (3.2 km) | 1.2997 | 1.3586 | 1.4082 | 1.4135 | **1.4135** | 1.395% | **1.395%** |
| NCLT 实车 | `n9` (1.1 km) | 0.8832 | 0.8726 | 0.8648 | 0.8945 | **0.8945** | 1.357% | **1.357%** |
| NCLT 超长 | `n10` (4.5 km) | 1298.0 (失跟) | 6.90 | 6.4632 | 6.7781 | **6.7781** (Z 轴 -20.7%) | 1.344% | **1.344%** |
| VIRAL 飞行 | `spms_03` | 0.3684 | 0.0850 | 0.0907 | 0.0901 | **0.0901** | — | — |
| VIRAL 飞行 | `sbs_02` | 0.0342 | 0.0352 | 0.0629 | 0.0337 | **0.0335** | — | — |

---

## 5. 目录结构

```text
Robotic-SLAM/ (branch: feat/r1-lio-optimization)
├── README.md                                  # 本说明文档（算法命名定义、核心贡献、对比图表与复现入口）
├── catkin_ws/src/
│   ├── FAST_LIO/                              # [核心改进] 升级版 FAST-LIO2 前端（默认运行 Eq-LIO+ / X2）
│   │   ├── launch/mapping_r1.launch           # Eq-LIO+ 一键启动（支持建图与关键帧导出，无需手动配置高度）
│   │   └── src/
│   │       ├── laserMapping.cpp               # 保序主轴信息均衡 + 正定子空间协方差还原 + 边界插值
│   │       ├── joint.hpp                      # 中心化 PCA 平面不确定度模型 + 混合后验 ESKF
│   │       ├── corridor.hpp                   # 在线地面高度自标定 + 12° 坡道支撑面建模
│   │       ├── structure.hpp                  # 相对地面高度的自适应走廊结构主轴估计
│   │       ├── tracker.hpp                    # 相对地面高度的几何路标与纵轴运动跟踪
│   │       ├── fuse.hpp                       # 实时 ESKF 重力补偿坡道纵轴运动学
│   │       └── IMU_Processing.hpp             # 精确扫描起止边界 IMU 截断插值
│   ├── fast_lio_reloc/                        # 基于先验地图的全局重定位与在线定位包（Scan Context + NDT/ICP）
│   ├── hw3_sim/                               # Gazebo 105 m 退化走廊仿真环境与自动驾驶脚本
│   └── livox_ros_driver/                      # Livox 激光雷达驱动依赖
├── results/
│   └── r1_evaluation/
│       ├── summary_metrics.csv                # 全量 18 序列定量对比数据
│       ├── generalized_degeneracy_metrics.csv # 跨雷达高度 & 4° 坡道广义退化压力测试指标
│       └── figures/
│           ├── fig1_gazebo_corridor_comparison.png
│           ├── fig2_kitti_real_world_comparison.png
│           ├── fig3_ablation_and_cross_platform.png
│           ├── fig4_3d_mapping_and_relocalization.png
│           └── fig5_generalized_degeneracy_stress_test.png
├── scripts/
│   ├── plot_r1_visualizations.py              # 一键重新生成 fig1–fig4 对比图表
│   └── plot_eq_lio_plus_figure.py             # 一键重新生成 fig5 广义退化对比图表
└── docs/                                      # 原小组项目文档保留区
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

### 6.2 运行 **Eq-LIO+** 前端与 3D 建图导出

默认直接启动 **Eq-LIO+**（`mode:=X2`，零 `LIO_FLOOR_Z` 配置，自动适配不同雷达安装高度与坡道）：

```bash
# 运行 Eq-LIO+ 前端（默认）
roslaunch fast_lio mapping_r1.launch config:=$(rospack find fast_lio)/config/sim.yaml

# 运行 Eq-LIO+ 并导出先验 3D 点云地图与关键帧（用于后续重定位）
roslaunch fast_lio mapping_r1.launch \
  config:=$(rospack find fast_lio)/config/sim.yaml \
  save:=true map_dir:=/tmp/eq_lio_plus_map
```

> 如需复现消融对比，可通过 `mode:=B`（**Baseline**）、`mode:=F1`（**Gate-LIO**）、`mode:=U2`（**Uncert-LIO**）、`mode:=R1`（**Eq-LIO**）或 `mode:=X2`（**Eq-LIO+**）切换运行模式。

### 6.3 基于先验地图的在线重定位

```bash
# 终端 1：启动 Eq-LIO+ 前端
roslaunch fast_lio mapping_r1.launch config:=$(rospack find fast_lio)/config/sim.yaml

# 终端 2：启动重定位节点（指向导出的先验地图目录）
roslaunch fast_lio_reloc relocalization.launch map_dir:=/tmp/eq_lio_plus_map

# 终端 3：回放 rosbag 或运行 Gazebo 自动驾驶
rosbag play your_corridor.bag --clock
```

### 6.4 一键重新生成对比可视化图表

```bash
python3 scripts/plot_r1_visualizations.py
python3 scripts/plot_eq_lio_plus_figure.py
```
