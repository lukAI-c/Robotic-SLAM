<div align="center">

<h1>Eq-LIO+: Sensor- &amp; Slope-Agnostic Equalized FAST-LIO2</h1>

<p><strong>面向广义退化与常规场景的一体化激光惯导里程计、3D 稠密建图与先验地图重定位闭环</strong></p>

<p><em>Southeast University 《智能机器人》 研究生课程作业 HW3 · 基于 FAST-LIO2（非 LOAM/LeGO-LOAM）与 Scan Context + NDT/ICP</em></p>

<br/>

<table>
  <tr>
    <td align="center">
      <strong>🏆 21-Scenario Cross-Platform Benchmark (Raw ESKF Pose · Zero Post-Smoothing)</strong><br/>
      <code>-96.8% ~ -99.8%</code> 105m Corridor &nbsp;|&nbsp;
      <code>-98.4% / -99.96%</code> Tall &amp; 4° Ramp &nbsp;|&nbsp;
      <code>-16.0%</code> KITTI ATE &nbsp;|&nbsp;
      <code>2.15 cm</code> 3D Reloc Loop &nbsp;|&nbsp;
      <code>0</code> UAV False Triggers
    </td>
  </tr>
</table>

<br/>

<!-- Row 1: Report, Demos, Code & Benchmark -->
<a href="docs/report/HW3_Eq-LIO%2B_%E8%AF%BE%E7%A8%8B%E6%8A%A5%E5%91%8A%E5%88%9D%E7%A8%BF.pdf"><img src="https://img.shields.io/badge/Course_Report-PDF_Preview-B31B1B?style=for-the-badge&logo=adobeacrobatreader&logoColor=white" alt="Course Report PDF"/></a>
<a href="docs/report/HW3_Eq-LIO%2B_%E8%AF%BE%E7%A8%8B%E6%8A%A5%E5%91%8A%E5%88%9D%E7%A8%BF.docx"><img src="https://img.shields.io/badge/Course_Report-Word_DOCX-2B579A?style=for-the-badge&logo=microsoftword&logoColor=white" alt="Course Report DOCX"/></a>
<a href="#demos"><img src="https://img.shields.io/badge/Demo_Videos-GIF_%26_MP4-059669?style=for-the-badge&logo=youtube&logoColor=white" alt="Demo Showcase"/></a>
<a href="catkin_ws/src/FAST_LIO"><img src="https://img.shields.io/badge/Code-Eq--LIO%2B_(X2)-181717?style=for-the-badge&logo=github&logoColor=white" alt="Eq-LIO+ Code"/></a>
<a href="results/r1_evaluation/"><img src="https://img.shields.io/badge/Results-21_Scenarios_CSV-7C3AED?style=for-the-badge&logo=databricks&logoColor=white" alt="Benchmark CSV"/></a>

<!-- Row 2: Core Literature & Upstream Baseline Hyperlinks -->
<a href="https://arxiv.org/abs/2107.06829"><img src="https://img.shields.io/badge/FAST--LIO2-IEEE_T--RO_2022-00629B?style=for-the-badge&logo=ieee&logoColor=white" alt="FAST-LIO2 Paper"/></a>
<a href="https://arxiv.org/abs/2102.10808"><img src="https://img.shields.io/badge/ikd--Tree-arXiv_2021-B31B1B?style=for-the-badge&logo=arxiv&logoColor=white" alt="ikd-Tree Paper"/></a>
<a href="https://ieeexplore.ieee.org/document/8593953"><img src="https://img.shields.io/badge/Scan_Context-IROS_2018-0284C7?style=for-the-badge&logo=googlescholar&logoColor=white" alt="Scan Context Paper"/></a>
<a href="https://ieeexplore.ieee.org/document/7487211"><img src="https://img.shields.io/badge/Degeneracy-ICRA_2016-D97706?style=for-the-badge&logo=googlescholar&logoColor=white" alt="Zhang et al. Degeneracy"/></a>
<a href="https://github.com/Chasingnothing/Robotic-SLAM"><img src="https://img.shields.io/badge/Upstream-Baseline_Repo-4B5563?style=for-the-badge&logo=git&logoColor=white" alt="Upstream Baseline"/></a>

<br/><br/>

<p>
  <a href="#overview">架构与贡献</a> •
  <a href="#demos">演示视频</a> •
  <a href="#methodology">核心算法</a> •
  <a href="#reloc">仿真与重定位</a> •
  <a href="#experiments">实验结果</a> •
  <a href="#quickstart">编译复现</a> •
  <a href="#team-refs">分工与文献</a>
</p>

</div>

---

<a id="overview"></a>
## 🧭 1. 系统总体架构与核心贡献

针对传统激光惯导里程计（LIO）在几何退化长走廊易沿弱约束方向发生严重拉伸漂移、在常规室外道路易受高密度地面点主导引发高程与俯仰角漂移、以及现有退化保护方法高度依赖特定雷达安装高度（`LIO_FLOOR_Z`）与水平地面假设等核心问题，本仓库在小组基线 [`Robotic-SLAM`](https://github.com/Chasingnothing/Robotic-SLAM)（提交 `faaccaac`）与 [FAST-LIO2](https://arxiv.org/abs/2107.06829) 框架基础上，提出了面向广义退化与常规场景的一体化前端算法 **Eq-LIO+**（Sensor- & Slope-Agnostic Equalized LIO，代码默认模式 `mode:=X2`），并打通了 **Gazebo 105 m 退化走廊仿真 — 3D 稠密先验建图 — Scan Context + NDT/ICP 在线全局重定位** 完整闭环。

> 📑 **完整课程报告初稿**：支持直接在 GitHub 在线阅读 [**PDF 预览版**](docs/report/HW3_Eq-LIO%2B_%E8%AF%BE%E7%A8%8B%E6%8A%A5%E5%91%8A%E5%88%9D%E7%A8%BF.pdf) 或下载 [**Word 可编辑版（原生 OMML 公式 + 黑白三线表）**](docs/report/HW3_Eq-LIO%2B_%E8%AF%BE%E7%A8%8B%E6%8A%A5%E5%91%8A%E5%88%9D%E7%A8%BF.docx)。

<div align="center">
  <img src="results/r1_evaluation/figures/fig0_eq_lio_plus_architecture.jpg" width="96%" alt="Eq-LIO+ System Architecture"/>
  <p><em>图 2.1 Eq-LIO+ 前端状态估计、广义退化自适应、3D 建图与先验地图重定位系统总体架构</em></p>
</div>

### 1.1 一眼看懂核心贡献（Eq-LIO+ vs. Eq-LIO vs. Baseline）

| 核心任务维度 | 原始 **Baseline**（`faaccaac`） | **最终版 Eq-LIO+（`X2` 默认）** | 核心量化提升 | 对应源码 |
| :--- | :--- | :--- | :---: | :--- |
| **标准 105 m 退化长走廊**（Gazebo 5 工况） | `0.54 – 41.35 m`（严重拉伸/重影） | **`0.017 – 0.127 m`**（全工况厘米级） | **相对 Baseline 降 96.8% – 99.8%** | [`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp), [`structure.hpp`](catkin_ws/src/FAST_LIO/src/structure.hpp), [`tracker.hpp`](catkin_ws/src/FAST_LIO/src/tracker.hpp) |
| **广义退化泛化压力测试**（+0.35 m 抬高 & 4° 爬坡） | `23.37 – 29.37 m`（`Eq-LIO` 发散至 `4.88 – 1212 m`） | **抬高 `0.078 m`；4° 坡道 `0.458 m`；叠加 `0.464 m`** | **零 `LIO_FLOOR_Z`，较 `Eq-LIO` 降 98.4% – 99.96%** | [`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp), [`fuse.hpp`](catkin_ws/src/FAST_LIO/src/fuse.hpp), [`tracker.hpp`](catkin_ws/src/FAST_LIO/src/tracker.hpp) |
| **真实道路抗失跟与精度**（KITTI 8 序列） | `k0016` `113.3 m` 失跟、`k0011/0051` `17.1 m` | **`k0011` `0.236 m`、`k0051` `1.179 m`、`k0016` `0.594 m`** | **较 `Eq-LIO` 再降 ATE -10.6%、百米漂移 -7.1%**（累计较 `Uncert-LIO` 降 **-16.0% / -14.2%**） | [`laserMapping.cpp`](catkin_ws/src/FAST_LIO/src/laserMapping.cpp), [`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp), [`IMU_Processing.hpp`](catkin_ws/src/FAST_LIO/src/IMU_Processing.hpp) |
| **ESKF 协方差严格正定一致性**（全场景） | 退化投影直接覆写均值，未同步协方差矩阵 | **保持交叉协方差的 SPD 子空间还原，逐帧 LDLᵀ 校验** | **位姿—地图偏差 `0.00 m`，消除协方差塌缩** | [`laserMapping.cpp`](catkin_ws/src/FAST_LIO/src/laserMapping.cpp) |
| **跨平台飞行器安全性**（NTU VIRAL UAV） | `spms_03` `0.368 m`；`Smooth-LIO` 误触发 121 帧 | **`spms_03` `0.090 m`、`sbs_02` `0.0335 m`** | **NHC 与走廊分支均为 `0` 误触发** | [`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp), [`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp) |
| **3D 先验建图与全局重定位闭环** | 走廊 Z 漂移 3–4.6 m，地图重影，未对齐 4.27 m | **103,915 点无重影地图，跨工况重定位 `2.15 cm`** | **内点率 `1.00`，在线点云一致性 `< 1.05 μm`** | [`mapping_r1.launch`](catkin_ws/src/FAST_LIO/launch/mapping_r1.launch), [`fast_lio_reloc`](catkin_ws/src/fast_lio_reloc) |

### 1.2 实验对比算法命名与代码模式定义

为保证对比公平，**全部算法在同一数据集上共用完全一致的外参、降采样体素与噪声参数，且全部指标均基于直接参与建图的原始 ESKF 前端位姿计算（无输出层后处理平滑）**：

| 算法名称 | 代码参数 | 全称 / 核心构成 | 定位说明 |
| :--- | :---: | :--- | :--- |
| **Baseline** | `B` | 原仓库固定特征值阈值退化抑制版 FAST-LIO2 | 原始基线（提交 `faaccaac`），固定阈值子空间投影 + 退化停更地图 |
| **Gate-LIO** | `F1` | 几何门控退化保护版（Geometry-Gated FAST-LIO2） | 引入环境几何可信度门控：仅退化走廊开启保护，常规道路回退标准更新 |
| **Smooth-LIO** | `T2.smooth` | 早期紧耦合约束 + 输出层航向平滑版 | 历史对照：含输出层航向平滑，无人机测试误触发 121 帧 |
| **Uncert-LIO** | `U2` | 中心化 PCA 平面不确定度 + 混合后验 ESKF | 阶段性前端：局部平面不确定度加权 + Schur 补可观性感知混合后验 NHC |
| **Eq-LIO** | `R1` | 各向异性 Fisher 信息均衡 FAST-LIO2 | 阶段性前端：新增零超参保序各向异性信息均衡 + 精确扫描边界 IMU 插值 |
| **Eq-LIO+（最终版）** | **`X2`（默认）** | **传感器与坡度无关的均衡化正定协方差 FAST-LIO2** | **本分支默认版本**：新增在线高度自标定、静止启动门控、重力补偿坡道运动学与 SPD 协方差还原 |

---

<a id="demos"></a>
## 🎬 2. Real-Data Demo Showcase（演示视频）

以下 3 组演示视频均由真实 Gazebo 仿真 `rosbag` 点云、真实 SDF 墙体几何、实测 3D 先验地图 `prior_map.pcd` 与实测轨迹直接渲染生成（复现脚本见 [`scripts/generate_demo_videos.py`](scripts/generate_demo_videos.py)），支持在下方直接预览动图或点击下载高清 MP4：

### Demo 1 · Gazebo 105 m 退化走廊实时 3D 建图对比：Original Baseline vs. Eq-LIO+ (`blindwave`)
> 直观对比 2,108 帧真实 VLP-16 点云逐帧建图：**原始 Baseline** 在进入 105 m 无特征长走廊后沿 X 轴严重滑移，导致末端 Zone C 房间整体错位 **+34.5 m** 且墙体严重重影；**Eq-LIO+（X2）** 全程紧贴真实 Gazebo SDF 墙体轮廓，建图锐利无重影，终点误差仅 **2.1 cm**（高程 Z RMSE **1.6 mm**）。
> 📥 高清原视频：[`assets/demos/demo1_corridor_3d_mapping.mp4`](assets/demos/demo1_corridor_3d_mapping.mp4)

<div align="center">
  <img src="assets/demos/demo1_corridor_3d_mapping.gif" width="96%" alt="Demo 1: Gazebo 105m Corridor Real-Time 3D Mapping"/>
</div>

### Demo 2 · 广义退化泛化压力测试（零 `LIO_FLOOR_Z` 配置）：4° 持续爬坡 7.3 m & 雷达抬高 +0.35 m
> 左图实时展示 4° 连续爬坡走廊（`blindwave_slope`）侧视高程剖面：**Eq-LIO（R1）** 因未做重力投影补偿产生 $0.68\ \mathrm{m/s}^2$ 虚假加速度而迅速发散至 **1,212 m**；**Eq-LIO+（X2）** 凭借实时 ESKF 重力补偿坡道运动学沿真实 4° 斜坡平稳爬升（3D RMSE **0.458 m**，Z 误差 **1.5 mm**）。右图同步对比跨雷达高度（+0.35 m）与 4° 爬坡实时误差演化（降幅 **98.4%–99.96%**）。
> 📥 高清原视频：[`assets/demos/demo2_generalized_slope_stress.mp4`](assets/demos/demo2_generalized_slope_stress.mp4)

<div align="center">
  <img src="assets/demos/demo2_generalized_slope_stress.gif" width="96%" alt="Demo 2: Generalized Degeneracy Stress Test (4 deg Ramp & Tall LiDAR)"/>
</div>

### Demo 3 · 3D 先验地图（103,915 点）与跨工况在线全局重定位闭环 (`blindwave → stdmix`)
> 在 `blindwave` 导出的 103,915 点无重影先验地图与 84 关键帧库上，跨工况实时回放三次停车留出序列 `stdmix`：`fast_lio_reloc` 通过 Scan Context + NDT/ICP 在关键帧 `kf=0` 自动全局锁定（`inlier = 1.00`），后续 72 次在线跟踪闭环 APE RMSE 达 **2.15 cm**（优于纯前端 `2.50 cm`），全程误差稳定在 4 cm 以内。
> 📥 高清原视频：[`assets/demos/demo3_3d_prior_relocalization.mp4`](assets/demos/demo3_3d_prior_relocalization.mp4)

<div align="center">
  <img src="assets/demos/demo3_3d_prior_relocalization.gif" width="96%" alt="Demo 3: 3D Prior Map and Online Global Relocalization"/>
</div>

---

<a id="methodology"></a>
## 🧠 3. Eq-LIO+ 核心算法详细介绍

通过对原始基线 **Baseline** 开展多场景误差分解，我们定位出四项本质缺陷：① 局部地图窗口（55 m）与最大探测距离（45 m）参数冲突导致常规移窗失效；② 固定阈值子空间投影缺乏局部平面质量评估，在高速起步（`k0016`）与开阔路段（`k0011`/`k0051`）失跟；③ 常规城市道路中 60%–75% 扫描点集中于平坦地面，平移信息矩阵主导特征值高达次主轴 5–10 倍，压制 IMU 重力与墙面约束引发百米漂移；④ 退化分支硬编码雷达安装高度（`LIO_FLOOR_Z`）、隐含绝对水平假设，且状态投影后未同步更新协方差矩阵。

为此，**Eq-LIO+** 在统一的 23 维复合流形 ESKF 框架内构建了三组递进式算法创新：

### 3.1 面向常规与半退化场景的精确前端建模

1. **局部几何不确定度驱动的中心化 PCA 平面模型**（[`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp) `Joint::plane_model`）
   - 以中心化 PCA 正交回归替代非中心化最小二乘，基于特征值比值自动剔除线状/病态邻域，并将法向散度、谱间隔与查询点切向外推杠杆误差解析传播为预测方差，同步加权残差与整行雅可比，有效抑制植被/稀疏外推点牵引。
2. **零超参保序各向异性 Fisher 信息均衡与精确边界 IMU 插值**（[`laserMapping.cpp`](catkin_ws/src/FAST_LIO/src/laserMapping.cpp), [`IMU_Processing.hpp`](catkin_ws/src/FAST_LIO/src/IMU_Processing.hpp)）
   - 对加权点面雅可比构成的平移信息矩阵进行对称特征分解：

     $$\mathbf{H}_{tt} = \mathbf{V}\,\mathrm{diag}(\lambda_0, \lambda_1, \lambda_2)\,\mathbf{V}^{\mathrm{T}}, \qquad \lambda_0 \le \lambda_1 \le \lambda_2 \qquad (2.1)$$

   - 严格保持特征值原有顺序，**100% 保留最弱与次弱约束轴，仅将过度冗余的主导轴均衡至次主轴水平**：

     $$\tilde{\lambda}_0 = \lambda_0, \qquad \tilde{\lambda}_1 = \lambda_1, \qquad \tilde{\lambda}_2 = \lambda_1 \qquad (2.2)$$

   - 对第 $i$ 条点面观测按定向信息比值计算标量权重 $w_i = \sqrt{(\mathbf{c}_i^{\circ 2} \cdot \tilde{\boldsymbol{\lambda}}) / (\mathbf{c}_i^{\circ 2} \cdot \boldsymbol{\lambda})}$ 并同步缩放残差与雅可比；同时恢复扫描起止时间戳的精确 IMU 边界截断插值（`clip` + `meas.right`），在零新增超参前提下显著降低常规道路 ATE 与百米漂移。
3. **Schur 补可观性感知与运动失配混合后验 ESKF**（[`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp) `Joint::geometry` & `Joint::step`）
   - 利用 Schur 补 $\mathbf{S}_{tt} = \mathbf{H}_{tt} - \mathbf{H}_{tr}\mathbf{H}_{rr}^{-1}\mathbf{H}_{rt}$ 消除旋转—平移耦合，提取车体侧向真实激光几何信息并自适应放大 NHC 观测方差；结合近场地面支撑与 1.55 s 滑动一致性窗口构建双分支混合假设模型，在先验切空间完成一、二阶矩匹配后直接写回 23 维 ESKF，确保无人机平台 **0 误触发**。

### 3.2 面向广义退化环境的自适应与协方差一致融合

4. **在线地面/壁面高度自标定与静止稳定性门控**（[`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp), [`structure.hpp`](catkin_ws/src/FAST_LIO/src/structure.hpp), [`tracker.hpp`](catkin_ws/src/FAST_LIO/src/tracker.hpp)）
   - 修正局部地图边长至 `1000 m`；在初始化阶段对近场点云（$r \le 6\ \mathrm{m},\ -2.95 \le z \le -0.20\ \mathrm{m}$）构建高分辨率垂直直方图自动锁定自标定地面高度 $z_0$，并将所有墙体提取窗口改写为相对自标定地面的离地高度 $h_{\mathrm{gnd}} = p_z - z_0$，彻底消除 `LIO_FLOOR_Z` 硬编码。
   - 在支撑面初始化入口加入初始 260 帧 IMU 静止加速度/角速度稳定性检验与低速门控（$|\mathbf{v}| < 0.5\ \mathrm{m/s}$），使室外公路与空中飞行的走廊分支误触发彻底降为 **0 帧**。
5. **实时 ESKF 重力补偿的坡道纵轴运动学**（[`fuse.hpp`](catkin_ws/src/FAST_LIO/src/fuse.hpp), [`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp)）
   - 利用 ESKF 实时估计的世界系重力向量 $\mathbf{g}_w$ 与姿态矩阵 $\mathbf{R}_{wb}$，将加速度计 X 轴原始比力 $f_{b,x}$ 修正为真实运动学加速度，同时将支撑面法向倾角容限由 `2°` 放宽至 `12°`：

     $$a_{\mathrm{kin},x} = f_{b,x} + \left(\mathbf{R}_{wb}^{\mathrm{T}}\mathbf{g}_w\right)_x \qquad (2.3)$$

6. **保持交叉协方差的严格正定（SPD）子空间协方差还原**（[`laserMapping.cpp`](catkin_ws/src/FAST_LIO/src/laserMapping.cpp)）
   - 在 IEKF 更新前缓存先验协方差 $\mathbf{P}^-$，退化投影后将先验—后验信息收缩矩阵的正半定部分沿退化子空间算子 $\mathbf{Q} = \mathbf{I} - \mathbf{M}$ 回填，代码逐帧执行 $\mathrm{LDL}^{\mathrm{T}}$ 正定校验：

     $$\mathbf{P}_{\mathrm{sync}} = \mathbf{P}^{+} + \mathbf{Q}\left(\mathbf{P}^{-} - \mathbf{P}^{+}\right)_{+}\mathbf{Q}^{\mathrm{T}}, \qquad \mathbf{Q} = \mathbf{I} - \mathbf{M} \qquad (2.4)$$

<div align="center">
  <img src="results/r1_evaluation/figures/fig_eq_lio_plus_innovations.jpg" width="96%" alt="Eq-LIO+ Four Core Algorithmic Innovations"/>
  <p><em>图 2.2 Eq-LIO+ 四大核心算法改进机理与前后对照（失败诊断 → 原理求解）</em></p>
</div>

---

<a id="reloc"></a>
## 🔄 4. Gazebo 仿真与 3D 建图/重定位闭环

系统基于 `degenerate_corridor.world` 搭建了全长约 135 m 的三区段 S 型退化走廊仿真环境（Zone A 起始特征区 `26.5 × 14.0 m` → Zone B **105 m 光滑平行纯退化长走廊** → Zone C 终端特征区 `22.0 × 15.6 m`），并集成了离线 3D 关键帧地图导出与两阶段在线全局重定位节点 [`fast_lio_reloc`](catkin_ws/src/fast_lio_reloc)（**Scan Context 全局粗定位 → NDT + ICP 级联精配准**）。

<div align="center">
  <img src="results/r1_evaluation/figures/fig_eq_lio_plus_reloc_workflow.jpg" width="96%" alt="Gazebo Simulation, 3D Prior Mapping and Online Global Relocalization Workflow"/>
  <p><em>图 2.3 Gazebo 退化走廊仿真、离线 3D 先验地图构建与跨工况在线全局重定位闭环流程</em></p>
</div>

### 4.1 Gazebo 仿真环境结构与真实 3D 点云建图对比

<div align="center">
  <img src="results/r1_evaluation/figures/fig_gazebo_scene_and_3d_mapping.png" width="95%" alt="Gazebo World Layout and Real 3D Point Cloud Mapping Comparison"/>
  <p><em>图 3.1 Gazebo 105 m 退化走廊仿真环境结构（a）及 blindwave 工况真实 3D 点云建图对比（b–c）</em></p>
</div>

### 4.2 3D 先验建图与跨工况在线全局重定位闭环定量结果（`blindwave → stdmix`）

| 评估维度 | 测试指标 | 实测结果 | 说明与对比 |
| :--- | :--- | :---: | :--- |
| **3D 先验地图质量** | 点云规模 / 关键帧数量 | `103,915 点 / 84 关键帧` | `0.15 m` 体素降采样，走廊与房间无重影（图 3.1(c)） |
| **全局初始化收敛** | 首次 Scan Context + NDT/ICP | `kf=0, RMSE=0.0749 m, inlier=1.00` | 无初始位姿先验自动全局收敛 |
| **持续在线跟踪** | 有效更新次数 / 内点率 | `72 次跟踪更新 / 全程 inlier=1.00` | 无跳变、无失锁 |
| **闭环定位精度** | `/localization/odometry` APE RMSE | **`0.0215 m (2.15 cm)`** | **优于纯前端 `2.50 cm`；原基线走廊 Z 漂移达 `3–4.6 m`** |
| **位姿—地图一致性** | 在线点云变换最大偏差 | **$1.04 \times 10^{-6}\ \mathrm{m}$** | 153,515 点全量核验（`< 1.05 μm`），严格无后处理偏移 |

<div align="center">
  <img src="results/r1_evaluation/figures/fig4_3d_mapping_and_relocalization.png" width="95%" alt="3D Prior Map and Online Relocalization Closed-Loop"/>
  <p><em>图 4.6 3D 先验点云地图（a）及 stdmix 跨工况在线全局重定位闭环轨迹与瞬时误差对比（b–c）</em></p>
</div>

---

<a id="experiments"></a>
## 📊 5. 跨平台定量实验分析（21 场景）

完整可机读实验指标保存在 [`results/r1_evaluation/summary_metrics.csv`](results/r1_evaluation/summary_metrics.csv) 与 [`results/r1_evaluation/generalized_degeneracy_metrics.csv`](results/r1_evaluation/generalized_degeneracy_metrics.csv)。

<div align="center">
  <img src="results/r1_evaluation/figures/fig_eq_lio_plus_benchmark_overview.jpg" width="96%" alt="21-Scenario Multi-Platform Benchmark Overview and Capability Matrix"/>
  <p><em>图 4.1 Eq-LIO+ 21 场景跨平台评测全景（a）、算法演进能力对比矩阵（b）与核心量化收益总览（c）</em></p>
</div>

### 5.1 Gazebo 标准 105 m 退化走廊 5 种工况（世界坐标 3D APE RMSE [m]）

| 仿真工况 | 运动特征说明 | Baseline | Gate-LIO | Uncert-LIO | Eq-LIO | **Eq-LIO+ (最终版)** | 相对 Baseline |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `std1` | 标准匀速穿越 105 m 走廊 | 16.2119 | 0.0361 | 0.0359 | 0.0381 | **0.0378** | **-99.77%** |
| `rev1` | 反向行驶穿越走廊 | 0.5350 | 0.0185 | 0.0183 | 0.0166 | **0.0170** | **-96.82%** |
| `blindstop` | 走廊中途停走再起步 | 19.2897 | 0.0580 | 0.0571 | 0.0582 | **0.0582** | **-99.70%** |
| `blindwave` | 走廊内连续变速弯行 | 20.7253 | 0.0764 | 0.0756 | 0.0755 | **0.0766** | **-99.63%** |
| `stdmix`（留出） | 三次停车混合工况 | 41.3483 | 0.1319 | 0.1238 | 0.1214 | **0.1267** | **-99.69%** |

<div align="center">
  <img src="results/r1_evaluation/figures/fig1_gazebo_corridor_comparison.png" width="95%" alt="Gazebo 105m Degenerate Corridor 5-Scenario Comparison"/>
  <p><em>图 4.2 Gazebo 105 m 退化走廊 5 种标准工况 APE RMSE 对比及 blindwave / stdmix 实时误差演化曲线</em></p>
</div>

### 5.2 广义退化泛化压力测试（零 `LIO_FLOOR_Z` 配置，3D APE RMSE [m]）

| 压力测试工况 | 泛化挑战描述 | Baseline | Uncert-LIO | Eq-LIO | **Eq-LIO+ (最终版)** | 较 Eq-LIO | Z 轴 RMSE |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `blindwave_tall` | 雷达抬高 `+0.35 m`（零改参） | 29.3741 | 0.6950 | 4.8824 | **0.0776** | **-98.41%** | `1.7 mm` |
| `blindwave_slope` | 4° 持续爬坡走廊（爬升 `7.3 m`） | 23.3660 | 1166.8 (发散) | 1212.3 (发散) | **0.4579** | **-99.96%** | `1.5 mm` |
| `blindwave_tall_slope` | 抬高 `+0.35 m` + 4° 爬坡叠加 | 25.1462 | 68.06 (发散) | 72.74 (发散) | **0.4640** | **-99.36%** | `1.5 mm` |

<div align="center">
  <img src="results/r1_evaluation/figures/fig5_generalized_degeneracy_stress_test.png" width="95%" alt="Generalized Degeneracy Stress Test and KITTI Zero-False-Trigger Gains"/>
  <p><em>图 4.3 跨雷达高度与 4° 爬坡广义退化压力测试（a–b）及 KITTI 零误触发带来的真实道路精度跃升（c）</em></p>
</div>

### 5.3 公开真实数据集跨平台验证（KITTI / NCLT / NTU VIRAL，13 条序列）

| 数据集 | 序列 | Baseline | Gate-LIO | Uncert-LIO | Eq-LIO | **Eq-LIO+ ATE [m]** | **Eq-LIO+ 百米漂移 / 安全** |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| KITTI 开发 | `k0016` | 113.26 (失跟) | 0.5931 | 0.6108 | 0.5980 | **0.5940** | 0.763% |
| KITTI 开发 | `k0020` | 2.2043 | 0.9614 | 0.9620 | 0.9559 | **0.9667** | 0.690% |
| KITTI 开发 | `k0027` | 0.9703 | 0.8001 | 0.6301 | 0.6738 | **0.6204** | 0.691% |
| KITTI 开发 | `k0034` | 2.5478 | 2.3300 | 2.2809 | 2.2539 | **2.3109** | 0.830% |
| KITTI 留出 | `k0091` | 0.2602 | 0.2588 | 0.2647 | 0.2648 | **0.2647** | 2.601% |
| KITTI 留出 | `k0011` | 17.0483 | 31.4150 | 1.5917 | 0.6147 | **0.2362** | 1.204% |
| KITTI 留出 | `k0051` | 17.1362 | 41.6503 | 1.2083 | 1.5777 | **1.1793** | 2.242% |
| KITTI 留出 | `k0033` | 5.5771 | 2.1671 | 2.0311 | 2.4794 | **3.7138** | 1.106% |
| **KITTI 8 序列** | **几何均值 vs Eq-LIO** | — | — | +6.4% | 1.000 (基准) | **-10.6% (0.894)** | **-7.1% (0.929)** |
| NCLT 实车 | `n9` (1.1 km) | 0.8832 | 0.8726 | 0.8648 | 0.8945 | **0.8945** | 1.357% |
| NCLT 实车 | `n5full` (3.2 km) | 1.2997 | 1.3586 | 1.4082 | 1.4135 | **1.4135** | 1.395% |
| NCLT 超长 | `n10` (4.5 km) | 1298.0 (失跟) | 6.9000 | 6.4632 | 6.7781 | **6.7781** (Z 轴 -20.7%) | 1.344% |
| VIRAL 飞行 | `spms_03` (UAV) | 0.3684 | 0.0850 | 0.0907 | 0.0901 | **0.0901** | **0 误触发** |
| VIRAL 飞行 | `sbs_02` (UAV) | 0.0342 | 0.0352 | 0.0629 | 0.0337 | **0.0335** | **0 误触发** |

<div align="center">
  <img src="results/r1_evaluation/figures/fig2_kitti_real_world_comparison.png" width="95%" alt="KITTI Real-World Road Generalization"/>
  <p><em>图 4.4 KITTI 真实道路泛化对比：k0016（a）、k0011 留出序列（b）误差曲线及 KITTI/NCLT 多序列 ATE 对比（c）</em></p>
</div>

<div align="center">
  <img src="results/r1_evaluation/figures/fig3_ablation_and_cross_platform.png" width="92%" alt="Front-End Ablation Progression and Cross-Platform UAV Safety"/>
  <p><em>图 4.5 8 条 KITTI 序列前端消融几何均值递进收益（a）及 NTU VIRAL 无人机跨平台零误触发验证（b）</em></p>
</div>

### 5.4 局限性与后续展望

1. **超长公里级纯盲区漂移上限**：数百米至公里级完全无特征隧道内，纯 LiDAR-IMU 在纵轴本质不可观，需融合轮速编码器或外部信标突破惯导积分漂移上限；
2. **非平面/非结构化多轴退化**：当前支撑面建模面向近似平面通道，圆柱曲面隧道与连续台阶地形可进一步扩展为通用曲面/多轴概率退化模型；
3. **真机实测验证**：目前退化走廊与重定位闭环主要在 Gazebo 高保真仿真与公开实车数据集上完成，后续将迁移至真实轮式/四足机器人验证。

---

<a id="quickstart"></a>
## 📦 6. 仓库结构与复现指南（ROS 1 Noetic）

### 6.1 仓库目录结构

```text
Robotic-SLAM/ (branch: feat/r1-lio-optimization)
├── README.md                                            # 论文主页式项目总览、演示视频、实验结果与文献索引
├── docs/
│   ├── report/
│   │   ├── HW3_Eq-LIO+_课程报告初稿.docx                  # 最终课程报告（原生 OMML 公式 + 黑白三线表 + 10 张科研图）
│   │   └── HW3_Eq-LIO+_课程报告初稿.pdf                   # GitHub 在线预览版 PDF（22 页）
│   ├── HW3_复现与上手指南.md                              # 原小组环境上手指南
│   └── HW3_项目详细说明文档.md                            # 原小组项目设计文档
├── assets/
│   └── demos/
│       ├── demo1_corridor_3d_mapping.{gif,mp4}          # Demo 1: 105 m 退化走廊实时 3D 建图（Baseline vs Eq-LIO+）
│       ├── demo2_generalized_slope_stress.{gif,mp4}     # Demo 2: 4° 爬坡与 +0.35 m 抬高雷达泛化压力测试
│       └── demo3_3d_prior_relocalization.{gif,mp4}      # Demo 3: 3D 先验地图与跨工况在线全局重定位闭环
├── catkin_ws/src/
│   ├── FAST_LIO/                                        # [核心算法] Eq-LIO+ 前端（默认 mode:=X2，零 LIO_FLOOR_Z）
│   │   ├── launch/mapping_r1.launch                     # 一键启动建图与先验地图导出
│   │   └── src/
│   │       ├── laserMapping.cpp                         # 保序各向异性 Fisher 均衡 + SPD 协方差还原 + 边界插值
│   │       ├── joint.hpp                                # 中心化 PCA 平面不确定度 + Schur 混合后验 ESKF
│   │       ├── corridor.hpp                             # 在线地面高度自标定 + 静止启动门控 + 12° 坡道支撑面
│   │       ├── structure.hpp                            # 相对离地高度自适应走廊结构主轴估计
│   │       ├── tracker.hpp                              # 相对离地高度壁面几何路标与纵轴运动跟踪
│   │       ├── fuse.hpp                                 # 实时 ESKF 重力补偿坡道纵轴运动学
│   │       └── IMU_Processing.hpp                       # 精确扫描起止边界 IMU 截断插值
│   ├── fast_lio_reloc/                                  # Scan Context + NDT/ICP 两阶段先验地图全局重定位节点
│   ├── hw3_sim/                                         # Gazebo 105 m S 型退化走廊仿真环境与自动驾驶脚本
│   └── livox_ros_driver/                                # Livox 驱动依赖
├── results/r1_evaluation/
│   ├── summary_metrics.csv                              # 18 序列跨平台定量对比指标
│   ├── generalized_degeneracy_metrics.csv               # 跨高度 & 4° 爬坡广义退化压力测试指标
│   ├── reloc_check.json / reloc_errors.json             # 在线重定位闭环与点云一致性核验记录
│   └── figures/                                         # 全部 10 张报告高分辨率科研图（fig0 / innovations / workflow / overview / gazebo_3d / fig1–fig5）
└── scripts/
    ├── plot_paper_figures_x2.py                         # 一键生成 Eq-LIO+ 真实 3D 建图与对比图
    ├── plot_eq_lio_plus_figure.py                       # 一键生成广义退化压力测试 fig5
    ├── plot_r1_visualizations.py                        # 一键生成跨数据集与重定位 fig1–fig4
    └── generate_demo_videos.py                          # 一键渲染 3 组真实数据 Demo 视频帧
```

### 6.2 编译与一键运行

```bash
# 1. 编译 ROS 1 Noetic 工作区
source /opt/ros/noetic/setup.bash
cd catkin_ws
catkin_make -j4
source devel/setup.bash

# 2. 运行 Eq-LIO+ 前端（默认 mode:=X2，无需任何 LIO_FLOOR_Z 硬编码）
roslaunch fast_lio mapping_r1.launch config:=$(rospack find fast_lio)/config/sim.yaml

# 3. 导出 3D 先验点云地图与关键帧库（用于后续重定位）
roslaunch fast_lio mapping_r1.launch \
  config:=$(rospack find fast_lio)/config/sim.yaml \
  save:=true map_dir:=/tmp/eq_lio_plus_map
```

> 消融对比切换方式：在 `roslaunch` 命令中传入 `mode:=B`（Baseline）、`mode:=F1`（Gate-LIO）、`mode:=U2`（Uncert-LIO）、`mode:=R1`（Eq-LIO）或 `mode:=X2`（Eq-LIO+）。

```bash
# 4. 基于先验地图的在线全局重定位（三终端并行）
# 终端 1：启动 Eq-LIO+ 前端
roslaunch fast_lio mapping_r1.launch config:=$(rospack find fast_lio)/config/sim.yaml
# 终端 2：启动 Scan Context + NDT/ICP 重定位节点
roslaunch fast_lio_reloc relocalization.launch map_dir:=/tmp/eq_lio_plus_map
# 终端 3：回放跨工况 rosbag
rosbag play stdmix.bag --clock
```

---

<a id="team-refs"></a>
## 👥 7. 小组分工与参考文献

### 7.1 小组成员分工（共 4 人）

| 人员 | 角色定位 | 主要工作内容 |
| :---: | :---: | :--- |
| **组员 1** | 核心算法研发与前端调优 | 负责 `Eq-LIO+ (X2)` 全部核心前端算法设计与 C++ 实现（中心化 PCA 平面不确定度、零超参保序 Fisher 均衡、混合后验 ESKF、在线高度自标定与坡道重力补偿、SPD 协方差还原）；主导消融与广义退化压力测试；撰写第 2 章核心算法并审核第 4 章结论。 |
| **组员 2** | 文献调研与基线复现 | 调研退化 LIO 与先验重定位文献；搭建 ROS 1 Noetic 基础运行环境并复现原始 Baseline / Gate-LIO；整理 KITTI、NCLT、NTU VIRAL 公开数据集与真值配置；撰写第 1 章（引言）与第 6 章（参考文献）。 |
| **组员 3** | Gazebo 仿真与建图/重定位闭环 | 维护 Gazebo 105 m 退化走廊仿真环境（`hw3_sim`）与多工况自动驾驶脚本；导出 3D 先验点云地图与关键帧库，验证 `fast_lio_reloc` 在线重定位闭环；负责第 2.4、3.2 与 3.4 节仿真与重定位部分。 |
| **组员 4** | 定量评测、可视化与全稿统稿 | 编写并运行跨数据集轨迹评测脚本（APE/ATE/百米漂移/RPE/ESKF 一致性检查），绘制并校对全部对比图表、Demo 视频与三线表；负责第 3.1/3.3 节、第 4 章结果整理、第 5 章汇总及最终 Word 全文校对。 |

### 7.2 参考文献（GB/T 7714-2015）

1. KOVAL A, KANELLAKIS C, NIKOLAKOPOULOS G. Evaluation of Lidar-based 3D SLAM algorithms in SubT environment[J]. *IFAC-PapersOnLine*, 2022, 55(38): 126-131. [[DOI](https://doi.org/10.1016/j.ifacol.2022.11.172)]
2. ZHANG J, SINGH S. LOAM: Lidar Odometry and Mapping in Real-time[C]// *Proceedings of the 10th Robotics: Science and Systems (RSS)*. Berkeley: RSS Foundation, 2014. [[PDF](https://www.roboticsproceedings.org/rss10/p07.pdf)]
3. QIN T, CAO S. Advanced implementation of LOAM (A-LOAM)[EB/OL]. (2019-01-18)[2026-12-26]. [[GitHub](https://github.com/HKUST-Aerial-Robotics/A-LOAM)]
4. WANG H, WANG C, CHEN C L, et al. F-LOAM: Fast LiDAR Odometry and Mapping[C]// *2021 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*. Prague: IEEE, 2021: 4390-4396. [[arXiv](https://arxiv.org/abs/2107.00822)]
5. WANG H, WANG C, XIE L. Intensity Scan Context: Coding Intensity and Geometry Relations for Loop Closure Detection[C]// *2020 IEEE International Conference on Robotics and Automation (ICRA)*. Paris: IEEE, 2020: 2095-2101. [[arXiv](https://arxiv.org/abs/2003.05656)]
6. YOKOZUKA M, KOIDE K, OISHI S, et al. LiTAMIN: LiDAR-based Tracking and Mapping by Stabilized ICP for Geometry Approximation with Normal Distributions[C]// *2020 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*. Las Vegas: IEEE, 2020: 5143-5150. [[IEEE](https://ieeexplore.ieee.org/document/9340774)]
7. SHAN T, ENGLOT B, MEYERS D, et al. LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping[C]// *2020 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*. Las Vegas: IEEE, 2020: 5135-5142. [[arXiv](https://arxiv.org/abs/2007.00258)]
8. XU W, CAI Y, HE D, et al. FAST-LIO2: Fast Direct LiDAR-Inertial Odometry[J]. *IEEE Transactions on Robotics*, 2022, 38(4): 2053-2073. [[arXiv](https://arxiv.org/abs/2107.06829)] [[GitHub](https://github.com/hku-mars/FAST_LIO)]
9. CAI Y, XU W, ZHANG F. ikd-Tree: An Incremental K-D Tree for Robotic Applications[EB/OL]. (2021-02-22)[2026-12-26]. [[arXiv](https://arxiv.org/abs/2102.10808)]
10. KIM G, KIM A. Scan Context: Egocentric Spatial Descriptor for Place Recognition Within 3D Point Cloud Map[C]// *2018 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*. Madrid: IEEE, 2018: 4802-4809. [[IEEE](https://ieeexplore.ieee.org/document/8593953)]
11. ZHANG J, KAESS M, SINGH S. On Degeneracy of Optimization-Based State Estimation Problems[C]// *2016 IEEE International Conference on Robotics and Automation (ICRA)*. Stockholm: IEEE, 2016: 809-816. [[IEEE](https://ieeexplore.ieee.org/document/7487211)]
