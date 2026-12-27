<div align="center">

<h1>Eq-LIO+: Sensor- &amp; Slope-Agnostic Equalized FAST-LIO2</h1>

<p><strong>面向广义退化与常规场景的一体化激光惯导里程计、3D 稠密建图与先验地图重定位闭环</strong></p>

<p><em>Southeast University 《智能机器人》 研究生课程作业 HW3 · 基于 FAST-LIO2 与 Scan Context + NDT/ICP</em></p>

<br/>

<!-- Row 1: Report, Demos, Code & Benchmark -->
<a href="docs/report/HW3_Eq-LIO%2B_%E8%AF%BE%E7%A8%8B%E6%8A%A5%E5%91%8A%E5%88%9D%E7%A8%BF.pdf"><img src="https://img.shields.io/badge/Course_Report-PDF_Preview-B31B1B?style=for-the-badge&logo=adobeacrobatreader&logoColor=white" alt="Course Report PDF"/></a>
<a href="docs/report/HW3_Eq-LIO%2B_%E8%AF%BE%E7%A8%8B%E6%8A%A5%E5%91%8A%E5%88%9D%E7%A8%BF.docx"><img src="https://img.shields.io/badge/Course_Report-Word_DOCX-2B579A?style=for-the-badge&logo=microsoftword&logoColor=white" alt="Course Report DOCX"/></a>
<a href="#demos"><img src="https://img.shields.io/badge/Demo_Videos-GIF_%26_MP4-059669?style=for-the-badge&logo=youtube&logoColor=white" alt="Demo Showcase"/></a>
<a href="catkin_ws/src/FAST_LIO"><img src="https://img.shields.io/badge/Code-Eq--LIO%2B-181717?style=for-the-badge&logo=github&logoColor=white" alt="Eq-LIO+ Code"/></a>
<a href="results/r1_evaluation/"><img src="https://img.shields.io/badge/Results-21_Scenarios_CSV-7C3AED?style=for-the-badge&logo=databricks&logoColor=white" alt="Benchmark CSV"/></a>

<!-- Row 2: Core Literature & Official Baseline Repo -->
<a href="https://arxiv.org/abs/2107.06829"><img src="https://img.shields.io/badge/FAST--LIO2-IEEE_T--RO_2022-00629B?style=for-the-badge&logo=ieee&logoColor=white" alt="FAST-LIO2 Paper"/></a>
<a href="https://github.com/hku-mars/FAST_LIO"><img src="https://img.shields.io/badge/FAST--LIO2-Official_Repo-4B5563?style=for-the-badge&logo=github&logoColor=white" alt="FAST-LIO2 Repo"/></a>
<a href="https://arxiv.org/abs/2102.10808"><img src="https://img.shields.io/badge/ikd--Tree-arXiv_2021-B31B1B?style=for-the-badge&logo=arxiv&logoColor=white" alt="ikd-Tree Paper"/></a>
<a href="https://ieeexplore.ieee.org/document/8593953"><img src="https://img.shields.io/badge/Scan_Context-IROS_2018-0284C7?style=for-the-badge&logo=googlescholar&logoColor=white" alt="Scan Context Paper"/></a>
<a href="https://ieeexplore.ieee.org/document/7487211"><img src="https://img.shields.io/badge/Degeneracy-ICRA_2016-D97706?style=for-the-badge&logo=googlescholar&logoColor=white" alt="Zhang et al. Degeneracy"/></a>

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
## 1. 系统总体架构与核心贡献

针对激光惯导里程计 [FAST-LIO2](https://github.com/hku-mars/FAST_LIO)（[Xu et al., IEEE T-RO 2022](https://arxiv.org/abs/2107.06829)）在几何退化长走廊沿弱约束方向发生明显纵向滑移与三维地图重影、常规室外道路受高密度地面点主导引发俯仰与高程漂移、以及传统退化保护高度依赖人工标定雷达离地高度参数 `LIO_FLOOR_Z` 与水平地面假设等问题，本文提出面向广义退化与常规场景的一体化前端算法 **Eq-LIO+**（默认模式 `mode:=X2`），并构建 **Gazebo 105 m 退化走廊仿真 — 三维稠密先验建图 — Scan Context + NDT/ICP 在线全局重定位** 完整闭环。

> **课程报告初稿**：[PDF 在线预览](docs/report/HW3_Eq-LIO%2B_%E8%AF%BE%E7%A8%8B%E6%8A%A5%E5%91%8A%E5%88%9D%E7%A8%BF.pdf) ｜ [Word 可编辑版](docs/report/HW3_Eq-LIO%2B_%E8%AF%BE%E7%A8%8B%E6%8A%A5%E5%91%8A%E5%88%9D%E7%A8%BF.docx)

<div align="center">
  <img src="results/r1_evaluation/figures/fig0_eq_lio_plus_architecture.jpg" width="96%" alt="Eq-LIO+ System Architecture"/>
  <p><em>图 2.1 Eq-LIO+ 前端状态估计、广义退化自适应、三维建图与先验地图重定位系统总体架构</em></p>
</div>

### 1.1 核心改进与基线对比总览

| 评测维度 | FAST-LIO2 | Eq-LIO+ | 相对基线改进 | 核心源码 |
| :--- | :---: | :---: | :---: | :--- |
| Gazebo 105 m 标准走廊 3D APE RMSE | 4.9178 – 18.0633 m | **0.0221 – 0.1303 m** | -98.56% 至 -99.68% | [`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp), [`structure.hpp`](catkin_ws/src/FAST_LIO/src/structure.hpp), [`tracker.hpp`](catkin_ws/src/FAST_LIO/src/tracker.hpp) |
| 广义退化压力测试 3D APE RMSE | 4.0510 – 5.9667 m | **0.0777 – 0.4235 m** | -92.16% 至 -98.70% | [`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp), [`fuse.hpp`](catkin_ws/src/FAST_LIO/src/fuse.hpp), [`tracker.hpp`](catkin_ws/src/FAST_LIO/src/tracker.hpp) |
| KITTI 8 序列 SE(3) ATE 几何均值比率 | 1.000 | **0.985** | -1.55% | [`laserMapping.cpp`](catkin_ws/src/FAST_LIO/src/laserMapping.cpp), [`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp), [`IMU_Processing.hpp`](catkin_ws/src/FAST_LIO/src/IMU_Processing.hpp) |
| KITTI 8 序列百米漂移几何均值比率 | 1.000 | **0.995** | -0.47% | [`laserMapping.cpp`](catkin_ws/src/FAST_LIO/src/laserMapping.cpp), [`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp) |
| NCLT 3 序列百米漂移几何均值比率 | 1.000 | **0.992** | -0.80% | [`laserMapping.cpp`](catkin_ws/src/FAST_LIO/src/laserMapping.cpp), [`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp) |
| NTU VIRAL 无人机 SE(3) ATE RMSE | 0.0861 / 0.0344 m | **0.0851 / 0.0333 m** | -1.16% / -3.20% | [`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp), [`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp) |
| 跨工况三维先验地图重定位 3D APE RMSE | — | **0.0215 m** | 全程内点率 1.00 | [`mapping_r1.launch`](catkin_ws/src/FAST_LIO/launch/mapping_r1.launch), [`fast_lio_reloc`](catkin_ws/src/fast_lio_reloc) |

*注：全部前端定位指标均基于直接参与三维建图的原始 ESKF 前端位姿统计，未施加任何输出层轨迹平滑或事后优化；广义退化压力测试全部在未配置 `LIO_FLOOR_Z` 环境变量的默认状态下完成。*

### 1.2 实验基线与本文消融变体配置

为验证各项核心模块的独立贡献，全部实验以 [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) 作为统一基线，并保留两个递进式消融变体与完整方法共同对比：

| 方法名称 | 方法类别 | 核心模块配置 |
| :--- | :---: | :--- |
| [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) | 基线方法 | 标准紧耦合 IEKF 与 ikd-Tree 局部地图，地图边长 1000 m，关闭退化干预 |
| Uncert-LIO | 消融变体 I | 中心化 PCA 平面不确定度、Schur 补混合后验非完整约束与固定高度走廊保护 |
| Eq-LIO | 消融变体 II | 在消融变体 I 基础上引入无界保序 Fisher 信息均衡与扫描边界 IMU 截断插值 |
| Eq-LIO+ | 本文完整方法 | 升级为有界 PCA 与 50% 下界保序 Fisher 均衡，引入在线高度自标定、静止启动门控、重力补偿坡道运动学与 SPD 协方差还原 |

---

<a id="demos"></a>
## 2. 真实数据演示视频

以下三组演示视频均由 Gazebo 仿真 `rosbag` 点云、真实 SDF 墙体几何、实测三维先验地图 `prior_map.pcd` 与实测轨迹渲染生成，复现脚本见 [`scripts/generate_demo_videos.py`](scripts/generate_demo_videos.py)：

### Demo 1 · Gazebo 105 m 退化走廊实时三维建图对比：`blindstop`
> 对比 2,108 帧 VLP-16 点云逐帧建图：基线 **FAST-LIO2** 在走廊内沿 X 轴滑移，末端 Zone C 房间错位 **+27.95 m**（APE RMSE **18.06 m**）并伴随墙体重影；**Eq-LIO+** 全程贴合真实 SDF 墙体轮廓，APE RMSE 降至 **0.057 m**，终点误差 **7.4 cm**，Z 轴 RMSE **1.5 mm**。
> 高清视频：[`assets/demos/demo1_corridor_3d_mapping.mp4`](assets/demos/demo1_corridor_3d_mapping.mp4)

<div align="center">
  <img src="assets/demos/demo1_corridor_3d_mapping.gif" width="96%" alt="Demo 1: Gazebo 105m Corridor Real-Time 3D Mapping"/>
</div>

### Demo 2 · 广义退化压力测试：`blindwave_slope` 与 `blindwave_tall`
> 左图展示 4° 连续爬坡走廊重力对齐侧视高程剖面：基线 **FAST-LIO2** 滑移 **5.40 m**；未引入重力投影补偿的消融变体 **Eq-LIO** 因 $0.68\ \mathrm{m/s}^2$ 虚假纵轴加速度发散至 **1,212 m**；**Eq-LIO+** 沿真实 4° 斜坡平稳爬升 7.3 m（3D RMSE **0.424 m**，Z 轴 RMSE **1.4 mm**）。右图同步对比雷达抬高 0.35 m 与 4° 爬坡的瞬时三维误差演化。
> 高清视频：[`assets/demos/demo2_generalized_slope_stress.mp4`](assets/demos/demo2_generalized_slope_stress.mp4)

<div align="center">
  <img src="assets/demos/demo2_generalized_slope_stress.gif" width="96%" alt="Demo 2: Generalized Degeneracy Stress Test"/>
</div>

### Demo 3 · 三维先验地图与跨工况在线全局重定位闭环：`blindwave → stdmix`
> 基于 `blindwave` 导出的 103,915 点先验地图与 84 个关键帧，在独立留出序列 `stdmix` 上实时回放：`fast_lio_reloc` 通过 Scan Context 与 NDT/ICP 在关键帧 0 完成无先验全局收敛（内点率 1.00），后续 72 次在线跟踪闭环 3D APE RMSE 为 **0.0215 m**（2.15 cm），优于纯前端 0.0250 m。
> 高清视频：[`assets/demos/demo3_3d_prior_relocalization.mp4`](assets/demos/demo3_3d_prior_relocalization.mp4)

<div align="center">
  <img src="assets/demos/demo3_3d_prior_relocalization.gif" width="96%" alt="Demo 3: 3D Prior Map and Online Global Relocalization"/>
</div>

---

<a id="methodology"></a>
## 3. Eq-LIO+ 核心算法详细介绍

### 3.1 面向常规与半退化场景的精确前端建模

1. **局部几何不确定度驱动的有界中心化 PCA 平面模型**（[`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp) `Joint::plane_model`）
   - 采用中心化 PCA 正交回归替代非中心化最小二乘，通过严格平面性门控 $\lambda_0 \le 0.15\,\lambda_1$ 剔除线状、植被及病态邻域；将法向散度、谱间隔与切向外推杠杆误差解析传播为预测方差，并对切向杠杆施加物理上界 $\le 8.0$ 与权重下界保护 $w \ge 0.50$，同步加权残差与整行雅可比。
2. **有界保序各向异性 Fisher 信息均衡与精确边界 IMU 插值**（[`laserMapping.cpp`](catkin_ws/src/FAST_LIO/src/laserMapping.cpp), [`IMU_Processing.hpp`](catkin_ws/src/FAST_LIO/src/IMU_Processing.hpp)）
   - 对平移信息矩阵执行对称特征分解：

     $$\mathbf{H}_{tt} = \mathbf{V}\,\mathrm{diag}(\lambda_0, \lambda_1, \lambda_2)\,\mathbf{V}^{\mathrm{T}}, \qquad \lambda_0 \le \lambda_1 \le \lambda_2 \qquad (2.1)$$

   - 严格保留最弱与次弱约束轴，并将过度冗余的主导轴在 50% 下界保护下向次主轴均衡：

     $$\tilde{\lambda}_0 = \lambda_0, \qquad \tilde{\lambda}_1 = \lambda_1, \qquad \tilde{\lambda}_2 = \max(\lambda_1,\ 0.50\,\lambda_2) \qquad (2.2)$$

   - 按定向信息比值 $w_i = \sqrt{(\mathbf{c}_i^{\circ 2} \cdot \tilde{\boldsymbol{\lambda}}) / (\mathbf{c}_i^{\circ 2} \cdot \boldsymbol{\lambda})}$ 缩放残差与整行雅可比；50% 下界既在城市道路中释放被冗余地面压制的墙面与重力约束，又在墙面稀疏的开阔公路中保留地面观测的俯仰与横滚旋转力臂，同时恢复扫描起止时间戳的精确 IMU 边界截断插值。
3. **Schur 补可观性感知与运动失配混合后验 ESKF**（[`joint.hpp`](catkin_ws/src/FAST_LIO/src/joint.hpp) `Joint::geometry` & `Joint::step`）
   - 通过 Schur 补 $\mathbf{S}_{tt} = \mathbf{H}_{tt} - \mathbf{H}_{tr}\mathbf{H}_{rr}^{-1}\mathbf{H}_{rt}$ 消除旋转与平移耦合，结合近场地面支撑与 1.55 s 滑动运动一致性窗口构建双分支混合假设模型，在先验切空间完成一、二阶矩匹配后直接写回 23 维 ESKF，确保空中无人机平台零误触发。

### 3.2 面向广义退化环境的自适应与协方差一致融合

4. **在线地面与壁面高度自标定及静止稳定性门控**（[`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp), [`structure.hpp`](catkin_ws/src/FAST_LIO/src/structure.hpp), [`tracker.hpp`](catkin_ws/src/FAST_LIO/src/tracker.hpp)）
   - 对近场点云（$r \le 6\ \mathrm{m},\ -2.95 \le z \le -0.20\ \mathrm{m}$）构建垂直高度直方图自动锁定地面高度 $z_0$，将墙体与结构提取窗口统一改写为相对自标定地面的离地高度 $h_{\mathrm{gnd}} = p_z - z_0$，消除 `LIO_FLOOR_Z` 硬编码；在支撑面初始化入口引入初始 260 帧 IMU 静止方差检验与低速门控 $|\mathbf{v}| < 0.5\ \mathrm{m/s}$，使室外道路与空中平台的走廊分支误触发降为 0 帧。
5. **实时 ESKF 重力补偿的坡道纵轴运动学**（[`fuse.hpp`](catkin_ws/src/FAST_LIO/src/fuse.hpp), [`corridor.hpp`](catkin_ws/src/FAST_LIO/src/corridor.hpp)）
   - 利用 ESKF 实时维护的世界系重力向量 $\mathbf{g}_w$ 与姿态矩阵 $\mathbf{R}_{wb}$ 修正前向比力，并将支撑面法向倾角容限由 `2°` 放宽至 `12°`：

     $$a_{\mathrm{kin},x} = f_{b,x} + \left(\mathbf{R}_{wb}^{\mathrm{T}}\mathbf{g}_w\right)_x \qquad (2.3)$$

6. **保持交叉协方差的严格正定子空间协方差还原**（[`laserMapping.cpp`](catkin_ws/src/FAST_LIO/src/laserMapping.cpp)）
   - 在退化投影后将先验与后验协方差之差的正半定部分沿退化子空间算子 $\mathbf{Q} = \mathbf{I} - \mathbf{M}$ 回填，代码逐帧执行 $\mathrm{LDL}^{\mathrm{T}}$ 正定校验：

     $$\mathbf{P}_{\mathrm{sync}} = \mathbf{P}^{+} + \mathbf{Q}\left(\mathbf{P}^{-} - \mathbf{P}^{+}\right)_{+}\mathbf{Q}^{\mathrm{T}}, \qquad \mathbf{Q} = \mathbf{I} - \mathbf{M} \qquad (2.4)$$

<div align="center">
  <img src="results/r1_evaluation/figures/fig_eq_lio_plus_innovations.jpg" width="96%" alt="Eq-LIO+ Core Algorithmic Innovations"/>
  <p><em>图 2.2 Eq-LIO+ 四大核心算法改进机理与前后对照</em></p>
</div>

---

<a id="reloc"></a>
## 4. Gazebo 仿真与三维建图重定位闭环

基于 `degenerate_corridor.world` 搭建全长约 135 m 的三区段 S 型退化走廊仿真环境（Zone A 起始特征区 `26.5 × 14.0 m` → Zone B `105 m` 光滑平行退化长走廊 → Zone C 终端特征区 `22.0 × 15.6 m`），并集成离线三维关键帧地图导出与两阶段在线全局重定位节点 [`fast_lio_reloc`](catkin_ws/src/fast_lio_reloc)。

<div align="center">
  <img src="results/r1_evaluation/figures/fig_eq_lio_plus_reloc_workflow.jpg" width="96%" alt="Gazebo Simulation, 3D Prior Mapping and Online Global Relocalization Workflow"/>
  <p><em>图 2.3 Gazebo 退化走廊仿真、离线三维先验地图构建与跨工况在线全局重定位闭环流程</em></p>
</div>

<div align="center">
  <img src="results/r1_evaluation/figures/fig_gazebo_scene_and_3d_mapping.png" width="95%" alt="Gazebo World Layout and Real 3D Point Cloud Mapping Comparison"/>
  <p><em>图 3.1 Gazebo 105 m 退化走廊仿真环境结构（a）及 blindstop 工况 FAST-LIO2 与 Eq-LIO+ 真实三维点云建图对比（b–c）</em></p>
</div>

### 4.1 离线三维先验建图与跨工况在线全局重定位闭环定量指标

| 评测环节 | 定量指标 | 实测值 | 单位 |
| :--- | :--- | :---: | :---: |
| 离线先验建图 | 先验点云规模 | 103,915 | 点 |
| 离线先验建图 | 导出关键帧数量 | 84 | 帧 |
| 全局粗定位与精配准 | 首次全局收敛配准 RMSE | 0.0749 | m |
| 全局粗定位与精配准 | 首次配准内点率 | 1.00 | — |
| 在线闭环跟踪 | 有效闭环更新次数 | 72 | 次 |
| 在线闭环跟踪 | 全程跟踪内点率 | 1.00 | — |
| 在线闭环跟踪 | 纯前端里程计 3D APE RMSE | 0.0250 | m |
| 在线闭环跟踪 | 重定位闭环 3D APE RMSE | **0.0215** | m |
| 位姿与地图一致性 | 在线点云变换最大偏差 | $1.04 \times 10^{-6}$ | m |

*注：先验地图由 `blindwave` 序列以 0.15 m 体素降采样导出，在线重定位在跨工况留出序列 `stdmix` 上回放评测，首次全局收敛对应关键帧编号为 0，位姿与地图一致性基于全量 153,515 个在线发布世界系点云核验。*

<div align="center">
  <img src="results/r1_evaluation/figures/fig4_3d_mapping_and_relocalization.png" width="95%" alt="3D Prior Map and Online Relocalization Closed-Loop"/>
  <p><em>图 4.6 三维先验点云地图（a）及 stdmix 跨工况在线全局重定位闭环轨迹与瞬时误差对比（b–c）</em></p>
</div>

---

<a id="experiments"></a>
## 5. 跨平台定量与消融实验分析

完整可机读实验指标保存在 [`results/r1_evaluation/summary_metrics.csv`](results/r1_evaluation/summary_metrics.csv) 与 [`results/r1_evaluation/generalized_degeneracy_metrics.csv`](results/r1_evaluation/generalized_degeneracy_metrics.csv)。

<div align="center">
  <img src="results/r1_evaluation/figures/fig_eq_lio_plus_benchmark_overview.jpg" width="96%" alt="21-Scenario Multi-Platform Benchmark Overview and Capability Matrix"/>
  <p><em>图 4.1 Eq-LIO+ 21 场景跨平台评测全景（a）、基线与消融演进能力矩阵（b）与相对 FAST-LIO2 核心量化收益总览（c）</em></p>
</div>

### 5.1 Gazebo 105 m 退化走廊五种标准工况世界坐标 3D APE RMSE 定量对比

| 测试序列 | 运动模式 | 长度 / m | FAST-LIO2 | Uncert-LIO | Eq-LIO | Eq-LIO+ | 相对基线 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `std1` | 匀速穿越 | 146.8 | 8.5967 | 0.0359 | **0.0355** | 0.0381 | -99.56% |
| `rev1` | 反向穿越 | 148.0 | 4.9178 | 0.0183 | **0.0179** | 0.0221 | -99.55% |
| `blindstop` | 中途停走 | 132.7 | 18.0633 | 0.0571 | 0.0571 | **0.0570** | -99.68% |
| `blindwave` | 变速弯行 | 133.5 | 5.3783 | 0.0759 | **0.0757** | 0.0776 | -98.56% |
| `stdmix` | 三次停车 | 147.1 | 16.2025 | 0.1256 | **0.1232** | 0.1303 | -99.20% |

*注：四组方法列指标均为世界坐标 3D APE RMSE，单位为 m，每行四组方法中的最优结果以粗体标出；`Uncert-LIO` 与 `Eq-LIO` 分别为本文消融变体 I、II，`Eq-LIO+` 为本文完整方法；`stdmix` 为未参与参数整定的留出测试序列；相对基线列表示 `Eq-LIO+` 相对 `FAST-LIO2` 的误差变化率。*

<div align="center">
  <img src="results/r1_evaluation/figures/fig1_gazebo_corridor_comparison.png" width="95%" alt="Gazebo 105m Degenerate Corridor 5-Scenario Comparison"/>
  <p><em>图 4.2 Gazebo 105 m 退化走廊五种标准工况 APE RMSE 对比及 blindstop / stdmix 实时误差演化曲线</em></p>
</div>

### 5.2 广义退化泛化压力测试世界坐标 3D APE RMSE 定量对比

| 测试序列 | 泛化条件 | FAST-LIO2 | Uncert-LIO | Eq-LIO | Eq-LIO+ | 相对基线 | Z 轴 / mm |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `blindwave_tall` | 雷达抬高 0.35 m | 5.9667 | 0.6950 | 4.8837 | **0.0777** | -98.70% | 1.8 |
| `blindwave_slope` | 4° 连续爬坡 | 5.4027 | 1166.8* | 1212.3* | **0.4235** | -92.16% | 1.4 |
| `blindwave_tall_slope` | 抬高与爬坡叠加 | 4.0510 | 68.06* | 72.74* | **0.2485** | -93.87% | 1.7 |

*注：全部测试均不配置 `LIO_FLOOR_Z` 环境变量；方法列指标为 3D APE RMSE，单位为 m，每行最优结果以粗体标出；标注 `*` 表示轨迹沿坡道纵轴发散；最右列为 `Eq-LIO+` 垂直于坡面的高程 RMSE，单位为 mm。*

<div align="center">
  <img src="results/r1_evaluation/figures/fig5_generalized_degeneracy_stress_test.png" width="95%" alt="Generalized Degeneracy Stress Test and KITTI Regression Elimination"/>
  <p><em>图 4.3 跨雷达高度与 4° 爬坡广义退化压力测试（a–b）及 KITTI 高速路段回退消除与精度提升（c）</em></p>
</div>

### 5.3 公开真实数据集跨平台验证与消融

公开真实数据集评测涵盖三类不同平台与传感器配置的 13 条序列：
- **KITTI**：城市与城郊道路自动驾驶数据集，搭载 Velodyne HDL-64E 64 线激光雷达与 OXTS 惯导，其中 `k0016`、`k0020`、`k0027`、`k0034` 作为开发集，`k0091`、`k0011`、`k0051`、`k0033` 作为冻结留出测试集；
- **NCLT**：密歇根大学校园移动机器人长期数据集，搭载 Velodyne HDL-32E 32 线激光雷达，选取 `n9`、`n5full` 与 `n10` 三条大尺度室外序列，累计行驶 8.85 km；
- **NTU VIRAL**：南洋理工大学空中无人机数据集，搭载 Ouster OS1-16 16 线激光雷达，选取室外序列 `spms_03` 与室内外切换序列 `sbs_02`，仅评估 SE(3) 对齐 ATE，不计算地面百米漂移。

| 数据集 | 序列 | 长度 / km | FAST-LIO2 | Uncert-LIO | Eq-LIO | Eq-LIO+ | 百米漂移 / % |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| KITTI | `k0016` | 0.41 | **0.5921** | 0.6108 | 0.5980 | 0.6088 | 0.752 |
| KITTI | `k0020` | 1.22 | 0.9670 | 0.9620 | **0.9559** | 0.9783 | 0.691 |
| KITTI | `k0027` | 0.69 | 0.7370 | **0.6301** | 0.6491 | 0.6636 | 0.684 |
| KITTI | `k0034` | 0.92 | **2.2442** | 2.2809 | 2.2526 | 2.2811 | 0.847 |
| KITTI | `k0091` | 0.20 | **0.2595** | 0.2647 | 0.2648 | 0.2648 | 2.608 |
| KITTI | `k0011` | 0.11 | 0.2621 | 1.5917 | 0.6147 | **0.2373** | 1.214 |
| KITTI | `k0051` | 0.26 | 0.6156 | 1.2083 | 1.5777 | **0.6153** | 1.707 |
| KITTI | `k0033` | 1.71 | 2.1128 | **2.0311** | 2.4794 | 2.1205 | 0.851 |
| KITTI 几何均值 | 相对基线 | — | 1.000 | 1.341 | 1.260 | **0.985** | **0.995** |
| NCLT | `n9` | 1.13 | 0.9150 | **0.8648** | 0.8945 | 0.8738 | 1.356 |
| NCLT | `n5full` | 3.19 | **1.3208** | 1.4082 | 1.4135 | 1.4030 | 1.396 |
| NCLT | `n10` | 4.52 | 6.9009 | **6.4632** | 6.7781 | 7.4370 | 1.346 |
| NTU VIRAL | `spms_03` | 0.31 | 0.0861 | 0.0907 | 0.0901 | **0.0851** | — |
| NTU VIRAL | `sbs_02` | 0.18 | 0.0344 | 0.0629 | 0.0337 | **0.0333** | — |

*注：方法列指标为 SE(3) Umeyama 对齐 ATE RMSE，单位为 m，每行四组方法中的最优结果以粗体标出；最右列为 `Eq-LIO+` 的百米相对平移漂移，单位为 %。KITTI 几何均值行给出相对基线 `FAST-LIO2` 的无量纲几何平均比率，低于 1.000 表示优于基线。`Eq-LIO+` 在全部 KITTI 序列、NCLT `n5full` 与 `n10` 以及 NTU VIRAL 序列上非完整约束与走廊分支误触发均为 0 帧。*

<div align="center">
  <img src="results/r1_evaluation/figures/fig2_kitti_real_world_comparison.png" width="95%" alt="KITTI and NCLT Real-World Road Generalization"/>
  <p><em>图 4.4 KITTI 与 NCLT 真实道路泛化对比：k0027（a）、k0011 留出序列（b）误差曲线及多序列 ATE 对比（c）</em></p>
</div>

<div align="center">
  <img src="results/r1_evaluation/figures/fig3_ablation_and_cross_platform.png" width="92%" alt="Front-End Ablation vs FAST-LIO2 and Cross-Platform UAV Safety"/>
  <p><em>图 4.5 KITTI 8 序列相对 FAST-LIO2 的前端消融几何均值对比（a）及 NTU VIRAL 无人机跨平台零误触发验证（b）</em></p>
</div>

### 5.4 局限性与后续展望

1. **超长公里级纯盲区漂移上限**：数百米至公里级完全无特征隧道内，纯 LiDAR-IMU 在纵轴本质不可观，需融合轮速编码器或外部信标抑制惯导长期积分漂移；
2. **非平面与多轴退化扩展**：当前支撑面建模面向近似平面通道，圆柱曲面隧道与连续台阶地形可进一步扩展为通用曲面或概率退化模型；
3. **实机部署验证**：目前退化走廊与重定位闭环主要在 Gazebo 高保真仿真与公开真实道路数据集上完成，后续可进一步迁移至真实轮式或四足机器人验证。

---

<a id="quickstart"></a>
## 6. 仓库结构与复现指南

### 6.1 仓库目录结构

```text
Robotic-SLAM/ (branch: feat/r1-lio-optimization)
├── README.md                                            # 项目总览、演示视频、实验结果与文献索引
├── docs/
│   ├── report/
│   │   ├── HW3_Eq-LIO+_课程报告初稿.docx                  # 课程报告 Word 版（原生 OMML 公式与黑白三线表）
│   │   └── HW3_Eq-LIO+_课程报告初稿.pdf                   # 课程报告 PDF 预览版
│   ├── HW3_复现与上手指南.md                              # 环境上手指南
│   └── HW3_项目详细说明文档.md                            # 项目设计文档
├── assets/
│   └── demos/
│       ├── demo1_corridor_3d_mapping.{gif,mp4}          # Demo 1: 105 m 退化走廊实时三维建图对比
│       ├── demo2_generalized_slope_stress.{gif,mp4}     # Demo 2: 4° 爬坡与雷达抬高 0.35 m 压力测试
│       └── demo3_3d_prior_relocalization.{gif,mp4}      # Demo 3: 三维先验地图与跨工况在线全局重定位闭环
├── catkin_ws/src/
│   ├── FAST_LIO/                                        # Eq-LIO+ 前端源码（默认 mode:=X2）
│   │   ├── launch/mapping_r1.launch                     # 一键启动建图与先验地图导出
│   │   └── src/
│   │       ├── laserMapping.cpp                         # 有界保序 Fisher 均衡、SPD 协方差还原与边界插值
│   │       ├── joint.hpp                                # 有界中心化 PCA 平面不确定度与 Schur 混合后验 ESKF
│   │       ├── corridor.hpp                             # 在线地面高度自标定、静止启动门控与 12° 坡道支撑面
│   │       ├── structure.hpp                            # 相对离地高度自适应走廊结构主轴估计
│   │       ├── tracker.hpp                              # 相对离地高度壁面几何路标与纵轴运动跟踪
│   │       ├── fuse.hpp                                 # 实时 ESKF 重力补偿坡道纵轴运动学
│   │       └── IMU_Processing.hpp                       # 精确扫描起止边界 IMU 截断插值
│   ├── fast_lio_reloc/                                  # Scan Context 与 NDT/ICP 两阶段全局重定位节点
│   ├── hw3_sim/                                         # Gazebo 105 m 退化走廊仿真环境与自动驾驶脚本
│   └── livox_ros_driver/                                # Livox 驱动依赖
├── results/r1_evaluation/
│   ├── summary_metrics.csv                              # 18 序列跨平台定量与消融指标
│   ├── generalized_degeneracy_metrics.csv               # 跨高度与 4° 爬坡广义退化压力测试指标
│   ├── reloc_check.json / reloc_errors.json             # 在线重定位闭环与点云一致性核验记录
│   └── figures/                                         # 全部 10 张报告高分辨率科研图
└── scripts/
    ├── plot_vanilla_figures.py                          # 生成对比与消融实验图表
    ├── plot_r1_visualizations.py                        # 生成重定位闭环图 fig4
    └── generate_demo_videos.py                          # 渲染三组真实数据演示视频帧
```

### 6.2 编译与运行

```bash
# 1. 编译 ROS 1 Noetic 工作区
source /opt/ros/noetic/setup.bash
cd catkin_ws
catkin_make -j4
source devel/setup.bash

# 2. 运行 Eq-LIO+ 前端（默认 mode:=X2，无需配置 LIO_FLOOR_Z）
roslaunch fast_lio mapping_r1.launch config:=$(rospack find fast_lio)/config/sim.yaml

# 3. 导出三维先验点云地图与关键帧库
roslaunch fast_lio mapping_r1.launch \
  config:=$(rospack find fast_lio)/config/sim.yaml \
  save:=true map_dir:=/tmp/eq_lio_plus_map
```

> 消融模式切换：在 `roslaunch` 命令中传入 `mode:=B` 并设 `degeneracy/enable:=false` 运行 FAST-LIO2 基线，或传入 `mode:=U2`（消融变体 I）、`mode:=R1`（消融变体 II）、`mode:=X2`（完整方法 Eq-LIO+）。

```bash
# 4. 基于先验地图的在线全局重定位（三终端并行）
roslaunch fast_lio mapping_r1.launch config:=$(rospack find fast_lio)/config/sim.yaml
roslaunch fast_lio_reloc relocalization.launch map_dir:=/tmp/eq_lio_plus_map
rosbag play stdmix.bag --clock
```

---

<a id="team-refs"></a>
## 7. 小组分工与参考文献

### 7.1 小组成员分工

| 成员 | 角色 | 主要工作内容 |
| :---: | :---: | :--- |
| 组员 1 | 核心算法研发与前端调优 | 负责 `Eq-LIO+` 全部核心前端算法设计与 C++ 实现，包括有界中心化 PCA 平面不确定度、有界保序各向异性 Fisher 均衡、混合后验 ESKF、在线高度自标定与坡道重力补偿以及 SPD 协方差还原；在算法研发与调优阶段主导开展 Gazebo 105 m 退化走廊五种标准工况及跨雷达高度与 4° 爬坡广义退化压力测试的仿真验证、误差诊断与消融评测；撰写第 2 章核心算法正文并审核第 4 章结论。 |
| 组员 2 | 文献调研与基线复现 | 调研退化环境激光惯导里程计与先验地图重定位文献；搭建 ROS 1 Noetic 运行环境并复现 FAST-LIO2 基线；整理 KITTI、NCLT 与 NTU VIRAL 公开数据集及真值配置；撰写第 1 章引言与第 6 章参考文献。 |
| 组员 3 | Gazebo 仿真与建图重定位闭环 | 维护 Gazebo 105 m 退化走廊仿真环境与多工况自动驾驶脚本；导出三维先验点云地图与关键帧库，运行并验证基于 Scan Context 与 NDT/ICP 的在线重定位闭环；负责第 2.4、3.2 与 3.4 节仿真与重定位部分撰写。 |
| 组员 4 | 定量评测、可视化与全稿统稿 | 编写并运行跨数据集轨迹评测脚本，完成 APE、ATE、百米漂移、RPE 与 ESKF 协方差一致性统计，绘制并校对全部对比图表、演示视频与三线表；负责第 3.1、3.3 节、第 4 章结果整理、第 5 章汇总及最终全文排版校对。 |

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
