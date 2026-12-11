# 第一讲 · 一架四旋翼如何实现自主飞行

HKUST ELEC5660 · Shaojie Shen · 2026 年 2 月 3 日 · 74 页

**[第一讲 Notebook · 在线阅读代码、逐行解释和已运行结果](lecture-01.ipynb)** ｜ [在 Colab 中运行](https://colab.research.google.com/github/superboySB/HKUST-ELEC5660-Introduction-to-Aerial-Robotics/blob/learn-sb/learning/lecture-01/lecture-01.ipynb)

作业已完成：[控制器源码](../../assignments/proj1phase1/sim/controller.py) · [实验报告](project1-report.pdf) · [代码与报告 ZIP](proj1phase1_superboySB.zip)。下方按页索引可用于回查原图和研究视频。

[打开第一讲原课件](../../course_notes/L1_spring_2026.pdf) ｜ [课程仓库](https://github.com/HKUST-Aerial-Robotics/HKUST-ELEC5660-Introduction-to-Aerial-Robotics/tree/2026)

**课件索引。** 第 22 页解释为什么姿态能改变运动方向。第 45 页把机体与传感器、估计器、规划器接成闭环。第 65 页告诉你，第一个工程项目从哪一块开始搭。下文页码均指 2026 春季版。原 PDF 中的演示保留了静态画面，有些是黑帧；下文按页列出能对应到的公开演示。

## 按页读原课件

| 页码 | 内容 | 看图时抓什么 |
| --- | --- | --- |
| [1–9](../../course_notes/L1_spring_2026.pdf#page=1) | 课程目标、考核、参考书、编程环境 | 课程终点是能在室内自主飞行的系统。期中占 20%，三个项目依次占 30%、20%、30%。仿真从 Python 入手，后面进入 ROS 与 C++。 |
| [10–19](../../course_notes/L1_spring_2026.pdf#page=10) | 飞行平台的选择 | 对照固定翼、直升机和多旋翼，分别看垂直起降能力、续航及机械复杂度。第 17 页用多旋翼的发展解释微型传感器和机载计算为什么重要。 |
| [20–24](../../course_notes/L1_spring_2026.pdf#page=20) | 旋翼、转动、平移与位置的各阶导数 | 第 21 页看差动推力如何产生力矩；第 22 页看机体一倾，总推力在水平方向就有分量。第 24 页沿着位置、速度、加速度、jerk、snap 往下读，思考执行一条位置轨迹对姿态变化提出了什么要求。 |
| [25–34](../../course_notes/L1_spring_2026.pdf#page=25) | 传感器、定位和导航 | 将“我在哪里”和“前面能不能走”分开看。GPS 航点能提供目的地，近处障碍仍要靠环境感知。第 31–32 页是激光与视觉导航案例，第 34 页标出了真机硬件。 |
| [35–44](../../course_notes/L1_spring_2026.pdf#page=35) | 探索、动捕与敏捷飞行 | 第 36–37 页看未知环境中由谁决定下一个观测位置。第 39 页引入动捕，给控制实验提供外部位姿。用这个条件理解后面的抗风、竞速、载荷、接球和隧道案例。 |
| [45](../../course_notes/L1_spring_2026.pdf#page=45) | 全系统框图 | 从相机出发沿箭头读一次：估计器回答“机体怎样运动”，地图描述“障碍在哪里”，规划器决定“从哪里过”，轨迹生成与控制负责“何时到、怎样飞到”。飞行会改变下一帧观测。 |
| [46–53](../../course_notes/L1_spring_2026.pdf#page=46) | 搜救、巡检、重建、农业与配送 | 巡检要覆盖待检表面，重建要拿到有用视角，吊挂配送还要考虑载荷运动。相同的飞行平台会因为任务不同而需要不同的轨迹目标。 |
| [54–61](../../course_notes/L1_spring_2026.pdf#page=54) | 单目与 IMU、双鱼眼、集群 | 第 55 页看单机如何利用连续图像和 IMU 估计自身运动。第 59 页问“其他飞机相对我在哪里”，第 60 页再问“多架飞机怎样同时通过障碍”。 |
| [62–66](../../course_notes/L1_spring_2026.pdf#page=62) | 课程路线与 Project 1 | 在定位已知的条件下，先让飞机跟踪给定轨迹，再从航点生成轨迹，最后加入障碍和路径搜索。 |
| [67–69](../../course_notes/L1_spring_2026.pdf#page=67) | Project 2 的两种视觉定位 | 标签地图提供已知三维点，图像提供对应像素，PnP 解位姿。双目视觉里程计则跨帧跟踪自然特征，用它们估计相机运动。 |
| [70–73](../../course_notes/L1_spring_2026.pdf#page=70) | Project 3 的融合与真机集成 | 看惯性预测、视觉更新和最终飞行。第一阶段用 IMU 和标签位姿，第二阶段再融合关键帧视觉里程计，最后脱离外部动捕。 |
| [74](../../course_notes/L1_spring_2026.pdf#page=74) | 第二讲预告 | 刚体变换、旋转表示、刚体速度与四旋翼动力学将在下一讲展开。 |

## 把第 22 页的两根箭头跑出来

**为什么四旋翼一低头就能向前飞，同时还可能掉高？** 看总推力向量。设机体沿一个竖直平面倾斜 θ，本例取前进为 x 正向、上方为 z 正向。在课程模型中，水平加速度为 (F/m) sin θ，竖直加速度为 (F/m) cos θ − g。倾斜创造了水平分量，也减小了同一推力的竖直分量。

我用课程的 [quad_eom 动力学](../../assignments/proj1phase1/sim/dynamics.py)、[500 g 模型](../../assignments/proj1phase1/sim/model.py) 和 [RK4 积分器](../../assignments/proj1phase1/sim/simulator.py) 运行了以下三组条件。初始高度 1 m、初速和角速度为零，姿态在起点设定，总力矩和外扰为零，仿真步长 0.002 s，共 1 s。这是配合本讲编写的开环算例。

![原动力学数值积分得到的水平位移与高度曲线](thrust-demo.png)

| 初始姿态和推力 | 水平加速度 | 垂直加速度 | 1 秒后水平位移 | 1 秒后高度 |
| --- | ---: | ---: | ---: | ---: |
| 水平，F = mg = 4.905 N | 0 | 0 | 0 m | 1.000 m |
| 倾斜 20°，F = mg | 3.355 m/s² | −0.592 m/s² | 1.678 m | 0.704 m |
| 倾斜 20°，F = mg / cos 20° = 5.220 N | 3.571 m/s² | 0 | 1.785 m | 1.000 m |

原模型中重力加速度取 9.81 m/s²。第三行增大总推力，让竖直分量恰好等于重力，于是保持高度并继续加速。图中它与水平悬停的高度曲线重合。计算脚本也对数值结果与恒加速度解析解做了核对。

[本讲演示脚本](thrust_demo.py) ｜ [完整采样数据 CSV](trajectory.csv)

本地复现，在仓库根目录运行（Python 3.10+、NumPy）：

```bash
python -m pip install numpy
python learning/lecture-01/thrust_demo.py
```

下图为课程组发布的闭环演示。上游初始模板预留了反馈律，本学习分支已补全[控制器](../../assignments/proj1phase1/sim/controller.py)。新版 [Notebook](lecture-01.ipynb) 中的四条跟踪轨迹、误差和增益对照来自本次仿真。

![课程仓库发布的 Project 1 Phase 1 跟踪效果](../../fig/p1p1.gif)

## 对着第 45 页读三个项目的源码

例如给一架室内飞机两个航点。**只有航点时**，Project 1 需要给路径加上时间，得到每一时刻的期望位置、速度和加速度，再根据状态误差算推力和力矩。**撤掉动捕时**，控制器需要另一条途径获得状态。Project 2 从图像提取位姿或帧间运动，Project 3 将这些观测与 IMU 预测融合，把估计结果送回控制环。这个例子能解释授课顺序为什么从控制讲起，最后才集成视觉与估计。

| 课件 | 原代码或实验入口 | 课程仓库发布的效果 |
| --- | --- | --- |
| 65–66，跟踪给定轨迹 | [控制器](../../assignments/proj1phase1/sim/controller.py) · [悬停、螺旋、分段轨迹](../../assignments/proj1phase1/sim/trajectories.py) · [作业说明](../../assignments/proj1phase1/README.md) | [轨迹跟踪 GIF](../../fig/p1p1.gif) |
| 65–66，从航点生成平滑轨迹 | [轨迹生成器](../../assignments/proj1phase2/sim/trajectory_generator.py) · [作业说明](../../assignments/proj1phase2/README.md) | [轨迹生成与跟踪 GIF](../../fig/p1p2.gif) |
| 65–66，在障碍间找路 | [A* 路径搜索](../../assignments/proj1phase3/sim/path_planning.py) · [作业说明](../../assignments/proj1phase3/README.md) | [规划与避障 GIF](../../fig/p1p3.gif) |
| 65，真机与动捕 | [Lab 1 组装与手动飞行](../../lab/lab1/lab1.pdf) · [Lab 2 动捕飞行](../../lab/lab2/lab2.pdf) | [真机照片](../../fig/IMG_6944.jpg) · [动捕飞行 GIF](../../fig/lab2.gif) |
| 67–68，标签定位 | [PnP 函数](../../assignments/proj2phase1/catkin_ws/src/tag_detector/src/pnp.hpp) · [作业说明](../../assignments/proj2phase1/README.md) | [PnP 定位 GIF](../../fig/pnp.gif) |
| 67、69，双目视觉里程计 | [视觉估计器](../../assignments/proj2phase2/catkin_ws/src/stereo_vo/stereo_vo_estimator/src/estimator.cpp) · [作业说明](../../assignments/proj2phase2/README.md) | [双目 VO GIF](../../fig/stereo_vo.gif) |
| 70–71，IMU + 标签位姿 | [EKF 节点](../../assignments/proj3phase1/catkin_ws/src/ekf/src/ekf_node.cpp) · [作业说明](../../assignments/proj3phase1/README.md) | [EKF 融合 GIF](../../fig/p3p1.gif) |
| 70–71，融合 IMU、标签位姿与关键帧 VO | [增广状态模型](../../assignments/proj3phase2/catkin_ws/src/aug_ekf/src/ekf_model.cpp) · [滤波器](../../assignments/proj3phase2/catkin_ws/src/aug_ekf/src/ekf_filter.cpp) · [作业说明](../../assignments/proj3phase2/README.md) | [增广 EKF GIF](../../fig/p3p2.gif) |
| 70、72–73，完整系统 | [Lab 3 实验说明](../../lab/lab3/Lab3.pdf) | [脱离外部动捕的飞行 GIF](../../fig/p3p3.gif) |
| 可选仿真环境 | [Isaac Sim 与 ROS 接口说明](../../lab/simulator/README.md) · [环境配置](../../assignments/README.md) | [仿真 GIF](../../fig/sim_demo.gif) |

Project 3 第一阶段的传感器组合按第 70 页和该阶段作业说明核对。仓库首页汇总表将这一项概括为 IMU 与视觉里程计，读实现时以具体作业为准。此处的作业文件包含留给学生补全的函数。表中的项目 GIF 均为课程组发布的效果。

## 课件里的研究演示

课件里可识别的研究工作整理如下。链接是同一项工作的论文、作者公开演示或项目仓库。第 48 页保留了候选项目的标记。第 28–30、35、46、49–51、57、61 页等未能核实原视频的页面，可在原 PDF 查看其留存画面。

| 页 | 观看重点 | 对应材料 |
| --- | --- | --- |
| 31 | Fast-Planner 在未知障碍间滚动生成可飞轨迹 | [代码与作者视频](https://github.com/HKUST-Aerial-Robotics/Fast-Planner) |
| 32 | RAPTOR 将飞行时能观察到的信息纳入重规划 | [演示](https://www.youtube.com/watch?v=6wrh4G1-cQ4) · [论文](https://arxiv.org/abs/2007.03465) |
| 36 | FUEL 找到已知空间与未知空间交界处的探索目标，再生成飞行轨迹 | [B 站演示](https://www.bilibili.com/video/BV1yf4y1P7Vj) · [代码](https://github.com/HKUST-Aerial-Robotics/FUEL) |
| 37 | FALCON 使用覆盖路径引导探索 | [B 站演示](https://www.bilibili.com/video/BV1TM4m1C7yi) · [代码](https://github.com/HKUST-Aerial-Robotics/FALCON) |
| 40 | Neural-Fly 在不同风况下跟踪轨迹 | [Caltech 演示集](https://aerospacerobotics.caltech.edu/videos) · [论文](https://authors.library.caltech.edu/records/q3grb-3vz72) |
| 41 | Song 等在竞速任务中比较最优控制和强化学习 | [演示](https://www.youtube.com/watch?v=HGULBBAo5lA) · [论文](https://arxiv.org/abs/2310.10943) |
| 42 | 吊挂负载松弛与张紧时的运动和冲击 | [项目页与视频](https://sites.google.com/view/suspended-payload/) · [IMPACTOR](https://github.com/HKUST-Aerial-Robotics/IMPACTOR) |
| 43 | 课程展示的空中接球实验 | [研究论文](https://arxiv.org/abs/2302.04387) |
| 44 | FINT 在狭窄隧道里的自主飞行 | [作者演示](https://www.youtube.com/watch?v=S20QSIypYgY) · [代码与数据入口](https://github.com/HKUST-Aerial-Robotics/FINT) |
| 47 | FC-Planner 为复杂结构安排覆盖视点与飞行路线 | [演示](https://www.youtube.com/watch?v=U-X4OddXI88) · [代码](https://github.com/HKUST-Aerial-Robotics/FC-Planner) |
| 48 | 建筑外表面的自主扫描。课件仅列作者、期刊与投稿年份，FlyCo 与这些信息匹配，原片未核实 | [作者成果页](https://chen-albert-feng.github.io/AlbertFeng.github.io/) · [相关项目 FlyCo](https://github.com/FC-Family/FlyCo) |
| 52 | AD-Planner 在飞行过程中处理吊挂配送 | [演示](https://www.youtube.com/watch?v=gx-OYG38vjs) · [港科大论文记录](https://lbnx03.ust.hk/ir/Record/1783.1-173603) |
| 54–55 | 单相机与 IMU 支撑自主导航 | [演示](https://www.youtube.com/watch?v=2zE84HqT0es) · [港科大论文记录](https://researchportal.hkust.edu.hk/en/publications/autonomous-aerial-navigation-using-monocular-visual-inertial-fusi/) |
| 56 | 双鱼眼提供全向视觉覆盖 | [演示](https://www.youtube.com/watch?v=ivstn8nDrkg) · [港科大论文记录](https://researchportal.hkust.edu.hk/en/publications/dual-fisheye-omnidirectional-stereo/) |
| 59 | Omni-swarm 融合视觉、惯性与 UWB，估计机群状态 | [Omni-swarm 代码](https://github.com/HKUST-Aerial-Robotics/Omni-swarm) |
| 60 | 多架微型飞行器在自然环境中协同导航 | [论文配套代码 EGO-Planner-v2](https://github.com/ZJU-FAST-Lab/EGO-Planner-v2) |

第 7 页三本选读书可按需取用：[Murray、Li、Sastry 的刚体运动与机器人学教材](https://www.cds.caltech.edu/~murray/mlswiki/index.php/First_edition) · [Thrun 等的 Probabilistic Robotics](https://mitpress.mit.edu/9780262201629/probabilistic-robotics/) · [Szeliski 的 Computer Vision](https://szeliski.org/Book/)。

本讲依据 [2026 春季版上游快照](https://github.com/HKUST-Aerial-Robotics/HKUST-ELEC5660-Introduction-to-Aerial-Robotics/tree/18b04a789aaeb14d78d60c36b71258eaa18ff859)。原课件、作业与仓库动图由 HKUST Aerial Robotics Group 提供，[仓库许可证](../../LICENSE)。中文导读、开环演示与数值结果为本次学习整理。
