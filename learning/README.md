# ELEC5660 中文学习笔记

从 [第一讲的四旋翼实验](lecture-01/lecture-01.ipynb) 开始，依次学习动力学、控制、规划、视觉与状态估计。最后一讲把定位结果送回控制器，在 25 秒的仿真飞行中检查整条链路。

**运行整门课**　克隆 `learn-sb` 后在仓库根目录执行 `./learn up`，一个容器同时打开 JupyterLab 和三套原版网页仿真。`./learn check` 重新计算三份实验日志并重跑十讲。需要原生 C++ 时，`./learn all` 在同一个完整容器中编译四个工作区，向七个 ROS 1 节点发送课程样本，再用本次输出验收全部十讲。详见 [Docker 使用指南](docker/README.md)。

每讲都能独立阅读。先看公式里的量属于哪个坐标系、单位是什么，再对照相邻代码和输出。正文给出推导、数值和作业解法，原课件放在文末供回查。点击下表讲次打开 Notebook，最后一列可以单独播放动画。

| 讲次 | 内容 | 动画 |
| --- | --- | --- |
| [第1讲 · 飞行系统概览](lecture-01/lecture-01.ipynb) | 从倾斜时的推力投影出发，用课程模拟器完成悬停、螺旋、折线和八字跟踪 · [实验报告](lecture-01/project1-report.pdf) | [螺旋跟踪与误差](lecture-01/motion.gif) |
| [第2讲 · 刚体运动与动力学](lecture-02/lecture-02.ipynb) | 从传感器杆臂速度推到四桨力矩与侧移轨迹，和课程原版核对 13 维状态导数 | [旋转杆臂与切向速度](lecture-02/motion.gif) |
| [第3讲 · 反馈与轨迹跟踪](lecture-03/lecture-03.ipynb) | P、PD、PID 的抗扰响应，平坦输出，复用第一讲的 P1.1 解答 | [P、PD、PID 高度响应](lecture-03/motion.gif) |
| [第4讲 · 最小 Snap 与规划搜索](lecture-04/lecture-04.ipynb) | 手写不等时长的最小 Snap 求解器，检查导数连续性和段内越界，在 Path 1 比较三种生成器 · [实验报告](lecture-04/project-report.pdf) | [Dijkstra 和 A* 逐步搜索](lecture-04/motion.gif) |
| [第5讲 · 相机、角点与特征匹配](lecture-05/lecture-05.ipynb) | Harris、SIFT、匹配精度。三张课程地图上的三维 A* 闭环 · [实验报告](lecture-05/project-report.pdf) | [径向畸变](lecture-05/motion.gif) |
| [第6讲 · 3D 配准与标记板 PnP](lecture-06/lecture-06.ipynb) | ICP、平面 DLT、重投影细化、RANSAC。44 帧标记观测 · [实验报告](lecture-06/project-report.pdf) | [RANSAC 成功概率](lecture-06/motion.gif) |
| [第7讲 · 光流、双目与视觉里程计](lecture-07/lecture-07.ipynb) | 从 15 对同步真图生成稀疏深度、关键帧运动和相机轨迹 · [实验报告](lecture-07/project-report.pdf) | [视差和深度误差](lecture-07/motion.gif) · [真实图像与相机位移](lecture-07/vo.gif) |
| [第8讲 · 贝叶斯与卡尔曼融合](lecture-08/lecture-08.ipynb) | 门后验、连续噪声离散化。真实 IMU 和标记板观测的 15 维融合 · [实验报告](lecture-08/project-report.pdf) | [测量方差与卡尔曼增益](lecture-08/motion.gif) |
| [第9讲 · 增广 EKF 与粒子滤波](lecture-09/lecture-09.ipynb) | 关键帧复制、迟到重播、粒子滤波。三路课程记录的 21 维融合 · [实验报告](lecture-09/project-report.pdf) | [测距的双峰似然](lecture-09/motion.gif) |
| [第10讲 · 位姿图与视觉惯性 SLAM](lecture-10/lecture-10.ipynb) | 闭环校正、预积分与边缘化。把估计送入飞控的 25 秒综合实验 · [实验报告](lecture-10/project-report.pdf) | [IMU 预积分](lecture-10/motion.gif) · [飞行位置与两种误差](lecture-10/flight.gif) |

## 每讲怎样把公式对到代码

原课件页码按本分支随附的 2026 春季 PDF 计算。原始模拟器、留给学生的函数、学习分支作答与讲义新增实验在正文中分别标注。读表时先看左列的问题，建议先独立预测结果，再点右列核对源码。

| 讲次与要检验的命题 | 推导与实验 | 源码或入口 |
| --- | --- | --- |
| 01 · 给更大的位置误差，水平加速度会一直增长吗？ | 从推力投影、倾角限幅推到首个控制周期和两种 RK4 步长。用分量误差解释三维跟踪 RMS。 | [外环与内环](../assignments/proj1phase1/sim/controller.py) · [模拟器](../assignments/proj1phase1/sim/simulator.py) |
| 02 · 四个电机都能实现所需的总推力和力矩吗？ | 解混控矩阵，检查单桨的可行区间。用无外力矩解析解核对刚体耦合和角动量守恒。 | [牛顿与欧拉方程](../assignments/proj1phase1/sim/dynamics.py) · [旋转约定](../assignments/proj1phase1/sim/math_utils.py) |
| 03 · 转弯时怎样从轨迹算出角速度和力矩？ | 逐项求导直到 snap。用 181 个时刻检查 ZXY 中的滚转项，再把前馈量送回刚体模型。 | [四旋翼控制器](../assignments/proj1phase1/sim/controller.py) |
| 04 · 两种最小 snap 解法为何应该给出同一条曲线？ | 约束方程与端点选择矩阵独立求解，核对 10 段的接缝。构造 A* 高估剩余代价的反例。 | [三种生成器](../assignments/proj1phase2/sim/trajectories.py) |
| 05 · 角点得分、匹配精度和 ROC 各衡量什么？ | 对照课件第 63 页与 Harris，固定候选集后计算假正率。另用 BFS 核对三张地图的最短步数。 | [三维路径项目](../assignments/proj1phase3/sim/trajectories.py) |
| 06 · 只要有点离开平面就能做三维 DLT 吗？ | 对倾斜平面和非共面样本分别检查矩阵秩。对真实标记角点手写 Huber 迭代，和独立优化器交叉检验。 | [标记板定位](../assignments/proj2phase1/catkin_ws/src/tag_detector/src/tag_detector_node.cpp) |
| 07 · 极线误差很小就能证明深度准确吗？ | 从多层光流到左右相机外参。把匹配沿极线移动两像素，检查深度，再从相机位姿还原机体位姿。 | [立体视觉里程计](../assignments/proj2phase2/catkin_ws/src/stereo_vo/stereo_vo_estimator/src/estimator.cpp) |
| 08 · 相机只观测位置，速度为何也被修正？ | 用条件高斯和精度矩阵独立计算同一后验。对照连续谱密度和每步方差，把二维检验带入 15 维滤波器。 | [绝对位姿融合](../assignments/proj3phase1/catkin_ws/src/ekf/src/ekf_node.cpp) |
| 09 · 关键帧为什么要保留交叉协方差？ | 推导 6×21 观测雅可比并做中心差分。在记录中人为遮蔽三秒定位，比较有无 VO 时对留出观测的偏差。 | [增广模型](../assignments/proj3phase2/catkin_ws/src/aug_ekf/src/ekf_model.cpp) · [事件回放](../assignments/proj3phase2/catkin_ws/src/aug_ekf/src/ekf_filter.cpp) |
| 10 · 旧状态离开滑窗时，如何保留它带来的约束？ | 从位姿图的局部残差到 Schur 先验，再检验预积分偏置修正、逆深度、时延和 2,500 个闭环时刻。 | [综合回放](lecture-10/replay_lab3.py) · [Lab 3](../lab/lab3/Lab3.pdf) |

## 动手验证

每次只改表中一项，先预测变化，再从头运行该讲。正文列出的具体数值对应默认参数。下面的实验都可以只用讲义和随附数据完成。

| 讲次 | 试着改一处 | 在输出里找什么 |
| --- | --- | --- |
| 1 | 把第 1.3 节两组 20° 俯仰都改为 10° | 保持总推力等于重量时，一秒后掉高多少？补偿后能否维持高度？ |
| 2 | 将 `yaw_rate` 从 1.2 改为 −1.2 rad/s | 角速度反号，杆臂末端的速度方向和速率各有什么变化？ |
| 3 | 将 `external_acc` 从 −0.6 改为 0 m/s² | PD 的末时高度怎样变化？纯 P 的振荡还在吗？ |
| 4 | 将 PRM 与 RRT 共用的 `size=(400, 2)` 改为 `(40, 2)` | 两种算法是否都找到路？有限采样能否证明无路可走？ |
| 5 | 将 `k1` 从 −0.2 改为 −0.1 | 观察网格边缘和第一点的像素偏移，比较两次结果的比例。 |
| 6 | 将 RANSAC 目标概率 `prob` 从 0.99 改为 0.95 | 计算所需轮数，看看曲线何时越过虚线。 |
| 7 | 将理想双目 `baseline_demo` 从 0.05 改为 0.10 m | 固定深度，观察视差与深度标准差。后面的真实标定数据保持原值。 |
| 8 | 把一维观测 `z` 从 1.8 改为 1.4 | 比较相同测量方差下的卡尔曼增益、后验均值和后验方差。 |
| 9 | 把 `measurement_std` 从 0.22 改为 0.45 m | 比较双峰宽度与重采样前的有效样本数。 |
| 10 | 把 `yaw_rate` 从 0.4 改为 −0.4 rad/s | 看预积分位移中哪个分量变号。最后的飞行日志是另一项实验。 |

## 运行与数据来源

GitHub 可以直接查看已保存的结果。如果预览只显示静态帧，请点表内的 GIF。10 讲的动画均由本讲代码绘制。重跑时，新的 GIF 写入单元输出，仓库里的独立 GIF 保留默认参数。

完整仓库运行可以保留作业源码、标定文件和数据的相对路径。只下载一个 Notebook 时，部分源码对照实验需要本地仓库，部分数据读取会尝试联网。默认环境是 CPU 版 Python 3.12，采用 [149 项依赖锁](docker/requirements.lock)。首次构建后，`./learn check` 不需要访问外部网络。

重跑会清空内存里的旧输出，在单独的进程执行每一讲，验证图片和 GIF，结果输出到 `learning/runs/` 下的新目录。参考版本包含 **219 个代码单元、58 张静态图、12 段动画**。小节中的数值对应默认参数。改模型或数据后应当重新计算。

第 5 讲比较了两个 OpenCV 版本下的 SIFT 结果。第 8、9 讲用同一套 ZXY 角度约定，第 10 讲的三维位置误差和第 1 讲的分量 RMSE 相差一个统计因子，比较前先统一口径。

| 实验来源 | 数据与复现 |
| --- | --- |
| 第 4、5 讲路径与飞控 | 课程原版模拟器、Map 1–3、Path 1。用 [回放脚本](replay_planning.py) 重建两个阶段的图表输入。 |
| 第 6 讲标记板 | [images.bag](https://repo.hkust-uav.org/artifactory/generic-artifactory/rosbag/elec5660/images.bag)，每 40 帧尝试一次，44 帧有效。 |
| 第 7 讲双目 | [realsense_1.bag](https://repo.hkust-uav.org/artifactory/generic-artifactory/rosbag/elec5660/realsense_1.bag)，取 12–15 秒的同步帧，每三对取一对，随附真实内外参。 |
| 第 8 讲 IMU 与标记板 | [ekf_A3.bag](https://repo.hkust-uav.org/artifactory/generic-artifactory/rosbag/elec5660/ekf_A3.bag)，首个有效标记后的 14 秒窗口，PnP 从原图像重算。 |
| 第 9 讲三路融合 | [imu_pnp_vo.bag](https://repo.hkust-uav.org/artifactory/generic-artifactory/rosbag/elec5660/imu_pnp_vo.bag)，起始约 14 秒，使用包内世界系绝对位姿和关键帧相对位姿。 |
| 第 10 讲最终实验 | [闭环脚本](lecture-10/replay_lab3.py) 用原版三维动力学、已实现的 A*、控制器与增广 EKF 重建日志。相对位姿由传感器模型合成。 |

第 3、4、5 讲对应 P1.1、P1.2、P1.3。第 6、7 讲对应 P2.1、P2.2。第 8、9 讲对应 P3.1、P3.2。第 10 讲对应最终 P3.3 / Lab 3。C++ 入口和原题随每份讲义链接。[原始 bag 样本提取脚本](extract_bag_samples.py) 可以从四个下载文件重建第 6–9 讲输入。两份阅读作业以手算后验、KF 递推、线性化与粒子实验作答。

P1.4 / Lab 2 的自定义路线已接入 [轨迹节点](../lab/lab2/uav_ws/src/traj_generator/src/traj_test.cpp)。私有参数 use_learning_route 选择相对起点的 1 m 等高方形。默认值 false 保留原课路线。Lab 1 组装、Lab 2 和 Lab 3 的实飞、外部动捕真值、视频与 TA 验收需使用课程现场设备。讲义的仿真和离线数据图均标注了来源。

第 6–9 讲内嵌 Python 与原生 C++ 的数值对照。普通镜像读取[随课 ROS 回放摘录](docker/native-sample.npz)。完整镜像可以在本地重新生成。第 6 讲还有独立的 C++ DLT 检查，覆盖 44 帧真实标记对应与 1 组非共面算例。第 9 讲分别保留按录制顺序和按测量时刻回放的结果，比较时请留意时间基准。
