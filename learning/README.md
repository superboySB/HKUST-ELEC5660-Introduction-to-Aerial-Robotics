# ELEC5660 中文学习笔记

按 2026 春季课程顺序学习。打开每讲的 Notebook 即可看到中文逐行解释、已执行代码和结果；课件与作者演示留作参考。

| 讲次 | 内容 |
| --- | --- |
| [第一讲](lecture-01/lecture-01.ipynb) | 自主飞行系统概览：四旋翼如何平移，定位、规划和控制如何接在一起，三个项目分别实现什么 |
| [第二讲](lecture-02/lecture-02.ipynb) | 刚体运动与四旋翼动力学。由传感器杆臂速度推到四桨力矩与侧移轨迹，和课程原版核对 13 维状态导数 |
| [第3讲 · 反馈与轨迹跟踪](lecture-03/lecture-03.ipynb) | P、PD、PID 的抗扰响应，平坦输出，复用第一讲的 P1.1 解答 |
| [第4讲 · 最小 Snap 与规划搜索](lecture-04/lecture-04.ipynb) | 从约束组装 KKT，比较三种生成器在 Path 1 的跟踪结果 · [实验报告](lecture-04/project-report.pdf) |
| [第5讲 · 相机、角点与特征匹配](lecture-05/lecture-05.ipynb) | Harris、SIFT、匹配精度；三张课程地图上的三维 A* 闭环 · [实验报告](lecture-05/project-report.pdf) |
| [第6讲 · 3D 配准与标记板 PnP](lecture-06/lecture-06.ipynb) | ICP、平面 DLT、重投影细化、RANSAC；44 帧标记观测 · [实验报告](lecture-06/project-report.pdf) |
| [第7讲 · 光流、双目与视觉里程计](lecture-07/lecture-07.ipynb) | 从 15 对同步真图生成稀疏深度、关键帧运动和相机轨迹 · [实验报告](lecture-07/project-report.pdf) |
| [第8讲 · 贝叶斯与卡尔曼融合](lecture-08/lecture-08.ipynb) | 门后验、连续噪声离散化；真实 IMU 和标记板观测的 15 维融合 · [实验报告](lecture-08/project-report.pdf) |
| [第9讲 · 增广 EKF 与粒子滤波](lecture-09/lecture-09.ipynb) | 关键帧复制、迟到重播、粒子滤波；三路课程记录的 21 维融合 · [实验报告](lecture-09/project-report.pdf) |
| [第10讲 · 位姿图与视觉惯性 SLAM](lecture-10/lecture-10.ipynb) | 闭环校正、预积分与边缘化；把估计送入飞控的 25 秒综合实验 · [实验报告](lecture-10/project-report.pdf) |

## 运行与数据来源

GitHub 可直接阅读全部已保存的代码输出。下载仓库后，进入对应讲次目录，用 Python 3、NumPy、Matplotlib、SciPy 和 OpenCV（opencv-python 4.6 及以上）运行。每讲从第一个单元开始；第 4–10 讲把实验样本放在同一目录。单独在 Colab 打开时会从本分支读取相同的小样本。

| 实验来源 | 数据与复现 |
| --- | --- |
| 第 4、5 讲路径与飞控 | 课程原版模拟器、Map 1–3、Path 1。用 [回放脚本](replay_planning.py) 重建两个阶段的图表输入。 |
| 第 6 讲标记板 | [images.bag](https://repo.hkust-uav.org/artifactory/generic-artifactory/rosbag/elec5660/images.bag)，每 40 帧尝试一次，44 帧有效。 |
| 第 7 讲双目 | [realsense_1.bag](https://repo.hkust-uav.org/artifactory/generic-artifactory/rosbag/elec5660/realsense_1.bag)，取 12–15 秒的同步帧，每三对取一对，随附真实内外参。 |
| 第 8 讲 IMU 与标记板 | [ekf_A3.bag](https://repo.hkust-uav.org/artifactory/generic-artifactory/rosbag/elec5660/ekf_A3.bag)，首个有效标记后的 14 秒窗口，PnP 从原图像重算。 |
| 第 9 讲三路融合 | [imu_pnp_vo.bag](https://repo.hkust-uav.org/artifactory/generic-artifactory/rosbag/elec5660/imu_pnp_vo.bag)，起始约 14 秒，使用包内世界系绝对位姿和关键帧相对位姿。 |
| 第 10 讲最终实验 | [闭环脚本](lecture-10/replay_lab3.py) 用原版三维动力学、已实现的 A*、控制器与增广 EKF 重建日志。相对位姿由传感器模型合成。 |

第 3、4、5 讲对应 P1.1、P1.2、P1.3；第 6、7 讲对应 P2.1、P2.2；第 8、9 讲对应 P3.1、P3.2；第 10 讲对应最终 P3.3 / Lab 3。C++ 入口和原题随每份讲义链接。[原始 bag 样本提取脚本](extract_bag_samples.py) 可以从四个下载文件重建第 6–9 讲输入。两份阅读作业以手算后验、KF 递推、线性化与粒子实验作答。

P1.4 / Lab 2 的自定义路线已接入 [轨迹节点](../lab/lab2/uav_ws/src/traj_generator/src/traj_test.cpp)：私有参数 use_learning_route 选择相对起点的 1 m 等高方形。默认值 false 保留原课路线。Lab 1 组装、Lab 2 和 Lab 3 的实飞、外部动捕真值、视频与 TA 验收需使用课程现场设备。讲义的仿真和离线数据图均标注了来源。

第 9 讲另含原生 ROS 1 回放结果。对课程记录前 14 秒，C++ 增广 EKF 接收三路消息并实际发布融合里程计。第 6 讲的 C++ DLT 也用 44 帧真实标记对应及 1 组非共面算例做过独立检查。
