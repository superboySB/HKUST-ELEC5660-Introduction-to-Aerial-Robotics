# 用 Docker 运行 ELEC5660

建议先用 `course`。一个容器同时运行 JupyterLab 和三个独立的 Project 1 网页。需要编译原课 C++ 节点时用 `full`，它保留同一套 Notebook、Python 依赖和网页，并在同一镜像中增加 ROS 1、catkin、OpenCV、ArUco、Eigen、PCL 和 Ceres。两种镜像都用 CPU。

## 第一次打开课程

在 Linux、macOS 或 Windows 的 WSL2 终端中使用 Bash。宿主机需要 Docker Engine 或已启动的 Docker Desktop。用 Git 克隆仓库即可，解压分支 ZIP 也行。无需在宿主机安装 Python、ROS、Jupyter、CUDA 或 Docker Compose。

```bash
git clone --depth 1 --branch learn-sb https://github.com/superboySB/HKUST-ELEC5660-Introduction-to-Aerial-Robotics.git
cd HKUST-ELEC5660-Introduction-to-Aerial-Robotics
./learn up
```

如果 ZIP 解压后没有执行权限，使用 `bash learn up`。第一次从 Docker Hub 拉取基础镜像，并按 [锁定文件](requirements.lock) 安装依赖。启动成功后，终端会打印带登录令牌的第一讲地址。点击后选择 **Run → Run All Cells**。改参数前建议先看原始输出，再重启内核顺序执行。JupyterLab 挂载的是当前仓库，点击保存会更新本地文件。

| 本机地址 | 内容 | 先试什么 |
| --- | --- | --- |
| [8888](http://127.0.0.1:8888/lab/tree/learning) | JupyterLab | 首次用终端里的专属链接登录。忘记地址时运行 `./learn url` |
| [8081](http://127.0.0.1:8081) | P1.1 控制器 | 选择 Hover，再选 Circle，看初始姿态恢复和螺旋跟踪 |
| [8082](http://127.0.0.1:8082) | P1.2 轨迹生成 | 固定 Path 1，比较 smooth、jerk、snap |
| [8083](http://127.0.0.1:8083) | P1.3 三维规划 | 切换地图，比较路线、轨迹和实际位置 |

网页从 `assignments/proj1phase*/app.py` 启动。三个阶段都使用包名 `sim` 和原端口 8080，故分开进程，只改监听地址、端口以及自动打开浏览器和重载选项。默认只向宿主机的回环地址发布端口。不要分享带令牌的 URL。端口冲突时先 `./learn down`，再运行例如 `LAB_PORT=8890 P11_PORT=8181 ./learn up`。另外两项可用 `P12_PORT` 和 `P13_PORT` 更改。

## 重跑与验收

```bash
./learn run 1           # 第一讲
./learn run 6 7         # 标记定位与双目里程计
./learn run             # 十讲，使用已有样本
./learn replay          # 只重建并核对模拟器日志
./learn check           # 先重建三份日志，再重跑十讲
./learn check --kernel  # 使用原生 ipykernel 复核，可在 Docker 环境运行
```

这些命令会使用同一镜像启动一次性容器，关闭外部网络，完成后自动移除。批处理不需要先启动网页。若希望复用已经打开的容器，运行 `./learn shell` 后在容器里执行 `python learning/docker/run_course.py check`。

默认批处理为每讲启动独立 IPython 进程，清空所有旧输出后从头运行。Notebook 使用 `%matplotlib inline`，图片由 Agg 绘制，GIF 由 Pillow 编码。`--kernel` 则通过 nbclient 启动真正的 Jupyter 内核。两条路径都检查执行计数、异常、图片格式和动画帧。并发默认两讲，内存有限可用 `ELEC_JOBS=1 ./learn check`。

每次新建 `learning/runs/<UTC时间>-<随机后缀>/`，里面有带新输出的讲义副本、各讲统计以及成功后生成的 `summary.json`。批处理不覆盖原 Notebook、GIF 或输入日志。请在 `learning/lecture-XX/` 中做后续编辑，在 `runs` 下看本次输出。若断言失败，终端会指出代码格和错误。先核对修改过的参数是否仍符合默认算例假设。

`check` 还会运行 [P1.2 与 P1.3 回放](../replay_planning.py) 和 [P3.3 回放](../lecture-10/replay_lab3.py)。前两份分别有 45 个字段，第三份有 2 个字段。程序逐一比较键、形状、有限性和数值，`rtol=1e-5`、`atol=1.1e-5`。第 4、5 讲的坐标日志存到小数点后五位。结果覆盖默认种子与讲义算例，不能外推到任意参数和真实飞行。

## 在完整镜像中编译原生 ROS 1 作业

```bash
./learn up full           # 从头开始学且希望同一容器带 ROS 时用此命令
./learn shell full
# 以下命令在容器中执行
bash learning/docker/native.sh fusion
bash learning/docker/native.sh check
exit
```

如果已启动普通版，先 `./learn down` 再切换。也可以不启网页，直接从仓库根目录调用下列命令。

| 命令 | 范围 |
| --- | --- |
| `./learn native fusion` | 编译 P3.1 和 P3.2 估计节点及相对位姿消息，并回放两段 14 秒记录 |
| `./learn native build` | 编译 P2.1、P2.2、P3.1、P3.2 四个工作区中的作业节点 |
| `./learn native check` | 在四个工作区编译并运行七个节点，回放图像和两组融合数据，输出七份 CSV |
| `./learn all` | 在一个完整容器内执行原生检查，再用新输出复算第 6–9 讲，并完成全部十讲及三份仿真日志验收 |

完整镜像需要下载较多 Debian 包和编译模板库，建议在 Linux x86-64 上运行。原生节点使用 Clang 14，默认同时编译一个目标文件，可用 `ELEC_NATIVE_JOBS` 调整。C++ 依赖通过 Debian 12 的系统 Python 和 ROS 包加载，Jupyter 使用独立的 Python 3.12。原课使用 ROS 1 接口，原生扩展不等同于上游云桌面或指定的 Ubuntu Noetic 环境。

[原生脚本](native.sh) 把每个阶段的源码复制到 `learning/runs/native/` 下面的独立工作区，在副本中处理消息生成顺序、Boost 占位符及编译参数。产物保留在各自的 `devel` 目录。若要直接使用这些包，在完整容器的 Bash 里执行下面几行。不同阶段的同名包分开加载。

```bash
export PATH=/usr/bin:/bin:/usr/local/bin
source learning/runs/native/proj3phase2/devel/setup.bash
rospack find aug_ekf
```

## 用 C++ 结果核对第 6–9 讲

[图像回放](native_vision.py) 和[滤波回放](native.sh) 各自使用临时 ROS master，仅在容器回环地址通信。[样本整理脚本](native_sample.py) 把每个阶段的 CSV 变成可离线读取的 NumPy 数组。第 6、7 讲保留每帧结果。第 8、9 讲只保留与视觉观测相差不超过 1 微秒的消息，并保留同一时刻的多条发布。所有 CSV 在 `learning/runs/native/` 下，列依次为时间戳（秒）、位置或外参平移 xyz（米）、四元数 xyzw。

| 讲次与原始输入 | 原生结果文件 | 讲义中可复查的现象 |
| --- | --- | --- |
| [06 · 标记定位](../lecture-06/lecture-06.ipynb)，同一张灰度图 | `tag_detector.csv`、`proj3phase1_tag_detector.csv`、`proj3phase2_tag_detector.csv` | P2.1 和 P3.1 输出板到相机的变换，P3.2 已经输出世界系机体位姿。用相机外参和杆臂独立复算，检查旋转方向和平移符号。 |
| [07 · 双目里程计](../lecture-07/lecture-07.ipynb)，15 对同步图像 | `stereo_vo.csv`、`proj3phase2_stereo_vo.csv` | 两份 C++ 代码逐帧交叉检查。讲义把 Python 相机轨迹换到机体系后再比较，随附样本的位置差异 RMS 为 0.87 cm。 |
| [08 · EKF](../lecture-08/lecture-08.ipynb)，5,590 条 IMU 与 280 条视觉输入 | `ekf.csv` | Python 保存视觉校正后的状态。匹配 279 个校正时刻，比较同一时间戳第一次与最后一次发布，解释预测与校正之间的差距。 |
| [09 · 增广 EKF](../lecture-09/lecture-09.ipynb)，6,008 条 IMU、绝对与相对位姿输入 | `aug_ekf.csv` | 比较按行和按时间配对。随附记录中，194 个共同校正时刻的三维位置差异 RMS 约 0.25 mm。 |

日常使用 `./learn check` 时，讲义读[随课原生记录](native-sample.npz)，无需编译 C++。`./learn all` 使用刚生成的 `learning/runs/native/native-sample.npz`，并将它复制到本次验收目录，便于下次回放后追溯。ROS 消息异步到达，多次运行的发布条数和个别数值可能略有变化。原生检查会核对时间、输出覆盖率、数值有限性、四元数以及同输入下的外参和位姿关系。表中的数值是同一输入下两套实现的差异，不能据此推断相对动捕真值的精度。

第 6 讲随课保存首张原图和 44 帧角点。第 7 讲使用保存的真实图像对。第 8、9 讲分别来自另外两份记录，已经包含视觉观测。这四个实验各自复现一个阶段，不能把四份数据按行串成一次飞行。第 10 讲的闭环实验提供可重复的合成观测。

若从完整容器的 JupyterLab 里修改了 C++ 作业，打开 **File → New → Terminal**，在同一容器中执行以下命令。最后一条命令会直接使用新节点的输出。

```bash
cd /course
bash learning/docker/native.sh check
ELEC_NATIVE_SAMPLE=/course/learning/runs/native/native-sample.npz python learning/docker/run_course.py run 6 7 8 9
```

## 换用原始 rosbag

课程样本已经随仓库提供。若要重新提取数据，在同一目录放好 [课程数据表](../README.md) 中的 `images.bag`、`realsense_1.bag`、`ekf_A3.bag`、`imu_pnp_vo.bag` 四个文件，再运行以下命令。

```bash
./learn extract /path/to/bags
```

原始目录只读挂载。输出另存在 `learning/runs/…/learning/`，不自动替换课堂样本。重新提取受 OpenCV 版本、标记检测和 JPEG 编码影响，建议先核对时间戳、样本数和标定。

## 日常使用

- `./learn logs` 查看服务日志，`./learn url` 查看登录链接，`./learn down` 停止并移除服务容器。
- `./learn shell` 进入正在运行的容器，没有运行实例时启动临时 Bash。`./learn build` 和 `./learn build full` 可显式重建两个镜像。
- 启动器会在镜像缺失或 Dockerfile、依赖锁变化时自动构建。更新 Notebook 或控制器源码后重新打开或重启相应进程即可。容器挂载项目目录，使用宿主机当前 UID 和 GID。
- 项目实验不涉及访问飞控硬件。Lab 现场飞行与动捕验收需要实体设备。原课另有 [NVIDIA Isaac Sim 可选仿真器](../../lab/simulator/README.md)，需要单独的 GPU 环境，未加入本课程 CPU 镜像。
