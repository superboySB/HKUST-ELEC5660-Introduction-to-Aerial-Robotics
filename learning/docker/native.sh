#!/usr/bin/env bash
# 在 full 镜像里调用。开发空间留在 runs 下，可从容器的 shell 中 source 对应的 setup.bash。
set -euo pipefail
case "${1:-check}" in
    build|check|fusion) mode=${1:-check} ;;
    *) echo "用法：bash learning/docker/native.sh [build|check|fusion]" >&2; exit 2 ;;
esac
root=$(cd "$(dirname "$0")/../.." && pwd)
output=${ELEC_NATIVE_DIR:-$root/learning/runs/native}
jobs=${ELEC_NATIVE_JOBS:-1}
if ! [[ $jobs =~ ^[1-9][0-9]*$ ]]; then
    echo "ELEC_NATIVE_JOBS 必须为正整数" >&2
    exit 2
fi

# ROS 包由 Debian 安装在 /usr。避免让 Jupyter 的解释器加载原生 ROS 模块。
export PATH=/usr/bin:/bin:/usr/local/bin
unset PYTHONHOME PYTHONPATH ROS_PACKAGE_PATH CMAKE_PREFIX_PATH
export ROS_VERSION=1 ROS_PYTHON_VERSION=3
# 和课程原生自测使用相同的工具链。原课部分工程没有传递第三方头文件搜索路径。
export CC=clang-14 CXX=clang++-14 LDFLAGS=-Wl,--as-needed
export CPLUS_INCLUDE_PATH=/usr/include/eigen3:/usr/include/opencv4:/usr/include/pcl-1.13
if [[ ! -f /usr/share/catkin/cmake/toplevel.cmake ]]; then
    echo "缺少 catkin。请先构建并使用 full 镜像。" >&2
    exit 1
fi
mkdir -p "$HOME" "$output"
output=$(cd "$output" && pwd)
export ROS_HOME="$output/ros"
mkdir -p "$ROS_HOME"

build_phase() {
    local phase=$1
    shift
    local ws="$output/$phase"
    local src="$root/assignments/$phase/catkin_ws/src"
    # 同一包名在不同作业中有不同版本，不能把四个工程放进同一个 catkin 工作空间。
    # 复用编译缓存和 devel 产物，只在源码副本中补生成消息的依赖与编译器选项。
    mkdir -p "$ws/src"
    cp -R --preserve=timestamps "$src/." "$ws/src/"
    cp /usr/share/catkin/cmake/toplevel.cmake "$ws/src/CMakeLists.txt"
    if [[ -d $ws/src/stereo_vo ]]; then
        local vo="$ws/src/stereo_vo/stereo_vo_estimator"
        # 本作业只用 PCL 的点云容器，避免引入不参与求解的渲染组件。
        sed -i 's/find_package(PCL 1.7 REQUIRED)/find_package(PCL 1.7 REQUIRED COMPONENTS common)/' "$vo/CMakeLists.txt"
        # package.xml 漏写了 CMake 已要求的 camera_models。明确拓扑顺序。
        sed -i '/<buildtool_depend>catkin/a\  <build_depend>camera_models</build_depend>' "$vo/package.xml"
        cat >> "$vo/CMakeLists.txt" <<'END_VO'

# 原课的回调使用全局 _1、_2。在 Boost 1.74 中要显式启用占位符。
target_compile_options(stereo_vo PRIVATE -include boost/bind.hpp -DBOOST_BIND_GLOBAL_PLACEHOLDERS)
add_dependencies(stereo_vo stereo_vo_generate_messages_cpp)
target_include_directories(stereo_vo PRIVATE "${CATKIN_DEVEL_PREFIX}/include")
target_link_libraries(stereo_vo pcl_common)
END_VO
    fi
    if [[ -d $ws/src/aug_ekf ]]; then
        cat >> "$ws/src/aug_ekf/CMakeLists.txt" <<'END_EKF'

add_dependencies(aug_ekf stereo_vo_generate_messages_cpp)
target_include_directories(aug_ekf PRIVATE "${CATKIN_DEVEL_PREFIX}/include")
END_EKF
    fi
    # 禁止 -march=native 绑定构建机器；降低两个模板密集型库的编译内存。
    find "$ws/src" -name CMakeLists.txt -type f -exec \
        sed -i -e 's/-march=native//g' -e 's/-O3/-O1/g' -e 's/ -g"/ -g0"/g' {} +
    echo "== $phase → $ws/devel =="
    cmake -S "$ws/src" -B "$ws/build" \
        -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3 \
        -DCATKIN_DEVEL_PREFIX="$ws/devel" -DCATKIN_ENABLE_TESTING=OFF \
        -DCMAKE_INSTALL_PREFIX="$ws/install" -Daruco_DIR=/usr/local/share/aruco
    cmake --build "$ws/build" --parallel "$jobs" --target "$@"
}

nodes=(proj3phase1/ekf proj3phase2/aug_ekf)
if [[ $mode == fusion ]]; then
    # 两段数据已包含 PnP 或 VO 观测，可只编译估计器与 VO 消息。
    build_phase proj3phase1 ekf
    build_phase proj3phase2 stereo_vo_generate_messages_py aug_ekf
else
    build_phase proj2phase1 tag_detector
    build_phase proj2phase2 stereo_vo stereo_vo_generate_messages_py
    build_phase proj3phase1 tag_detector ekf
    build_phase proj3phase2 tag_detector stereo_vo stereo_vo_generate_messages_py aug_ekf
    nodes+=(proj2phase1/tag_detector proj2phase2/stereo_vo proj3phase1/tag_detector
            proj3phase2/tag_detector proj3phase2/stereo_vo)
fi
for pair in "${nodes[@]}"; do
    node=${pair#*/}
    test -x "$output/${pair%/*}/devel/lib/$node/$node"
done
echo "原生构建完成。进入对应工作区可执行 source $output/proj3phase2/devel/setup.bash"
if [[ $mode == build ]]; then exit 0; fi
if [[ $mode == check ]]; then
    # 先让 P2 读取图像，避免加载 P3.2 工作区中同名的视觉包。
    /usr/bin/python3 "$root/learning/docker/native_vision.py" "$root" "$output"
fi

# 这里只需要 P3.2 动态生成的 relative_pose 消息。绝对路径直接启动每个作业的节点。
set +u
source "$output/proj3phase2/devel/setup.bash"
set -u
/usr/bin/python3 - "$root" "$output/proj3phase1" "$output/proj3phase2" <<'PY'
"""把讲义随附的两段记录变成真实 ROS 消息，在本地检查原生节点。"""
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from xmlrpc.client import ServerProxy

import numpy as np

root, p31, p32 = map(Path, sys.argv[1:])
# 为本次检查单独选端口，不连接宿主机的 ROS master，也不发布到实机。
with socket.socket() as sock:
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
uri = f"http://127.0.0.1:{port}"
os.environ["ROS_MASTER_URI"] = uri
os.environ["ROS_IP"] = "127.0.0.1"
os.environ.pop("ROS_HOSTNAME", None)
os.environ.pop("ROS_NAMESPACE", None)

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from stereo_vo.msg import relative_pose


def wait_for(ready, stage, timeout=20):
    deadline = time.monotonic() + timeout
    while not ready():
        if time.monotonic() >= deadline:
            raise RuntimeError("等待超时：" + stage)
        time.sleep(0.03)


def set_pose(pose, xyz, xyzw):
    pose.position.x, pose.position.y, pose.position.z = xyz
    q = pose.orientation
    q.x, q.y, q.z, q.w = xyzw


def convert(kind, row):
    if kind == "imu":
        msg = Imu()
        w, a = msg.angular_velocity, msg.linear_acceleration
        w.x, w.y, w.z = row[1:4]
        a.x, a.y, a.z = row[4:7]
    elif kind == "vo":
        msg = relative_pose()
        msg.key_stamp = rospy.Time.from_sec(float(row[1]))
        set_pose(msg.relative_pose, row[2:5], row[5:9])
    elif kind == "pnp":
        # P3.2 输入是世界系绝对位姿。
        msg = Odometry()
        set_pose(msg.pose.pose, row[1:4], row[4:8])
    else:
        # P3.1 输入来自 solvePnP。把旋转向量转换成 xyzw，由 C++ 处理外参。
        msg = Odometry()
        rotvec = row[1:4]
        theta = np.linalg.norm(rotvec)
        k = math.sin(theta / 2) / theta if theta > 1e-12 else 0.5
        set_pose(msg.pose.pose, row[4:7], [*(k * rotvec), math.cos(theta / 2)])
    msg.header.stamp = rospy.Time.from_sec(float(row[0]))
    return msg


def replay(sample, name, output):
    data = np.load(root / "learning" / sample, allow_pickle=False)
    topics = {
        "imu": (f"/{name}/imu", Imu),
        "visual": (f"/{name}/tag_odom", Odometry),
        "pnp": (f"/{name}/tag_odom", Odometry),
        "vo": ("/vo/Relative_pose", relative_pose),
    }
    pubs = {k: rospy.Publisher(*topics[k], queue_size=1000) for k in data.files}
    states = []

    def collect(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        states.append([msg.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    sub = rospy.Subscriber(f"/{name}/{output}", Odometry, collect, queue_size=2000)
    wait_for(lambda: all(pub.get_num_connections() for pub in pubs.values())
             and sub.get_num_connections(), name + " 话题连接")
    # 先按测量时刻稳定排序。回放节拍只决定墙上时间，消息保留原时间戳。
    events = [(float(row[0]), k, row) for k in data.files for row in data[k]]
    events.sort(key=lambda event: event[0])
    start = time.monotonic()
    for ts, kind, row in events:
        pause = (ts - events[0][0]) / 2 - (time.monotonic() - start)
        if pause > 0:
            time.sleep(pause)
        pubs[kind].publish(convert(kind, row))
    wait_for(lambda: states and states[-1][0] >= events[-1][0] - 0.02,
             name + " 输出跟上记录末尾")
    trajectory = np.asarray(states)
    if len(trajectory) < len(data["imu"]) // 2 or not np.isfinite(trajectory).all():
        raise RuntimeError(name + " 输出过少或出现非有限值")
    if np.ptp(trajectory[:, 0]) < 13 or np.any(np.diff(trajectory[:, 0]) < -1e-6):
        raise RuntimeError(name + " 输出未覆盖完整时间窗或时间倒退")
    np.testing.assert_allclose(np.linalg.norm(trajectory[:, 4:], axis=1), 1, atol=1e-6)
    np.savetxt(root_out / (name + ".csv"), trajectory, delimiter=",",
               header="time,x,y,z,qx,qy,qz,qw", comments="")
    print(f"{name}  输入 {len(events)}，融合输出 {len(trajectory)}，"
          f"末位置 (m) {trajectory[-1, 1:4].round(4)}", flush=True)
    for pub in pubs.values():
        pub.unregister()
    sub.unregister()


def master_ready():
    try:
        return ServerProxy(uri).getPid("/course_check")[0] == 1
    except OSError:
        return False


root_out = p32.parent
children = []
try:
    children.append(subprocess.Popen(["rosmaster", "--core", "-p", str(port)]))
    wait_for(master_ready, "ROS master")
    rospy.init_node("course_check", disable_rosout=True)
    # 噪声采用讲义第九讲的连续谱密度与测量方差。
    for key, sigma in dict(ng=.015, na=.2, nbg=.001, nba=.01,
                           pnp_p=.05, pnp_q=.035, vo_pos=.045, vo_rot=.025).items():
        rospy.set_param("/aug_ekf/aug_ekf/" + key, sigma**2)
    children.append(subprocess.Popen([str(p31 / "devel/lib/ekf/ekf")]))
    children.append(subprocess.Popen([str(p32 / "devel/lib/aug_ekf/aug_ekf")]))
    replay("lecture-08/imu-marker-sample.npz", "ekf", "ekf_odom")
    replay("lecture-09/keyframe-sample.npz", "aug_ekf", "ekf_fused_odom")
finally:
    rospy.signal_shutdown("end")
    for child in reversed(children):
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
PY

# 完整回放后，让十讲验收能直接读取同一次运行的原生输出。
if [[ $mode == check ]]; then
    /usr/bin/python3 "$root/learning/docker/native_sample.py" "$output"
fi
