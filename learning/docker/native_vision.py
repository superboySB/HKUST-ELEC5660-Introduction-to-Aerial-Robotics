"""用第 6、7 讲的真实图像驱动 P2 和 P3 的视觉 C++ 节点。由 native.sh check 在 full 镜像中调用。"""

import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from xmlrpc.client import ServerProxy

import cv2
import numpy as np

root, output = (Path(arg).resolve() for arg in sys.argv[1:])
lessons = root / "learning"

# 原版节点调用 cv::namedWindow / imshow。使用 Debian Qt 的离屏平台，无需连接宿主机显示器。
os.environ["QT_QPA_PLATFORM"] = "offscreen"
# 在导入 rospy 前隔离 ROS 网络，只在容器回环地址创建临时 master。
with socket.socket() as sock:
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
uri = f"http://127.0.0.1:{port}"
os.environ.update(ROS_MASTER_URI=uri, ROS_IP="127.0.0.1")
os.environ.pop("ROS_HOSTNAME", None)
os.environ.pop("ROS_NAMESPACE", None)

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image


def wait_for(ready, stage, process, timeout=20):
    deadline = time.monotonic() + timeout
    while not ready():
        status = process.poll()
        if status is not None:
            raise RuntimeError(f"{stage} 进程提前退出，返回码 {status}")
        if time.monotonic() >= deadline:
            raise TimeoutError(f"{stage} 等待超过 {timeout} 秒")
        time.sleep(0.02)


def master_ready():
    try:
        return ServerProxy(uri).getPid("/vision_check")[0] == 1
    except OSError:
        return False


def publish(pub, frame, stamp):
    if frame is None or frame.ndim != 2 or frame.dtype != np.uint8:
        raise ValueError("需要单通道 uint8 图像")
    msg = Image()
    msg.header.stamp = stamp
    msg.encoding = "mono8"
    msg.height, msg.width = frame.shape
    msg.step = msg.width
    msg.data = frame.tobytes()
    pub.publish(msg)


def pose_row(msg, stamp):
    # 一帧输入只对应同一时间戳的输出，不能用前一帧的结果充数。
    if msg.header.stamp != stamp:
        raise ValueError(f"时间戳不一致，发送 {stamp}，收到 {msg.header.stamp}")
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    row = np.array([stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    if not np.isfinite(row).all() or abs(np.linalg.norm(row[4:]) - 1) > 1e-5:
        raise ValueError(f"位姿包含非有限数或四元数未归一化 {row}")
    return row


def save(name, rows):
    path = output / f"{name}.csv"
    np.savetxt(path, rows, delimiter=",", header="time,x,y,z,qx,qy,qz,qw", comments="")
    print(
        f"{name} 输出 {len(rows)} 帧，末位置 (m) {rows[-1][1:4].round(4)}，写入 {path}",
        flush=True,
    )


def start_node(phase, name, *args):
    # 各工作区有同名节点。单独设置 ROS_NAMESPACE，避免一个节点顶掉另一个。
    ws = output / phase
    exe = ws / f"devel/lib/{name}/{name}"
    child = subprocess.Popen([str(exe), *args], env=dict(os.environ, ROS_NAMESPACE="/" + phase))
    children.append(child)
    return child


def rotation(row):
    # CSV 中的四元数顺序是 x,y,z,w。转成旋转矩阵后 q 和 -q 表示相同的姿态。
    x, y, z, w = row[4:] / np.linalg.norm(row[4:])
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + 2 * (w * cross + cross @ cross)


def tag_check(phase):
    cfg = output / phase / "src/tag_detector/config"
    tag = start_node(
        phase,
        "tag_detector",
        f"_cam_cal_file:={cfg}/camera.yml",
        f"_board_config_file:={cfg}/a.yml",
    )
    prefix = f"/{phase}/tag_detector"
    pub = rospy.Publisher(prefix + "/image_raw", Image, queue_size=2)
    ours, ref = [], []
    sub = rospy.Subscriber(prefix + "/odom_yourwork", Odometry, ours.append)
    control = rospy.Subscriber(prefix + "/odom_ref", Odometry, ref.append)
    wait_for(
        lambda: all(s.get_num_connections() for s in (pub, sub, control)), phase + " 连接", tag
    )
    # 样本只有第一张原图。其余帧保存的是角点，不能当作原始视频输入检测器。
    with np.load(lessons / "lecture-06/marker-sample.npz") as data:
        stamp = rospy.Time.from_sec(float(data["t"][0]))
        publish(pub, data["first_image"], stamp)
    wait_for(lambda: ours and ref, phase + " 两种 PnP 输出", tag)
    pose, baseline = pose_row(ours[0], stamp), pose_row(ref[0], stamp)
    # P3.2 的 odom_yourwork 已经转换到世界系，不能直接与相机系的 odom_ref 比。
    if phase != "proj3phase2":
        if pose[3] <= 0:
            raise ValueError("标定板在相机坐标系中的深度应为正")
        delta = np.linalg.norm(pose[1:4] - baseline[1:4])
        cosine = abs(pose[4:] @ baseline[4:])
        angle = np.degrees(2 * np.arccos(np.clip(cosine, 0, 1)))
        print(f"{phase} 首帧相对 OpenCV solvePnP 的平移差 {delta:.4f} m，旋转差 {angle:.3f}°")
    return pose


def tag_comparison():
    tag = tag_check("proj2phase1")
    save("tag_detector", [tag])
    # P3.1 保留 P2.1 的相机系输出，外参转换在 EKF 内执行。
    raw = tag_check("proj3phase1")
    np.testing.assert_allclose(raw[1:4], tag[1:4], atol=1e-6, rtol=0)
    np.testing.assert_allclose(rotation(raw), rotation(tag), atol=1e-6, rtol=0)
    save("proj3phase1_tag_detector", [raw])

    # P3.2 在检测节点里就做外参转换。R_ab 把 b 系向量变换到 a 系，
    # t_ab 为 b 原点在 a 系的坐标。w、t、c、b 分别代表世界、标定板、相机、机体。
    body = tag_check("proj3phase2")
    R_wt = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
    R_bc = np.diag([1, -1, -1])
    t_bc = np.array([0.07, -0.02, 0.01])
    R_wc = R_wt @ rotation(tag).T
    R_wb = R_wc @ R_bc.T
    t_wb = -R_wc @ tag[1:4] - R_wb @ t_bc
    np.testing.assert_allclose(body[1:4], t_wb, atol=1e-6, rtol=0)
    np.testing.assert_allclose(rotation(body), R_wb, atol=1e-6, rtol=0)
    print(
        f"P3.2 外参复算位置差 {np.linalg.norm(body[1:4] - t_wb):.3g} m，"
        f"旋转矩阵差的 Frobenius 范数 {np.linalg.norm(rotation(body) - R_wb):.3g}"
    )
    save("proj3phase2_tag_detector", [body])


def stereo_check():
    # 两份配置使用相同的绝对图像话题。两节点共享一对输入，根据命名空间区分输出。
    phases = ("proj2phase2", "proj3phase2")
    nodes, received, rows, subscribers = {}, {}, {}, []
    for phase in phases:
        cfg = (
            output
            / phase
            / "src/stereo_vo/stereo_vo_estimator/config/realsense_1/realsense_n3_unsync.yaml"
        )
        nodes[phase] = start_node(phase, "stereo_vo", str(cfg))
        received[phase], rows[phase] = [], []
        topic = f"/{phase}/stereo_vo_node/Odometry"
        sub = rospy.Subscriber(topic, Odometry, received[phase].append)
        subscribers.append(sub)
        wait_for(sub.get_num_connections, topic + " 连接", nodes[phase])
    pubs = [
        rospy.Publisher(f"/camera/infra{i}/image_rect_raw", Image, queue_size=2) for i in (1, 2)
    ]
    wait_for(
        lambda: all(pub.get_num_connections() == 2 for pub in pubs),
        "双目图像话题连接两个节点",
        nodes["proj2phase2"],
    )
    pairs = lessons / "lecture-07/stereo"
    with np.load(pairs / "calibration.npz") as data:
        times = data["time"]
    for i, t in enumerate(times):
        stamp = rospy.Time.from_sec(float(t))
        # 每个压缩包中有至多两对 JPEG。左右图共用时间戳，两节点均输出后再发下一对。
        with np.load(pairs / f"pairs-{i // 2 * 2:02d}.npz") as data:
            for side, pub in zip("lr", pubs):
                frame = cv2.imdecode(data[f"{side}{i}"], cv2.IMREAD_GRAYSCALE)
                publish(pub, frame, stamp)
        for phase in phases:
            wait_for(
                lambda: len(received[phase]) > i, f"{phase} 第 {i + 1} 对图像", nodes[phase]
            )
            rows[phase].append(pose_row(received[phase][i], stamp))
    first, second = (rows[key] for key in phases)
    if len(first) < 2 or np.allclose(first[0][1:4], first[-1][1:4]):
        raise ValueError("双目样本中相机有运动，未检测到位移")
    save("stereo_vo", first)
    # 两份源码使用同一 VO 估计器与标定。逐帧检查位置和姿态，不比较四元数符号。
    for a, b in zip(first, second):
        np.testing.assert_allclose(a[1:4], b[1:4], atol=1e-5, rtol=0)
        np.testing.assert_allclose(rotation(a), rotation(b), atol=1e-5, rtol=0)
    save("proj3phase2_stereo_vo", second)


children = []
try:
    master = subprocess.Popen(["rosmaster", "--core", "-p", str(port)])
    children.append(master)
    wait_for(master_ready, "ROS master", master)
    rospy.init_node("vision_check", disable_rosout=True)
    tag_comparison()
    stereo_check()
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
