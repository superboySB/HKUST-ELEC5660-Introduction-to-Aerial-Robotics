# 从仓库根目录运行 ./learn。默认目标 course 包含 Python 讲义、样本、回放和三套网页仿真器。
FROM python:3.12-slim-bookworm AS course
ENV PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 \
    OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 \
    MPLBACKEND=Agg
WORKDIR /course
COPY learning/docker/requirements.lock /opt/elec5660/requirements.lock
# 也允许从挂载的离线 wheel 目录构建。
ARG PIP_FIND_LINKS
ARG PIP_NO_INDEX
RUN python -m pip install --disable-pip-version-check --no-cache-dir --only-binary=:all: \
        -r /opt/elec5660/requirements.lock \
    && python -m pip check \
    && python -c "import cv2, jupyterlab, nicegui, rosbags, scipy; assert hasattr(cv2.aruco, 'ArucoDetector')"
COPY --chown=1000:1000 assignments/ assignments/
COPY --chown=1000:1000 learning/ learning/
COPY course_notes/ course_notes/
COPY lab/lab1/lab1.pdf lab/lab1/
COPY lab/lab2/lab2.pdf lab/lab2/
COPY lab/lab3/Lab3.pdf lab/lab3/
COPY lab/lab2/uav_ws/src/traj_generator/src/traj_test.cpp lab/lab2/uav_ws/src/traj_generator/src/
COPY README.md LICENSE ./
RUN mkdir -p /course/learning/runs && chown 1000:1000 /course/learning/runs
ENV HOME=/tmp/elec5660 USER=learner LOGNAME=learner
USER 1000:1000
EXPOSE 8888 8081 8082 8083
CMD ["python", "learning/docker/serve.py"]

# 可选原生扩展。ROS 1 使用 Debian Bookworm 自带的 Python 3.11，
# Jupyter 沿用 course 的 Python 3.12。两套 NumPy 和 OpenCV 不互相注入。
FROM course AS full
USER root
ENV HOME=/root USER=root LOGNAME=root
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      build-essential clang-14 cmake pkg-config catkin ros-core rosbash ros-environment \
      ros-message-generation ros-message-runtime ros-std-msgs ros-geometry-msgs \
      libroscpp-dev libstd-msgs-dev libsensor-msgs-dev libgeometry-msgs-dev \
      libnav-msgs-dev libvisualization-msgs-dev libtf-dev libmessage-filters-dev \
      python3-rospy python3-sensor-msgs python3-nav-msgs python3-geometry-msgs python3-numpy python3-opencv \
      libcv-bridge-dev libopencv-dev libpcl-dev libpcl-conversions-dev libceres-dev \
      libeigen3-dev libdw-dev libboost-filesystem-dev libboost-program-options-dev \
      libboost-system-dev xvfb xauth \
    && rm -rf /var/lib/apt/lists/*
# 课程 tag_detector 依赖独立的 aruco::MarkerDetector，而 Python 用 cv2.aruco。
# 从仓库编译原课所用版本。限制并行度以降低 Eigen 模板编译的内存峰值。
COPY workspace_template/ELEC5660/docker/aruco-3.1.15/ /tmp/elec5660-aruco/
RUN cmake -S /tmp/elec5660-aruco -B /tmp/aruco-build -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_UTILS=OFF -DBUILD_GLSAMPLES=OFF -DUSE_OWN_EIGEN3=OFF \
    && cmake --build /tmp/aruco-build --parallel 1 \
    && cmake --install /tmp/aruco-build && ldconfig \
    && rm -rf /tmp/elec5660-aruco /tmp/aruco-build
WORKDIR /course
ENV HOME=/tmp/elec5660 USER=learner LOGNAME=learner
USER 1000:1000
