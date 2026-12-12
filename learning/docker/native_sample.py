"""从本次 ROS 回放中摘出第 6–9 讲要比较的记录，保留同一时刻的多次发布。"""

from pathlib import Path
import sys

import numpy as np


def main(folder):
    learning = Path(__file__).resolve().parents[1]
    columns = "time,x,y,z,qx,qy,qz,qw"
    samples = {}
    for name in (
        "tag_detector",
        "stereo_vo",
        "ekf",
        "aug_ekf",
        "proj3phase1_tag_detector",
        "proj3phase2_tag_detector",
        "proj3phase2_stereo_vo",
    ):
        source = folder / f"{name}.csv"
        with source.open() as f:
            if f.readline().strip() != columns:
                raise ValueError(f"{source} 的列顺序不符")
            result = np.loadtxt(f, delimiter=",", ndmin=2)
        if result.shape[1] != 8 or not np.isfinite(result).all():
            raise ValueError(f"{source} 的位姿格式错误")
        if name in ("ekf", "aug_ekf"):
            # 讲义只在视觉校正时保存位置。只取存在对应观测的原始消息，不做重采样。
            path, key = (
                ("lecture-08/imu-marker-sample.npz", "visual")
                if name == "ekf"
                else ("lecture-09/keyframe-sample.npz", "pnp")
            )
            with np.load(learning / path, allow_pickle=False) as data:
                t = data[key][:, 0]
            if not np.all(np.diff(t) > 2e-6):
                raise ValueError("观测时间需要单调且匹配窗不重叠")
            # 向量化查找每条输出 1 微秒以内是否有相应的视觉时刻。
            ts = result[:, 0]
            i = np.searchsorted(t, ts - 1e-6)
            result = result[(i < len(t)) & (t[i.clip(max=len(t) - 1)] <= ts + 1e-6)]
            if len(np.unique(result[:, 0])) < 0.8 * len(t):
                raise ValueError(f"{name} 与视觉观测重合的输出太少")
        samples[name] = result
        print(f"{name} 保留 {len(result)} 条，涵盖 {len(np.unique(result[:, 0]))} 个时间戳")
    np.savez_compressed(folder / "native-sample.npz", **samples)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
