from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np


def _poly_derivative(coeffs: np.ndarray) -> np.ndarray:
    """Derivative of a polynomial with coefficients in descending powers."""
    degree = len(coeffs) - 1
    if degree <= 0:
        return np.array([0.0])
    return np.array([coeffs[i] * (degree - i) for i in range(degree)], dtype=float)


def _basis(degree, order, u):  # 归一化时间 u 上各幂基函数的 order 阶导数。
    return np.array([math.prod(range(j-order+1,j+1))*u**(j-order) if j >= order else 0.0 for j in range(degree+1)])  # 不足阶的项消失。


def _fit(waypoints, n_seg, total_time, method):  # 各轴共享约束和时长，一次求解三个坐标。
    if not np.isfinite(total_time) or total_time <= 0:
        raise ValueError("total_time must be positive")
    order = 4 if method == "snap" else 3  # 惩罚四阶或三阶时间导数。
    deg = 2*order-1  # 七次八系数或五次六系数，对应课程 n 的定义。
    width = deg+1  # 每段的自由系数数量。
    dt = total_time/n_seg  # 使用等时分配，便于公平比较三种代价。
    durations = np.full(n_seg,dt)  # 传给课程查询接口的实际时长。
    def row(seg, d, u):  # 在全局未知向量中选出特定段的导数。
        r = np.zeros(n_seg*width)  # 其他段的系数不参与这个约束。
        r[seg*width:(seg+1)*width] = _basis(deg,d,u)  # 求解在单位时间进行。
        return r  # 各段时长相同，连接导数时公共缩放会抵消。
    rows, targets = [], []  # 相同约束结构对应三列空间坐标右端。
    zeros = np.zeros(3)  # 静止端点及连续性约束的目标值。
    for seg in range(n_seg):
        rows.extend([row(seg,0,0),row(seg,0,1)])  # 每段起止都过对应路点。
        targets.extend(waypoints[seg:seg+2])  # 加入三维起止位置。
        for d in range(1,order):
            if method == "smooth" or seg == 0:  # 基线每站停车，优化方法只钉住全局起始导数。
                rows.append(row(seg,d,0))
                targets.append(zeros)
            if method == "smooth" or seg == n_seg-1:
                rows.append(row(seg,d,1))  # 基线也在每段末端停车。
                targets.append(zeros)
            elif seg < n_seg-1:
                rows.append(row(seg,d,1)-row(seg+1,d,0))  # 段末导数等于下一段起始导数。
                targets.append(zeros)
    A, b = np.stack(rows), np.stack(targets)  # 每行代表一个标量约束，三个轴并行。
    if method == "smooth":
        C = np.linalg.solve(A,b)  # 恰好六个边界条件确定每段五次曲线。
    else:
        H = np.zeros((width,width))  # 一个时间归一化段的导数能量矩阵。
        for j in range(order,width):
            for k in range(order,width):
                H[j,k] = _basis(deg,order,1)[j]*_basis(deg,order,1)[k]/(j+k-2*order+1)  # 积分 u 的幂。
        Q = np.kron(np.eye(n_seg),H)  # 各段积分相加，等时分配下省略公共比例因子。
        K = np.block([[Q,A.T],[A,np.zeros((len(A),len(A)))]])  # 一阶最优条件与等式约束。
        C = np.linalg.solve(K,np.vstack([np.zeros((len(Q),3)),b]))[:len(Q)]  # 去掉拉格朗日乘子。
    physical = C.reshape(n_seg,width,3)/dt**np.arange(width)[None,:,None]  # 从 u=t/dt 换回以秒计的系数。
    return (*[physical[:,:,axis].T for axis in range(3)],durations)  # 每轴形状为 系数×段。


def _generate_smooth_only(waypoints, n_seg, total_time):
    return _fit(waypoints, n_seg, total_time, "smooth")

def _generate_minimum_jerk(waypoints, n_seg, total_time):
    return _fit(waypoints, n_seg, total_time, "jerk")

def _generate_minimum_snap(waypoints, n_seg, total_time):
    return _fit(waypoints, n_seg, total_time, "snap")


@dataclass
class TrajectoryGenerator:
    """Polynomial trajectory generator with multiple methods."""

    waypoints: np.ndarray
    method: str = "snap"
    total_time: float = 25.0

    def __post_init__(self) -> None:
        self.waypoints = np.asarray(self.waypoints, dtype=float)
        if self.waypoints.ndim != 2 or self.waypoints.shape[1] != 3:
            raise ValueError("waypoints must be shaped (N, 3)")
        self.n_seg = self.waypoints.shape[0] - 1
        if self.n_seg < 1:
            raise ValueError("need at least two waypoints")

        if self.method not in {"smooth", "jerk", "snap"}:
            raise ValueError("method must be 'smooth', 'jerk', or 'snap'")

        # Set polynomial order based on method
        if self.method == "smooth":
            self.n = 6  # quintic (5th order, 6 coefficients)
        elif self.method == "jerk":
            self.n = 6  # 6th order
        else:  # snap
            self.n = 8  # 8th order

        self._prepare()

    def _prepare(self) -> None:
        """Prepare trajectory by calling appropriate generation method."""
        if self.method == "smooth":
            self.c_x, self.c_y, self.c_z, self.T_scale = _generate_smooth_only(
                self.waypoints, self.n_seg, self.total_time
            )
        elif self.method == "jerk":
            self.c_x, self.c_y, self.c_z, self.T_scale = _generate_minimum_jerk(
                self.waypoints, self.n_seg, self.total_time
            )
        else:  # snap
            self.c_x, self.c_y, self.c_z, self.T_scale = _generate_minimum_snap(
                self.waypoints, self.n_seg, self.total_time
            )

    def _segment_time(self, t: float) -> tuple[int, float]:
        t = max(0., float(t))
        for seg in range(self.n_seg):
            if t - self.T_scale[seg] <= 0.0:
                return seg, t
            t -= self.T_scale[seg]
        # Clamp to the end of the last segment
        return self.n_seg - 1, self.T_scale[self.n_seg - 1]

    def evaluate(self, t: float) -> np.ndarray:
        seg, local_t = self._segment_time(t)
        coeff_x = self.c_x[:, seg][::-1]
        coeff_y = self.c_y[:, seg][::-1]
        coeff_z = self.c_z[:, seg][::-1]

        s_des = np.zeros(11)
        s_des[0] = np.polyval(coeff_x, local_t)
        s_des[1] = np.polyval(coeff_y, local_t)
        s_des[2] = np.polyval(coeff_z, local_t)

        dcoeff_x = _poly_derivative(coeff_x)
        dcoeff_y = _poly_derivative(coeff_y)
        dcoeff_z = _poly_derivative(coeff_z)

        s_des[3] = np.polyval(dcoeff_x, local_t)
        s_des[4] = np.polyval(dcoeff_y, local_t)
        s_des[5] = np.polyval(dcoeff_z, local_t)

        s_des[6:9] = [np.polyval(_poly_derivative(dc), local_t) for dc in (dcoeff_x, dcoeff_y, dcoeff_z)]
        return s_des
