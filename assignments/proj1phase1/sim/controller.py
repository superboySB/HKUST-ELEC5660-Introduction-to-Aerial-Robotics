"""Project 1 Phase 1 学习分支参考解：位置 PD 与旋转矩阵姿态反馈。"""

import numpy as np  # 向量按 [x, y, z] 排列，矩阵乘法用 @。

from .math_utils import quaternion_to_R  # 返回课程四元数表示的世界到机体旋转。
from .model import QuadParams  # 复用仿真器的质量、重力、惯量与推力范围。


def desired_force(s, ref, params, kp, kd):  # 外环把位置、速度误差换成世界系期望合力（含重力补偿）。
    pos_error = ref[0:3] - s[0:3]  # 目标减实际，正误差表示应向该轴正方向加速。
    vel_error = ref[3:6] - s[3:6]  # 速度反馈抑制冲过目标的趋势。
    accel = ref[6:9] + kp * pos_error + kd * vel_error  # 加速度前馈加逐轴 PD，单位 m/s²。
    accel[2] += params.grav  # 电机还必须抵消向下的重力。
    accel[2] = max(accel[2], 0.1 * params.grav)  # 本解针对正立飞行，为推力方向保留正的竖直分量。
    max_horizontal = accel[2] * np.tan(params.maxangle)  # 水平分量上界，由允许的倾角决定。
    horizontal = np.linalg.norm(accel[:2])  # 合并 x、y 两轴，得到水平分量大小。
    if horizontal > max_horizontal:  # 水平需求会超过倾角限制时才缩放。
        accel[:2] *= max_horizontal / horizontal  # 保持水平方向，缩小幅值。
    return params.mass * accel  # m × a 得到牛顿。


def desired_rotation(force, yaw):  # 用推力方向和期望航向构造机体到世界的期望旋转矩阵。
    z_axis = force / np.linalg.norm(force)  # 第三列沿所需推力方向。
    heading = np.array([np.cos(yaw), np.sin(yaw), 0.0])  # 期望偏航给出水平航向参考轴。
    y_axis = np.cross(z_axis, heading)  # 叉积给出同时垂直于推力与航向参考的轴。
    y_axis /= np.linalg.norm(y_axis)  # 归一化，上一函数限定倾角保证这里不退化。
    x_axis = np.cross(y_axis, z_axis)  # 补齐右手正交基。
    return np.column_stack((x_axis, y_axis, z_axis))  # 三列分别是机体三个轴在世界系的方向。


class Controller:  # 仿真器每个控制周期调用此对象。
    def __init__(self, params: QuadParams):  # 初始化课程模型与逐轴增益。
        self.params = params  # 使用创建仿真器时传入的同一组物理参数。
        self.Kp_pos = np.array([7.0, 7.0, 10.0])  # 位置误差到加速度，单位 s⁻²。
        self.Kd_pos = np.array([4.8, 4.8, 6.0])  # 速度误差到加速度，单位 s⁻¹。
        self.Kp_angle = np.array([95.0, 95.0, 65.0])  # 姿态误差到角加速度。
        self.Kd_angle = np.array([17.0, 17.0, 13.0])  # 角速度阻尼，抑制姿态振荡。

    def reset(self):  # 仿真器重置实验时调用。
        pass  # 这个控制器没有积分器或历史量需要清零。

    def __call__(self, t, s, s_des):  # t 为秒；时变参考已经包含在 s_des 中。
        force = desired_force(s, s_des, self.params, self.Kp_pos, self.Kd_pos)  # 外环计算所需世界系力。
        R = quaternion_to_R(s[6:10]).T  # 转置后映射机体到世界；第三列为当前推力单位方向。
        Rd = desired_rotation(force, s_des[9])  # 结合期望偏航，得到目标姿态。
        F = np.clip(force @ R[:, 2], self.params.minF, self.params.maxF)  # 投影到当前机体 z 轴，限制总推力。
        skew_error = 0.5 * (R.T @ Rd - Rd.T @ R)  # 取相对旋转的反对称部分，符号取“当前转向目标”。
        error = np.array([skew_error[2, 1], skew_error[0, 2], skew_error[1, 0]])  # 抽取滚转、俯仰、偏航方向的误差。
        omega = s[10:13]  # 陀螺角速度在机体系，单位 rad/s。
        omega_ref = R.T @ np.array([0.0, 0.0, s_des[10]])  # 仅前馈绕世界竖直轴的航向变化率。
        alpha = self.Kp_angle * error + self.Kd_angle * (omega_ref - omega)  # 姿态回复项与阻尼项相加。
        inertia = self.params.I  # 机体系惯量矩阵，单位 kg·m²。
        M = inertia @ alpha + np.cross(omega, inertia @ omega)  # 用刚体欧拉方程把角加速度换成机体系力矩。
        return float(F), M  # 仿真器接受一个总推力（N）和三轴力矩（N·m）。
