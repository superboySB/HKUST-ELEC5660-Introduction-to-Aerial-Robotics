"""在课程仓库中重建第十讲综合实验。"""
import numpy as np
from scipy.spatial.transform import Rotation  # 欧拉角与三维旋转矩阵互换。
def rot(a):  # 状态角排列为 roll、pitch、yaw。
    return Rotation.from_euler('ZXY',a[[2,0,1]]).as_matrix()  # 课程内禀 Z-X-Y 顺序。
def angles(R):  # 把一个旋转还原成状态使用的角顺序。
    return Rotation.from_matrix(R).as_euler('ZXY')[[1,2,0]]  # SciPy 返回 yaw、roll、pitch。
def wrap(a):  # 角残差跨 ±π 时选择短弧。
    return (a+np.pi)%(2*np.pi)-np.pi  # 结果属于 [−π,π)。
def rates_matrix(a):  # 由机体系角速度求三个 ZXY 欧拉角导数，远离横滚奇异点。
    r,p,_=a; cr=np.cos(r); sr=np.sin(r); cp=np.cos(p); sp=np.sin(p)  # 预计算三角函数。
    return np.array([[cp,0,sp],[sr*sp/cr,1,-sr*cp/cr],[-sp/cr,0,cp/cr]])  # 上讲 E 矩阵的逆。
def motion(x,u):  # 输出物理时间导数，输入顺序为陀螺和加速度计。
    a=x[3:6]; w=u[:3]-x[9:12]; f=u[3:]-x[12:15]  # 在机体系扣除两类偏置。
    return np.r_[x[6:9],rates_matrix(a)@w,rot(a)@f-[0,0,9.81],np.zeros(6)]  # 世界 z 向上，静止加计读约 +g。
def predict(x,P,u,dt):  # 同一函数可传播 15 维与 21 维状态，关键帧克隆保持静止。
    n=len(x); A=np.zeros((n,n)); A[:3,6:9]=np.eye(3); e=1e-5  # 位置导数依赖速度。
    for j in range(3,6):  # 仅三个姿态分量具有非线性偏导。
        h=np.zeros(n); h[j]=e; A[:15,j]=(motion(x+h,u)-motion(x-h,u))/(2*e)  # 中心差分线性化。
    G=np.zeros((n,12)); E=rates_matrix(x[3:6]); R=rot(x[3:6])  # 准备噪声输入矩阵。
    A[3:6,9:12]=-E; A[6:9,12:15]=-R  # 偏置误差对角速度和加速度的影响。
    G[3:6,:3]=-E; G[6:9,3:6]=-R; G[9:15,6:]=np.eye(6)  # 两种传感器白噪声和两种偏置随机游走。
    F=np.eye(n)+dt*A; Qc=np.diag(np.repeat([.015**2,.2**2,.001**2,.01**2],3))  # 自选连续时间噪声谱密度。
    y=x.copy(); y[:15]+=dt*motion(x,u); y[3:6]=wrap(y[3:6])  # 一阶推进均值，仅更新当前状态。
    return y,F@P@F.T+dt*G@Qc@G.T  # 连续白噪声的一阶离散协方差与 dt 成正比。
def correct(x,P,z,pred,H,V):  # 通用于绝对和相对的六维观测。
    innovation=z-pred; innovation[3:]=wrap(innovation[3:])  # 米量直接相减，角度取短弧。
    S=H@P@H.T+V; K=np.linalg.solve(S,H@P).T  # 解方程求增益，无须显式取逆。
    y=x+K@innovation; y[3:6]=wrap(y[3:6])  # 用观测更新状态均值。
    if len(y)==21: y[18:21]=wrap(y[18:21])  # 克隆姿态同样保持标准角域。
    M=np.eye(len(x))-K@H; Pnew=M@P@M.T+K@V@K.T  # Joseph 形式保持协方差对称与半正定。
    return y,(Pnew+Pnew.T)/2  # 消除浮点非对称。

J=np.vstack([np.eye(15),np.eye(15)[:6]]); C=np.eye(21)[:6]  # J 增广，C 从完整状态取绝对位姿。
def clone(x,P):  # 删除旧克隆，再把当前位姿复制一次。
    return J@x[:15],J@P[:15,:15]@J.T  # 完整复制交叉项。
def rel(x):  # 期望 VO 观测，在关键帧机体系中表达。
    B=rot(x[18:21]).T; return np.r_[B@(x[:3]-x[15:18]),angles(B@rot(x[3:6]))]  # 先取相对平移，再取相对姿态。
def jac_rel(x):  # 相对测量只依赖两组位姿，共 12 个非零列。
    H=np.zeros((6,21)); e=1e-5  # 用中心差分近似状态雅可比。
    for j in [*range(6),*range(15,21)]:  # 跳过速度及偏置。
        v=np.zeros(21); v[j]=e; diff=rel(x+v)-rel(x-v); diff[3:]=wrap(diff[3:])  # 处理角度在 π 处的分支。
        H[:,j]=diff/(2*e)  # 填入本列。
    return H  # 保留关键帧导数。

from pathlib import Path  # 定位随仓库提供的原项目代码。
import sys  # 注册课程仿真包。
root=Path(__file__).resolve().parents[2]  # 从本脚本所在讲次回到仓库根目录。
sys.path.insert(0,str(root/'assignments/proj1phase3'))  # 使用完成作业后的三维导航入口。
from sim.trajectories import build_map,build_generator_from_map  # 使用课程地图及路点生成器。
from sim.simulator import rk4_step  # 原版四阶刚体状态积分。
from sim.dynamics import quad_eom  # 课程 13 维刚体真值模型。
from sim.model import QuadParams  # 模型参数来自 500 g 四旋翼。
from sim.controller import Controller  # 位置反馈改用滤波器估计。
from sim.math_utils import quaternion_to_R,R_to_quaternion  # 转换课程的世界到机体四元数。
mp=build_map('Map 1'); gen=build_generator_from_map(mp,'smooth'); plant=QuadParams(); controller=Controller(plant)  # 建立路线与飞控。
dt=.01; s=np.zeros(13); s[:3]=mp[0]-.5; s[6]=1.  # 从地图给定的起点、单位姿态静止出发。
x,P=clone(np.r_[s[:3],np.zeros(12)],np.eye(15)*.001); ref_pose=x[:6].copy()  # 初始化绝对位姿并建立关键帧。
noise=np.random.default_rng(5660); V=np.diag([.008**2]*3+[.004**2]*3); out=[]  # 合成观测噪声与记录表。
for k in range(2500):  # 100 Hz，连续 25 秒。
    ts=k*dt; des=gen.evaluate(ts); feedback=np.zeros(13)  # 查询该时刻的期望运动。
    feedback[:3]=x[:3]; feedback[3:6]=x[6:9]; feedback[6:10]=R_to_quaternion(rot(x[3:6]).T)  # 只向飞控送估计位姿速度。
    gyro=s[10:]+noise.normal(0,.001,3); feedback[10:]=gyro  # 陀螺按实际机体角速度加噪。
    force,moment=controller(ts,feedback,des); specific=np.array([0,0,force/plant.mass])+noise.normal(0,.025,3)  # 零外扰质心处比力。
    s=rk4_step(quad_eom,ts,s,dt,force,moment,np.zeros(3),plant)  # 用飞控输出推进真实刚体。
    x,P=predict(x,P,np.r_[gyro,specific],dt); R=quaternion_to_R(s[6:10]).T  # IMU 只预测估计状态。
    truth=np.r_[s[:3],angles(R)]  # 真值用于传感器建模和评分。
    if (k+1)%10==0:  # 模拟每 0.1 s 输出一次 VO 相对姿态。
        z=rel(np.r_[truth,np.zeros(9),ref_pose])+noise.normal(0,np.sqrt(np.diag(V)))  # 关键帧到当前帧的带噪观测。
        x,P=correct(x,P,z,rel(x),jac_rel(x),V)  # 用六维观测更新估计。
    if (k+1)%100==0: x,P=clone(x,P); ref_pose=truth.copy()  # 每秒切换关键帧。
    out.append(np.r_[ts+dt,gen.evaluate(ts+dt)[:3],s[:3],x[:3]])  # 存时刻、参考、真值和估计。
log=np.asarray(out); obs=mp[1:-1]-.5  # 取课程的障碍格心。
np.savez_compressed(Path(__file__).parent/'closed-loop-sample.npz',log=log,obs=obs)  # 输出为讲义可依据真值独立复核的小文件。
