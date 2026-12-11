"""离线准备。依赖 rosbags、NumPy、OpenCV contrib（含 ArUco）。课程数据链接见同目录 README。"""
from pathlib import Path
from rosbags.highlevel import AnyReader
import numpy as np, cv2, re
import argparse
parser=argparse.ArgumentParser(description="从课程原始 ROS1 bag 重建第 6–9 讲样本。")
parser.add_argument("bag_directory",type=Path,help="包含 images、realsense_1、ekf_A3 和 imu_pnp_vo 四个 .bag 文件的目录")
opts=parser.parse_args()
root=Path(__file__).resolve().parents[1]
data=root/'learning'
def path(i):
 p=data/f'lecture-{i:02d}';p.mkdir(exist_ok=True);return p
def stamp(h):return h.sec+h.nanosec*1e-9
def xyz(p):return [p.x,p.y,p.z]
def pose(p):return xyz(p.position)+xyz(p.orientation)+[p.orientation.w]
def datareader(name):
 return AnyReader([opts.bag_directory/(name+'.bag')])
def board_sample(name,phase,calib,board):
 tagdir=root/f'assignments/{phase}/catkin_ws/src'
 params=tagdir/calib;fs=cv2.FileStorage(str(params),cv2.FILE_STORAGE_READ)
 K,D=[fs.getNode(k).mat() for k in ('camera_matrix','distortion_coefficients')]
 ids=list(map(int,re.findall(r'\bid:\s*(\d+)',(tagdir/board).read_text())))
 det=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL))
 rows=[];frames=[];times=[];imu=[];pnp=[]
 with datareader(name) as reader:
  con=[c for c in reader.connections if c.msgtype.endswith('/Image') or c.msgtype.endswith('/Imu')]
  ni=0
  for conn,t,raw in reader.messages(connections=con):
   m=reader.deserialize(raw,conn.msgtype);ts=stamp(m.header.stamp)
   if conn.msgtype.endswith('/Imu'):
    imu.append([ts,*xyz(m.angular_velocity),*xyz(m.linear_acceleration)]);continue
   ni+=1
   if name=='images' and ni%40!=1:continue
   image=m.data.reshape(m.height,m.step)[:,:m.width]
   uv, found,_=det.detectMarkers(image)
   points=[];pixels=[]
   if found is None:continue
   for marker, corners in zip(found.ravel(),uv):
    if marker not in ids:continue
    idx=ids.index(marker);size=.20/1.5*1.524
    for j,corner in enumerate(corners[0]):
     points.append([((idx%6)*1.2-3.5+int(j in (1,2)))*size,((idx//6)*1.2-14.3+int(j in (2,3)))*size,0]);pixels.append(corner)
   X=np.float64(points);z=np.float64(pixels)
   if len(X)<8:continue
   ok,r,tv=cv2.solvePnP(X,z,K,D)
   if not ok:continue
   pnp.append([ts,*r.ravel(),*tv.ravel()])
   if name=='images':
    rows.extend([[len(times),*world,*px] for world,px in zip(X,z)]);times.append(ts)
    if len(frames)==0:frames.append(image.copy())
 if name=='images':
  np.savez_compressed(path(6)/'marker-sample.npz',matches=rows,t=times,K=K,D=D,first_image=frames[0])
 else:
  imu=np.asarray(imu);pnp=np.asarray(pnp); t0=pnp[0,0]
  a=imu[(imu[:,0]>=t0)&(imu[:,0]<t0+14)];z=pnp[pnp[:,0]<t0+14]
  np.savez_compressed(path(8)/'imu-marker-sample.npz',imu=a,visual=z)
 print(name,len(pnp),imu.shape if hasattr(imu,'shape') else len(imu),flush=True)
board_sample('images','proj2phase1','tag_detector/config/camera.yml','tag_detector/config/a.yml')
board_sample('ekf_A3','proj3phase1','ekf/config/TA-camera.yml','ekf/config/tag_1.yml')
with datareader('realsense_1') as r:
 con=[c for c in r.connections if c.msgtype.endswith('/Image')]
 pairs={};saved=[];last=None
 for conn,t,raw in r.messages(connections=con):
  m=r.deserialize(raw,conn.msgtype);ns=(m.header.stamp.sec,m.header.stamp.nanosec)
  pair=pairs.setdefault(ns,{});pair[int('infra2' in conn.topic)]=m.data.reshape(m.height,m.step)[:,:m.width]
  if len(pair)==2:
   if last is None:last=stamp(m.header.stamp)
   elapsed=stamp(m.header.stamp)-last
   if elapsed>=12 and elapsed<=15:
    saved.append((elapsed,pair[0],pair[1]))
   del pairs[ns]
   if elapsed>15:break
 args={}; subset=saved[::3]
 for i,(_,l,r) in enumerate(subset):
  for key,image in [('l',l),('r',r)]:
   args[f'{key}{i}']=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,90])[1]
 cfg=root/'assignments/proj2phase2/catkin_ws/src/stereo_vo/stereo_vo_estimator/config/realsense_1'
 for idx,n in enumerate(['left','right']):
  fs=cv2.FileStorage(str(cfg/(n+'.yaml')),cv2.FILE_STORAGE_READ);f=fs.getNode('projection_parameters')
  fx,fy,cx,cy=[f.getNode(k).real() for k in ('fx','fy','cx','cy')]
  args['K'+str(idx)]=np.array([[fx,0,cx],[0,fy,cy],[0,0,1]])
 cfgfile=next(cfg.glob('*unsync*'),None) or next(p for p in cfg.glob('*.yaml') if 'n3' in p.name)
 f=cv2.FileStorage(str(cfgfile),cv2.FILE_STORAGE_READ)
 args['T0'],args['T1']=[f.getNode('body_T_cam'+str(i)).mat() for i in (0,1)]
 dest=path(7)/'stereo'; dest.mkdir(exist_ok=True)
 np.savez_compressed(dest/'calibration.npz',time=np.array([z[0] for z in subset]),**{k:args[k] for k in ['K0','K1','T0','T1']})
 for i in range(0,len(subset),2):
  content={side+str(j):args[side+str(j)] for j in range(i,min(i+2,len(subset))) for side in 'lr'}
  np.savez_compressed(dest/f'pairs-{i:02d}.npz',**content)
 print('stereo',len(subset))
with datareader('imu_pnp_vo') as r:
 rows={'imu':[],'pnp':[],'vo':[]};base=None
 for c,t,raw in r.messages():
  m=r.deserialize(raw,c.msgtype);ts=stamp(m.header.stamp)
  if base is None:base=ts
  if ts-base > 14:break
  if c.msgtype.endswith('/Imu'):rows['imu'].append([ts,*xyz(m.angular_velocity),*xyz(m.linear_acceleration)])
  elif c.msgtype.endswith('/Odometry'):rows['pnp'].append([ts,*pose(m.pose.pose)])
  else:rows['vo'].append([ts,stamp(m.key_stamp),*pose(m.relative_pose)])
 np.savez_compressed(path(9)/'keyframe-sample.npz',**rows)
 print('augment',[(k,len(v)) for k,v in rows.items()])
