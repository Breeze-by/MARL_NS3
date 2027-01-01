"""Reconstruct the two tbov10 stalls from archived ROS messages, offline only."""
import sqlite3,math,numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
def read(task='tbov10'):
 for b in (0,1):
  db=sqlite3.connect(f'file:/mnt/local-runs/{task}/p1f1a2/bag/bag_{b}.db3?mode=ro',uri=True)
  types={k:(name[5:],get_message(tp)) for k,name,tp in db.execute("select id,name,type from topics where name like '/tb3/%'") if name[5:] in ['plan','local_plan','drive_diagnostics','odom','local_costmap/costmap','scan','tf']}
  for k,ts,data in db.execute('select topic_id,timestamp,data from messages where topic_id in ('+','.join(map(str,types))+')'):
   name,typ=types[k]
   m=deserialize_message(data,typ)
   if name=='drive_diagnostics': t=m.data[0]
   else:
    stamp=(m.transforms[0] if name=='tf' else m).header.stamp
    t=stamp.sec+stamp.nanosec*1e-9
   yield t,name,m
def pose(p):
 q=p.orientation
 return np.array((p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z*q.z+q.y*q.y))))
def xy(cost):
 j,i=np.where(np.array(cost.data).reshape(cost.info.height,-1)==100)
 return np.array([i+.5,j+.5]).T*cost.info.resolution+pose(cost.info.origin)[:2]

import yaml
from pathlib import Path
base=Path('/mnt/local-runs/tbov10/p1f1a2')
params=yaml.safe_load((base/'peer_nav2_tb3.yaml').read_text())
local=params['local_costmap']['local_costmap']['ros__parameters']
local.pop('filters')
local.update(plugins=['inflation_layer'],use_sim_time=False)
params['controller_server']['ros__parameters'].update(use_sim_time=False)
Path('params.yaml').write_text(yaml.safe_dump({'controller_server':params['controller_server'],'/**/local_costmap':{'ros__parameters':local}}))
times=iter([68,70,72,74,76,90,92,94,96,98,112,116])
sample=next(times)
with open('data.txt','w') as out:
 for t,n,m in read():
  if n=='odom': p=pose(m.pose.pose); v=m.twist.twist
  if n=='local_costmap/costmap': cost=m
  if n=='plan': plan=m
  if n=='tf':
   for tr in m.transforms:
    if tr.header.frame_id=='map' and tr.child_frame_id=='odom': tf=tr.transform
  if n=='drive_diagnostics' and t>=sample:
   i=cost.info
   print(sample,i.width,i.height,i.resolution,*pose(i.origin)[:2],file=out)
   # Invert Nav2's rounded OccupancyGrid encoding. The raw cost within
   # each bin is unavailable in the recording.
   a=np.asarray(cost.data,dtype=int)
   b=np.select([a<0,a==0,a==99,a==100],[255,0,253,254],1+np.ceil(251*(a-1)/97)).astype(int)
   print(*b,file=out)
   print(*p,v.linear.x,v.angular.z,len(plan.poses),file=out)
   yaw=2*math.atan2(tf.rotation.z,tf.rotation.w)
   c,s=math.cos(yaw),math.sin(yaw)
   for pt in plan.poses:
    x,y,a=pose(pt.pose)-[tf.translation.x,tf.translation.y,yaw]
    print(x*c+y*s,y*c-x*s,a,file=out)
   sample=next(times,None)
   if sample is None: break
