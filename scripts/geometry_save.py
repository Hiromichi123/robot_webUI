"""Disk-indexed global 5 cm voxel map; stores geometry without RGB."""
from pathlib import Path
import sqlite3,os,json,time
from collections import OrderedDict
import numpy as np
VOXEL=.05

def open_map(root):
 root=Path(root);root.mkdir(parents=True,exist_ok=True);db=sqlite3.connect(root/'voxels.sqlite')
 db.execute('PRAGMA journal_mode=WAL');db.execute('PRAGMA synchronous=NORMAL');db.execute('PRAGMA cache_size=-4096')
 db.execute('CREATE TABLE IF NOT EXISTS voxels(kx INTEGER,ky INTEGER,kz INTEGER,x REAL,y REAL,z REAL,intensity REAL,PRIMARY KEY(kx,ky,kz)) WITHOUT ROWID');db.commit();return db

def add_geometry(db,arr,seen=None):
 keys=np.floor(arr[:,:3]/VOXEL).astype(np.int64);_,ids=np.unique(keys,axis=0,return_index=True);before=db.total_changes
 rows=[]
 for i in ids:
  key=tuple(map(int,keys[i]))
  if seen is not None and key in seen:
   seen.move_to_end(key);continue
  rows.append((*key,*map(float,arr[i,:4])))
  if seen is not None:
   seen[key]=None
   if len(seen)>100000:seen.popitem(last=False)
 if rows:
  db.executemany('INSERT OR IGNORE INTO voxels VALUES(?,?,?,?,?,?,?)',rows);db.commit()
 return db.total_changes-before

def export_geometry(root,path):
 db=open_map(root);n=db.execute('SELECT COUNT(*) FROM voxels').fetchone()[0]
 if n==0:db.close();return 0
 path=Path(path);temp=Path(str(path)+'.part')
 header=('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH '+str(n)+'\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS '+str(n)+'\nDATA binary\n').encode('ascii')
 with temp.open('wb') as f:
  f.write(header);cursor=db.execute('SELECT x,y,z,intensity FROM voxels')
  while rows:=cursor.fetchmany(10000):f.write(np.asarray(rows,np.float32).tobytes())
  f.flush();os.fsync(f.fileno())
 assert temp.stat().st_size==len(header)+n*16;temp.replace(path);db.close();return n

def writer(root,q):
 import signal,resource
 signal.signal(signal.SIGINT,signal.SIG_IGN);db=open_map(root);frames=points=0;seen=OrderedDict();max_batch_ms=0
 try:
  while True:
   arr=q.get()
   if arr is None:break
   tick=time.monotonic();points+=add_geometry(db,arr,seen);frames+=1;max_batch_ms=max(max_batch_ms,(time.monotonic()-tick)*1000)
   if frames%10==0:
    (Path(root)/'writer.json').write_text(json.dumps({'frames':frames,'points':points,'rss_peak_mb':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,'recent_voxels':len(seen),'max_batch_ms':max_batch_ms}))
 finally:db.close()

def main():
 import rclpy,signal,argparse,multiprocessing,resource,queue,datetime
 from rclpy.signals import SignalHandlerOptions
 from rclpy.node import Node
 from rclpy.qos import qos_profile_sensor_data
 from sensor_msgs.msg import PointCloud2
 from sensor_msgs_py.point_cloud2 import read_points_numpy
 # The registered cloud is already in the SLAM world frame. No MID360
 # extrinsics, camera calibration, or a second odometry transform is needed.
 p=argparse.ArgumentParser();p.add_argument('--seconds',type=float,default=0);p.add_argument('--session-root');p.add_argument('--status-file');args=p.parse_args()
 stamp=datetime.datetime.now().strftime('%Y%m%d_%H%M%S');base=Path.home()/'lidar_maps';root=Path(args.session_root) if args.session_root else base/('pointlio_5cm_'+stamp)
 if args.session_root and root.exists():raise RuntimeError('Session already exists')
 db=open_map(root);db.close()
 def report(state,**values):
  if not args.status_file:return
  from slam_recording_status import process_identity,atomic_status
  atomic_status(args.status_file,{'state':state,'pid':os.getpid(),'identity':process_identity(),'session_path':str(root),**values})
 ctx=multiprocessing.get_context('spawn');q=ctx.Queue(maxsize=32);process=ctx.Process(target=writer,args=(str(root),q));process.start();stop=[False]
 def handler(signum,frame):stop[0]=True
 rclpy.init(args=['--ros-args','--log-level','error'],signal_handler_options=SignalHandlerOptions.NO);signal.signal(signal.SIGINT,handler);signal.signal(signal.SIGTERM,handler)
 report('starting')
 sampling={'skipped':0,'queue_full':0,'queued':0}
 class GeometryNode(Node):
  def __init__(self):
   super().__init__('jt16_geometry_recorder')
   self.last_input=0
   self.frames=0
   self.frame_id=None
   self.subscription=self.create_subscription(PointCloud2,'/cloud_registered',self.cloud,qos_profile_sensor_data)
  def cloud(self,msg):
   now=time.monotonic()
   if now-self.last_input<.2:sampling['skipped']+=1;return
   if not msg.header.frame_id or msg.width*msg.height>1000000:return
   if self.frame_id is not None and msg.header.frame_id!=self.frame_id:
    raise RuntimeError('SLAM world frame changed during recording')
   fields={f.name for f in msg.fields}
   if not {'x','y','z'}.issubset(fields):return
   names=('x','y','z','intensity') if 'intensity' in fields else ('x','y','z')
   arr=np.asarray(read_points_numpy(msg,field_names=names,skip_nans=True),dtype=np.float32).reshape(-1,len(names))
   arr=arr[np.isfinite(arr).all(axis=1)]
   if not len(arr):return
   if len(names)==3:arr=np.column_stack((arr,np.zeros(len(arr),dtype=np.float32)))
   self.frame_id=msg.header.frame_id
   self.last_input=now
   try:q.put_nowait(arr.copy());sampling['queued']+=1;self.frames+=1
   except queue.Full:sampling['queue_full']+=1
 node=GeometryNode()
 if not args.status_file and os.environ.get('RECONSTRUCTION','0')!='1':
  from std_msgs.msg import String
  status_pub=node.create_publisher(String,'/lidar_recorder/status',2)
  node.create_timer(.5,lambda:status_pub.publish(String(data=json.dumps({'state':'idle','frames':node.frames,'points':0,'source':'/cloud_registered','use_odom_pose':False,'voxel_size':VOXEL,'msg':'Point-LIO 5cm几何保存','degraded':False}))))
 start=None;deadline=time.monotonic()+25;failure=None;last_report=0
 try:
  while not stop[0]:
   rclpy.spin_once(node,timeout_sec=.01)
   if not process.is_alive():raise RuntimeError('Geometry writer exited')
   if node.frames>0 and start is None:start=time.monotonic();print('GEOMETRY_SESSION',str(root),flush=True)
   if start is None and time.monotonic()>deadline:raise RuntimeError('No valid Point-LIO cloud')
   if time.monotonic()-last_report>=1:
    last_report=time.monotonic()
    try:progress=json.loads((root/'writer.json').read_text(encoding='utf-8'))
    except (OSError,ValueError):progress={}
    report('recording' if start else 'starting',frames=node.frames,points=progress.get('points',0),elapsed_s=time.monotonic()-start if start else 0)
   if start and args.seconds>0 and time.monotonic()-start>=args.seconds:break
 except Exception as exc:failure=str(exc)
 finally:
  report('saving')
  if process.is_alive():
   try:q.put(None,timeout=10);process.join(timeout=20)
   except queue.Full:failure='Geometry writer queue did not drain'
  if process.is_alive():process.terminate();process.join();failure='Geometry writer did not drain'
  elapsed=time.monotonic()-start if start else 0;frames=node.frames;node.destroy_node()
  if rclpy.ok():rclpy.shutdown()
 path=base/(root.name+'.pcd');n=export_geometry(root,path)
 result={'state':'failed' if failure else ('saved' if n else 'empty'),'policy':'geometry_only','voxel_size':VOXEL,'points':n,'frames':frames,'elapsed_s':elapsed,'pcd_path':str(path) if n else '', 'colored_points':0,'sampling_hz_max':5,'skipped_sampling_frames':sampling['skipped'],'dropped_backpressure_frames':sampling['queue_full'],'queued_frames':sampling['queued'],'rss_peak_mb':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024}
 if failure:result['error']=failure
 report(result.pop('state'),**result)
 result['state']='failed' if failure else ('saved' if n else 'empty')
 path.with_suffix('.json').write_text(json.dumps(result,indent=2));print('GEOMETRY_RESULT',json.dumps(result),flush=True)
 if failure:raise RuntimeError(failure)
if __name__=='__main__':
 try:main()
 except Exception as exc:
  import sys
  if '--status-file' in sys.argv:
   from slam_recording_status import atomic_status
   target=sys.argv[sys.argv.index('--status-file')+1]
   atomic_status(target,{'state':'failed','error':str(exc)})
  raise
