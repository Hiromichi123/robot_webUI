"""Raw density, local-only streaming recorder. SIGINT or --seconds finishes safely."""
from pathlib import Path
import argparse,datetime,json,time,resource,multiprocessing,os,shutil,queue
import numpy as np
from chunk_store import init_store,write_chunk,history_worker,disk_worker,export_session,CHUNK_POINTS

def main():
 import rclpy,signal
 from rclpy.signals import SignalHandlerOptions
 from std_msgs.msg import String
 from sensor_msgs.msg import PointCloud2
 from raw_adapter import DenseWorld
 args=argparse.ArgumentParser();args.add_argument('--seconds',type=float,default=0);args.add_argument('--export',action='store_true');args.add_argument('--web-preview',action='store_true');opt=args.parse_args()
 cache=Path.home()/'.cache/pointlio_color';cache.mkdir(parents=True,exist_ok=True)
 root=cache/('color_map_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
 db=init_store(root);db.close();ctx=multiprocessing.get_context('spawn');stop=ctx.Event();worker=ctx.Process(target=history_worker,args=(str(root),stop));worker.start();write_queue=ctx.Queue(maxsize=32);writer=ctx.Process(target=disk_worker,args=(str(root),write_queue));writer.start()
 class Sink:
  def __init__(self,node):self.node=node
  def publish(self,msg):
   n=self.node
   if not n.capture:return
   view=n.push_view()
   arr=np.frombuffer(bytes(msg.data),np.float32).reshape(-1,5).copy()
   try:write_queue.put((arr,view),timeout=.05)
   except queue.Full:raise RuntimeError('Bounded disk queue full; stopping instead of silently losing raw scans')
   n.initial_colored+=int(np.isfinite(arr[:,4]).sum());n.chunks+=(len(arr)+CHUNK_POINTS-1)//CHUNK_POINTS
   n.saved_frames+=1;n.saved_points+=len(arr)
   if n.preview_pub is not None and time.monotonic()-n.last_preview>=.5 and n.preview_pub.get_subscription_count():
    n.preview_pub.publish(msg);n.last_preview=time.monotonic()
 class Recorder(DenseWorld):
  def __init__(self):
   self.capture=False;self.saved_frames=self.saved_points=self.chunks=self.initial_colored=0;self.write_max=self.write_ms=0;self.last_view=0;self.jpeg=None;self.jpeg_stamp=0
   super().__init__(voxel_m=0,image_side=0,process_period=.02,local_only=True);self.pub=Sink(self)
   self.preview_pub=self.create_publisher(PointCloud2,'/lidar_recorder/frame',1) if opt.web_preview else None
   self.preview_status=self.create_publisher(String,'/lidar_recorder/status',2) if opt.web_preview else None
   self.last_preview=0;self.started_capture=None;self.create_timer(.5,self.web_status)
  def web_status(self):
   if self.preview_status is None:return
   elapsed=time.monotonic()-self.started_capture if self.started_capture else 0
   self.preview_status.publish(String(data=json.dumps({'state':'recording' if self.capture else 'idle','frames':self.saved_frames,'points':self.saved_points,'elapsed_s':elapsed,'rate_hz':self.saved_frames/elapsed if elapsed else 0,'mbps':self.saved_points*20/elapsed/1e6 if elapsed else 0,'source':'/cloud_registered_body','use_odom_pose':True,'voxel_size':0,'session_path':str(root),'out_path':'','msg':'板上彩色重建与分块保存','degraded':False})))
  def receive_image(self,msg):
   previous=self.image_stamp;super().receive_image(msg)
   if self.image_stamp!=previous:self.jpeg=bytes(msg.data);self.jpeg_stamp=self.image_stamp
  def push_view(self):
   if self.jpeg is None or self.info is None or self.jpeg_stamp==self.last_view:return
   pose=self.poses.interpolate(self.jpeg_stamp)
   if pose is None or pose[2]>.12:return
   rot,pos,_=pose;R=self.rci@rot.T;t=self.pci-R@pos;k,iw,ih=self.info;hh,ww=self.image.shape[:2];k=k*np.array([ww/iw,hh/ih,ww/iw,hh/ih])
   self.last_view=self.jpeg_stamp
   return (self.jpeg_stamp,self.jpeg,R,t,k)
 stop_requested=[False]
 def request_stop(signum,frame):stop_requested[0]=True
 rclpy.init(args=['--ros-args','--log-level','error'],signal_handler_options=SignalHandlerOptions.NO)
 signal.signal(signal.SIGINT,request_stop);signal.signal(signal.SIGTERM,request_stop)
 node=Recorder();started=None;state='warming';last_report=0;failure=None;warm_deadline=time.monotonic()+25
 try:
  while not stop_requested[0]:
   rclpy.spin_once(node,timeout_sec=.005);now=time.monotonic()
   if not worker.is_alive():raise RuntimeError('Historical coloring worker failed; raw chunks retained')
   if not writer.is_alive():raise RuntimeError('Disk writer failed; completed raw chunks retained')
   if started is None:
    if node.frames>=3 and node.image is not None and node.info is not None:
     node.capture=True;started=now;node.started_capture=now;state='recording';print('SESSION',str(root),flush=True)
    elif now>warm_deadline:raise RuntimeError('No valid cloud/image/pose input')
   elif opt.seconds>0 and now-started>=opt.seconds:break
   if now-last_report>2 and started is not None:
    if shutil.disk_usage(root).free<1024**3:raise RuntimeError('Less than 1GB disk free; raw chunks retained')
    stats={'state':state,'elapsed_s':now-started,'frames':node.saved_frames,'points':node.saved_points,'chunks':node.chunks,'rss_peak_mb':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,'write_max_ms':node.write_max,'voxel_m':0,'web_stream':bool(opt.web_preview)}
    temp=root/'status.json.part';temp.write_text(json.dumps(stats));temp.replace(root/'status.json');print(json.dumps(stats),flush=True);last_report=now
 except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
 except Exception as exc:failure=str(exc);state='failed'
 finally:
  node.capture=False;elapsed=time.monotonic()-started if started else 0
  if writer.is_alive():write_queue.put(None,timeout=10);writer.join(timeout=15)
  if writer.is_alive():writer.terminate();writer.join();state='worker_timeout'
  stop.set();worker.join(timeout=10)
  if worker.is_alive():worker.terminate();worker.join();state='worker_timeout'
  node.destroy_node()
  if rclpy.ok():rclpy.shutdown()
 result={'state':'failed' if failure else ('saved' if state!='worker_timeout' else state),'capture_seconds':elapsed,'frames':node.saved_frames,'points':node.saved_points,'hz':node.saved_frames/elapsed if elapsed else 0,'chunks':node.chunks,'initial_colored_points':node.initial_colored,'write_ms_total':node.write_ms,'write_max_ms':node.write_max,'rss_peak_mb':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,'output_voxel_m':0,'web_stream':bool(opt.web_preview),'session_path':str(root),'history_batch_points':CHUNK_POINTS,'post_capture_history_sweep':False,'received_clouds':node.received_clouds,'replaced_pending':node.replaced_pending,'adapter_dropped':node.dropped,'disk_queue_frames':32,'camera_cache_frames':1}
 writer_stats=root/'writer_status.json'
 if writer_stats.exists():
  result['writer']=json.loads(writer_stats.read_text());result['write_max_ms']=result['writer']['write_max_ms'];result['write_ms_total']=result['writer']['write_ms_total']
 if failure:result['error']=failure
 if opt.export:result.update(export_session(root,Path.home()/'lidar_maps'))
 hist=root/'history_status.json'
 if hist.exists():result['history']=json.loads(hist.read_text())
 (root/'result.json').write_text(json.dumps(result,indent=2))
 if opt.export:
  if not result.get('pcd_path') and result['state']=='saved':result['state']='empty'
  if result.get('pcd_path'):Path(result['pcd_path']).with_suffix('.json').write_text(json.dumps(result,indent=2))
  if result['state'] in ['saved','empty']:shutil.rmtree(root)
 print('RESULT',json.dumps(result),flush=True)
 if failure:raise RuntimeError(failure)
 if result['state']=='saved':assert node.saved_frames>0 and result.get('colored_points',1)>0
if __name__=='__main__':main()
