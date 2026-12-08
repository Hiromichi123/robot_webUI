#!/usr/bin/python3
"""Fixed-purpose systemd controller for JT16 SLAM; raw lidar is independent."""
import argparse,fcntl,json,os,socket,subprocess,time
from pathlib import Path
HOME=Path('/home/jinjiao')
SLAM='jxg-jt16-slam.service';NAV='jxg-jt16-navigation.service';STACK='jxg-jt16-stack.service'
p=argparse.ArgumentParser();p.add_argument('action',choices=['status','start','stop','restart','apply-navigation']);args=p.parse_args()
def show(unit):
 r=subprocess.run(['systemctl','show',unit,'-p','ActiveState','-p','SubState','-p','MainPID','-p','ActiveEnterTimestamp','-p','Result'],capture_output=True,text=True,timeout=3)
 return dict(line.split('=',1) for line in r.stdout.splitlines() if '=' in line)
def status():
 info=show(SLAM);running=info.get('ActiveState') in ('active','activating');stopping=info.get('ActiveState')=='deactivating';pid=int(info.get('MainPID','0'))
 try:health=json.loads((HOME/'.local/state/jt16-slam-health.json').read_text())
 except (OSError,ValueError):health={}
 ready=bool(running and health.get('slam_pid')==pid and time.time()-health.get('updated_at',0)<3 and health.get('fresh'))
 try:
  with socket.create_connection(('127.0.0.1',9090),timeout=.2):ros_ready=True
 except OSError:ros_ready=False
 return {'ok':True,'ros_ready':ros_ready,'slam':{'running':running,'ready':ready,'source':'systemd','managed':True,'pid':pid or None,'started_at':info.get('ActiveEnterTimestamp',''),'stopping':stopping,'phase':'stopping' if stopping else 'ready' if ready else 'starting' if running else 'stopped','error':'','log_size':0,'reconstruction':False,'slam_mapping':False,'label':'JT16 · Point-LIO'}}
if args.action=='status':print(json.dumps(status()));raise SystemExit(0)
if os.geteuid()!=0:raise SystemExit('root required')
lock=open('/run/lock/jxg-slam-control.lock','w');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
if args.action in ('stop','restart'):
 try:
  meta=json.loads((HOME/'.local/state/jxg-slam-record/session.json').read_text());record=json.loads(Path(meta['status_path']).read_text())
  if record.get('state') in ('starting','recording','saving'):
   os.kill(int(record.get('pid',0)),0)
   raise RuntimeError('Finish and save map recording before stopping SLAM')
 except (OSError,ValueError,KeyError):pass
stop_code="""
import rclpy,time,json
from std_msgs.msg import String
rclpy.init();n=rclpy.create_node('stop_before_slam_control');a=n.create_publisher(String,'/tracked_base/mission_cmd',1);b=n.create_publisher(String,'/tracked_base/command',1)
end=time.monotonic()+1
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
a.publish(String(data='abort'));b.publish(String(data=json.dumps({'cmd':'disable','seq':time.time_ns()//1000})))
rclpy.spin_once(n,timeout_sec=.3);n.destroy_node();rclpy.shutdown()
"""
if args.action=='start' and status()['slam']['running']:
 print(json.dumps(status()));raise SystemExit(0)
env={'HOME':str(HOME),'PATH':'/usr/sbin:/usr/bin:/sbin:/bin','FASTDDS_BUILTIN_TRANSPORTS':'UDPv4'}
subprocess.run(['/bin/bash','-c','source /opt/ros/jazzy/setup.bash; exec /usr/bin/python3 -c "$1"','slam-control',stop_code],env=env,check=True,timeout=10)
def systemctl(*a):subprocess.run(['/usr/bin/systemctl',*a],check=True,timeout=20)
if args.action=='apply-navigation':
 if show(STACK).get('ActiveState')!='active':raise RuntimeError('Start the JT16 stack before applying navigation tuning')
 systemctl('restart',NAV)
elif args.action=='stop':systemctl('stop',SLAM)
else:
 if show(STACK).get('ActiveState')!='active':systemctl('start',STACK)
 systemctl('stop',NAV)
 systemctl('restart' if args.action=='restart' else 'start',SLAM)
 systemctl('start',NAV)
print(json.dumps(status()))
