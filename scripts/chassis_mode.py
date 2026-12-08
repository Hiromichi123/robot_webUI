#!/usr/bin/python3
"""Privileged fixed-purpose input selector; installed root-owned outside the repo."""
import argparse,fcntl,json,os,re,subprocess,tempfile
from pathlib import Path
CONFIG=Path('/home/jinjiao/ros2_ws/install/share/tracked_base_bridge/config/tracked_base.yaml')
p=argparse.ArgumentParser();p.add_argument('mode',choices=['manual','navigation']);args=p.parse_args()
if os.geteuid()!=0:raise SystemExit('root required')
lock=open('/run/lock/jxg-chassis-mode.lock','w')
fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
text=CONFIG.read_text();assert len(re.findall(r'^    input_source:.*$',text,re.M))==1
stop_code="""
import rclpy,time,json
from std_msgs.msg import String
rclpy.init();n=rclpy.create_node('chassis_mode_stop')
a=n.create_publisher(String,'/tracked_base/mission_cmd',1)
b=n.create_publisher(String,'/tracked_base/command',1)
end=time.monotonic()+1
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
a.publish(String(data='abort'))
b.publish(String(data=json.dumps({'cmd':'disable','seq':time.time_ns()//1000})))
rclpy.spin_once(n,timeout_sec=.3);n.destroy_node();rclpy.shutdown()
"""
env={'HOME':'/home/jinjiao','PATH':'/usr/sbin:/usr/bin:/sbin:/bin','FASTDDS_BUILTIN_TRANSPORTS':'UDPv4'}
def ros(code,extra=()):
 return subprocess.check_output(['/bin/bash','-c','source /opt/ros/jazzy/setup.bash; exec /usr/bin/python3 -c "$1" "${@:2}"','chassis-mode',code,*extra],env=env,text=True,timeout=12)
ros(stop_code)
updated=re.sub(r'^    input_source:.*$', '    input_source: '+args.mode,text,flags=re.M)
st=CONFIG.stat();fd,tmp=tempfile.mkstemp(prefix='.chassis-mode-',dir=CONFIG.parent)
try:
 with os.fdopen(fd,'w') as f:f.write(updated);f.flush();os.fsync(f.fileno())
 os.chmod(tmp,st.st_mode&0o777);os.chown(tmp,st.st_uid,st.st_gid);os.replace(tmp,CONFIG)
finally:
 if os.path.exists(tmp):os.unlink(tmp)
subprocess.run(['/usr/bin/systemctl','restart','jxg-tracked-drive.service'],check=True,timeout=10)
verify="""
import rclpy,json,time,sys
from std_msgs.msg import String
rclpy.init();n=rclpy.create_node('chassis_mode_verify');seen=[]
s=n.create_subscription(String,'/tracked_base/heartbeat',lambda m:seen.append(json.loads(m.data)),1)
end=time.monotonic()+7
while not seen and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
assert seen,'driver heartbeat missing'
d=seen[-1];expected='/tracked_base/autonomy_cmd_vel' if sys.argv[1]=='navigation' else '/tracked_base/rc_cmd_vel'
assert d['velocity_topic']==expected and d['state']=='DISARMED' and d['commanded_pulse_us']==[1500,1500],d
print(json.dumps({'ok':True,'mode':sys.argv[1],'state':d['state'],'velocity_topic':d['velocity_topic']}))
n.destroy_node();rclpy.shutdown()
"""
print(ros(verify,(args.mode,)).strip())
