#!/usr/bin/python3
"""Bounded, read-only trace of navigation commands and stop reasons."""
import json,time
from pathlib import Path
import rclpy
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from ros2_tools.msg import LidarPose
rclpy.init();node=rclpy.create_node('jxg_navigation_trace');state={};subs=[]
path=Path.home()/'.local/state/jxg-navigation/trace.jsonl';path.parent.mkdir(parents=True,exist_ok=True)
def receive(key,msg):
 if key=='command':data={'vx':msg.linear.x,'wz':msg.angular.z}
 elif key=='pose':data={'x':msg.x,'y':msg.y,'yaw':msg.yaw}
 else:
  raw=json.loads(msg.data)
  fields={'mission':['name','index','phase','navigation_state','msg','elapsed_s'],
          'driver':['state','reason','commanded_pulse_us'],
          'map':['reason','valid','observation_age_s','sequence']}
  data={k:raw.get(k) for k in fields[key]}
 state[key]={'at':time.time(),**data}
for key,topic,typ in [('mission','/tracked_base/mission_status',String),('driver','/tracked_base/heartbeat',String),('map','/local_safety/status',String),('command','/tracked_base/autonomy_cmd_vel',Twist),('pose','/lidar_data',LidarPose)]:
 subs.append(node.create_subscription(typ,topic,lambda m,k=key:receive(k,m),10))
last=[None]
def write():
 m=state.get('mission',{});active=m.get('phase') in ('running','waiting_confirm')
 key=(m.get('phase'),m.get('index'),m.get('msg'),state.get('driver',{}).get('state'))
 if not active and key==last[0]:return
 last[0]=key
 if path.exists() and path.stat().st_size>2_000_000:path.replace(path.with_suffix('.previous.jsonl'))
 with path.open('a') as f:f.write(json.dumps({'time':time.time(),**state},ensure_ascii=False)+'\n')
node.create_timer(.1,write)
try:rclpy.spin(node)
except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
finally:node.destroy_node();rclpy.try_shutdown()
