"""Publish exactly one due mission after online/idle checks. No controller startup."""
import sys,json,time
from pathlib import Path

def record_is_current(state, record):
 """Fail closed on stale revision, removed slot, or missing durable claim."""
 try:
  current=state['schedules'][record['name']]
  slot=record['slot'];day=slot['last_day'];clock=slot['time']
  live=next(s for s in current['slots'] if s['time']==clock)
  claim=state['ledger'][current['id']][day][clock]
  return (current.get('enabled') is True
          and current['id']==record['id']
          and current['revision']==record['revision']
          and clock in current['times']
          and live['first_day']<=day
          and live.get('last_day')==day
          and live.get('last_status')=='dispatching'
          and claim.get('last_status')=='dispatching'
          and not state.get('published_minutes',{}).get(day+'T'+clock))
 except (KeyError, TypeError, StopIteration):
  return False

def main():
 import rclpy
 from rclpy.node import Node
 from rclpy.qos import qos_profile_sensor_data
 from rclpy.duration import Duration
 from std_msgs.msg import String
 request=json.loads(sys.stdin.read());record=request['record'];status={};last_seen=0
 rclpy.init(args=['--ros-args','--log-level','error']);n=Node('daily_mission_publisher')
 def receive(msg):
  nonlocal status,last_seen
  try:status=json.loads(msg.data);last_seen=time.monotonic()
  except (ValueError,TypeError):pass
 n.create_subscription(String,'/dog/mission_status',receive,qos_profile_sensor_data);pub=n.create_publisher(String,'/dog/mission',10)
 end=time.monotonic()+8
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.1)
  if status and pub.get_subscription_count():break
 result={'status':'skipped_offline','detail':'任务端离线或状态消息不可用；当天不补发'}
 if status and time.monotonic()-last_seen<3 and any(i.node_name in ('dog_node','dog_mission_node') for i in n.get_subscriptions_info_by_topic('/dog/mission')):
  if status.get('phase') in ['running','waiting_confirm']:result={'status':'skipped_busy','detail':'任务正在执行或等待确认；当天不重复发布'}
  elif status.get('phase') in ['idle','done','failed','aborted','rejected']:
   try:current=json.loads(Path(request['state_file']).read_text(encoding='utf-8'))
   except (OSError,ValueError):current={}
   if record_is_current(current,record):
    pub.publish(String(data=json.dumps(record['mission'],ensure_ascii=False,allow_nan=False)));pub.wait_for_all_acked(Duration(seconds=1));rclpy.spin_once(n,timeout_sec=.1)
    result={'status':'published','detail':'已发布到/dog/mission，按任务原有确认方式执行'}
   else:result={'status':'cancelled','detail':'计划已取消或修改，未发布'}
  else:result={'status':'skipped_unknown','detail':'任务状态未知，未发布'}
 n.destroy_node();rclpy.shutdown();print(json.dumps(result,ensure_ascii=False))
if __name__=='__main__':main()
