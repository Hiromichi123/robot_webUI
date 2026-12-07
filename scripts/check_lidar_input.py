from pathlib import Path
import json,subprocess,time,sys
h=Path.home();cfg=json.loads((h/'ros2_ws/config/MID360_config.json').read_text());carrier=Path('/sys/class/net/end1/carrier')
if not carrier.exists() or carrier.read_text().strip()!='1':
 print('启动失败：雷达网口 end1 无物理链路（NO-CARRIER）。请检查雷达供电与网线。未启动 SLAM 或保存进程。',flush=True);sys.exit(2)
required={v for k,v in cfg['MID360']['host_net_info'].items() if k.endswith('_ip') and v};addresses=set()
for _ in range(10):
 info=json.loads(subprocess.check_output(['ip','-j','addr','show'],text=True))
 addresses={a['local'] for iface in info for a in iface.get('addr_info',[]) if a.get('family')=='inet'}
 if required<=addresses:break
 time.sleep(.5)
if not required<=addresses:
 print('启动失败：雷达驱动绑定地址未配置：'+', '.join(sorted(required-addresses))+'。请恢复 end1 的静态地址；不是点云保存错误。',flush=True);sys.exit(2)
print('雷达输入前置检查通过：end1 链路已连接，驱动绑定地址存在。',flush=True)
