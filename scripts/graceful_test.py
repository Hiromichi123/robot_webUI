from pathlib import Path
import subprocess,time,signal,json
h=Path.home();before={p.name for p in (h/'lidar_maps').glob('chunked_*') if p.is_dir()};log=h/'logs/chunked_graceful_test.log'
with log.open('w') as output:
 p=subprocess.Popen(['bash',str(h/'pointlio_local_run.sh'),'--export'],stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
 root=None;deadline=time.monotonic()+75
 while time.monotonic()<deadline:
  if p.poll() is not None:break
  for d in (h/'lidar_maps').glob('chunked_*'):
   if d.is_dir() and d.name not in before and (d/'status.json').exists():root=d
  if root:
   state=json.loads((root/'status.json').read_text())
   if state.get('elapsed_s',0)>=30:p.send_signal(signal.SIGINT);break
  time.sleep(.5)
 try:p.wait(timeout=25)
 except subprocess.TimeoutExpired:p.send_signal(signal.SIGTERM);raise
print(log.read_text(),flush=True)
assert root and (root/'result.json').exists(),'Graceful stop did not save result'
r=json.loads((root/'result.json').read_text());assert r['state']=='saved' and r['capture_seconds']>=30 and r['points']>3000000
assert r['writer']['points']==r['points'] and r['rss_peak_mb']<250 and r['writer']['rss_peak_mb']<200
assert Path(r['pcd_path']).is_file() and Path(r['colored_pcd_path']).is_file()
print('GRACEFUL_ACCEPTANCE',json.dumps(r),flush=True)
