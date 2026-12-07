"""Bounded disk-backed point chunks and fair, view-filtered historical RGB updates."""
from pathlib import Path
import json,os,sqlite3,time
import numpy as np

CHUNK_POINTS=25000

def connect(root):
 db=sqlite3.connect(str(Path(root)/'index.sqlite'),timeout=5)
 db.execute('PRAGMA journal_mode=WAL');db.execute('PRAGMA synchronous=NORMAL');db.execute('PRAGMA busy_timeout=5000')
 return db

def init_store(root):
 root=Path(root);root.mkdir(parents=True,exist_ok=False);(root/'chunks').mkdir();(root/'images').mkdir()
 db=connect(root)
 db.execute('CREATE TABLE chunks(id INTEGER PRIMARY KEY,file TEXT,n INTEGER,offset INTEGER,minx REAL,maxx REAL,miny REAL,maxy REAL,minz REAL,maxz REAL,colored INTEGER,last_view INTEGER DEFAULT 0)')
 db.execute('CREATE INDEX pending_view ON chunks(last_view,id)')
 db.execute('CREATE TABLE views(stamp INTEGER PRIMARY KEY,image TEXT,R TEXT,t TEXT,k TEXT)');db.commit();return db

def write_chunk(root,db,arr,sync=True):
 assert len(arr)<=CHUNK_POINTS and arr.shape[1]==5 and np.isfinite(arr[:,:3]).all()
 name='chunks/'+str(time.time_ns())+'.pcd';path=Path(root)/name
 header=('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity rgb\nSIZE 4 4 4 4 4\nTYPE F F F F F\nCOUNT 1 1 1 1 1\nWIDTH '+str(len(arr))+'\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS '+str(len(arr))+'\nDATA binary\n').encode('ascii')
 start=time.monotonic();temp=Path(str(path)+'.part')
 with temp.open('wb') as f:
  f.write(header);f.write(arr.tobytes());f.flush()
  if sync:os.fsync(f.fileno())
 temp.replace(path)
 low=arr[:,:3].min(axis=0);high=arr[:,:3].max(axis=0);colored=int(np.isfinite(arr[:,4]).sum())
 db.execute('INSERT INTO chunks(file,n,offset,minx,maxx,miny,maxy,minz,maxz,colored) VALUES(?,?,?,?,?,?,?,?,?,?)',(name,len(arr),len(header),float(low[0]),float(high[0]),float(low[1]),float(high[1]),float(low[2]),float(high[2]),colored));db.commit()
 return (time.monotonic()-start)*1000,colored

def history_worker(root,stop):
 import cv2,resource,signal
 signal.signal(signal.SIGINT,signal.SIG_IGN)
 from lidar_recorder.color_projection import visible_projection
 cv2.setNumThreads(1);db=connect(root);stamp=-1;image=None;processed=filled=cycles=0;max_ms=0;started=time.monotonic();last_report=0
 try:
  while not stop.is_set():
   now=time.monotonic();view=db.execute('SELECT stamp,image,R,t,k FROM views ORDER BY stamp DESC LIMIT 1').fetchone()
   if view is None:stop.wait(.05);continue
   if view[0]!=stamp:
    stamp,name,rs,ts,ks=view;image=cv2.imread(str(Path(root)/name));R=np.array(json.loads(rs));t=np.array(json.loads(ts));k=np.array(json.loads(ks))
    if image is None:raise RuntimeError('Saved camera image cannot be read')
    center=-R.T@t
   # Bounding-box range preselection; rows are read one at a time, never the full history.
   row=db.execute('SELECT id,file,n,offset,colored FROM chunks WHERE colored<n AND last_view<? AND maxx>=? AND minx<=? AND maxy>=? AND miny<=? AND maxz>=? AND minz<=? ORDER BY last_view,id LIMIT 1',(stamp,center[0]-10,center[0]+10,center[1]-10,center[1]+10,center[2]-10,center[2]+10)).fetchone()
   if row:
    tick=time.monotonic();ident,name,count,offset,previous=row
    mmap=np.memmap(Path(root)/name,dtype=np.float32,mode='r',offset=offset,shape=(count,5))
    overlay=Path(root)/(name+'.rgb');colors=np.fromfile(overlay,np.float32) if overlay.exists() else np.array(mmap[:,4])
    assert len(colors)==count
    target=np.flatnonzero(~np.isfinite(colors))
    ids,u,v,_=visible_projection(mmap[target,:3],R,t,k,image.shape,occlusion_enabled=False,min_depth=.05)
    at=target[ids];bgr=image[v,u].astype(np.uint32)
    colors[at]=((bgr[:,2]<<16)|(bgr[:,1]<<8)|bgr[:,0]).view(np.float32)
    if len(at):
     temp=Path(str(overlay)+'.part');temp.write_bytes(colors.tobytes());temp.replace(overlay)
    del mmap
    db.execute('UPDATE chunks SET colored=?,last_view=? WHERE id=?',(previous+len(at),stamp,ident));db.commit()
    processed+=count;filled+=len(at);cycles+=1;max_ms=max(max_ms,(time.monotonic()-tick)*1000)
   if now-last_report>=2:
    result={'processed_points':processed,'filled_points':filled,'batches':cycles,'max_batch_ms':round(max_ms,2),'rss_peak_mb':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,'seconds':now-started,'batch_point_limit':CHUNK_POINTS}
    temp=Path(root)/'history_status.json.part';temp.write_text(json.dumps(result));temp.replace(Path(root)/'history_status.json');last_report=now
   stop.wait(max(.001,.05-(time.monotonic()-now)))
 finally:db.close()

def export_session(root, output_dir=None):
 """Export one RGB-only PCD. Uncolored cache never becomes a saved map."""
 root=Path(root);db=connect(root);n,c=db.execute('SELECT COALESCE(SUM(n),0),COALESCE(SUM(colored),0) FROM chunks').fetchone()
 if c==0:
  db.close();return {'points':0,'colored_points':0,'input_points':n,'excluded_uncolored_points':n,'pcd_path':'','colored_pcd_path':'','policy':'colored_only'}
 output_dir=Path(output_dir) if output_dir else root.parent;output_dir.mkdir(exist_ok=True,parents=True)
 path=output_dir/(root.name+'.pcd');temp=Path(str(path)+'.part')
 header=('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity rgb\nSIZE 4 4 4 4 4\nTYPE F F F F F\nCOUNT 1 1 1 1 1\nWIDTH '+str(c)+'\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS '+str(c)+'\nDATA binary\n').encode('ascii');written=0
 with temp.open('wb') as f:
  f.write(header)
  for name,size,offset in db.execute('SELECT file,n,offset FROM chunks ORDER BY id'):
   mapped=np.memmap(root/name,dtype=np.float32,mode='r',offset=offset,shape=(size,5));arr=np.array(mapped);del mapped
   overlay=root/(name+'.rgb')
   if overlay.exists():arr[:,4]=np.fromfile(overlay,np.float32)
   data=arr[np.isfinite(arr[:,4])];assert np.isfinite(data[:,:3]).all()
   f.write(data.tobytes());written+=len(data)
  f.flush();os.fsync(f.fileno())
 assert written==c and temp.stat().st_size==len(header)+c*20;temp.replace(path);db.close()
 return {'points':c,'colored_points':c,'input_points':n,'excluded_uncolored_points':n-c,'pcd_path':str(path),'colored_pcd_path':str(path),'policy':'colored_only'}


def disk_worker(root,queue):
 import signal,resource
 signal.signal(signal.SIGINT,signal.SIG_IGN)
 db=connect(root);total=chunks=colored=0;max_ms=duration_ms=0;pending_sync=[];last_sync=time.monotonic()
 def sync_pending():
  for path in pending_sync:
   with path.open('rb') as f:os.fsync(f.fileno())
  pending_sync.clear()
 try:
  while True:
   item=queue.get()
   if item is None:break
   arr,view=item
   if view is not None:
    stamp,jpeg,R,t,k=view;name='images/'+str(stamp)+'.jpg';temp=Path(root)/(name+'.part');temp.write_bytes(jpeg);temp.replace(Path(root)/name)
    db.execute('INSERT OR IGNORE INTO views VALUES(?,?,?,?,?)',(stamp,name,json.dumps(R.tolist()),json.dumps(t.tolist()),json.dumps(k.tolist())));db.commit()
   for lo in range(0,len(arr),CHUNK_POINTS):
    ms,c=write_chunk(root,db,arr[lo:lo+CHUNK_POINTS],sync=False);pending_sync.append(Path(root)/db.execute('SELECT file FROM chunks ORDER BY id DESC LIMIT 1').fetchone()[0]);total+=len(arr[lo:lo+CHUNK_POINTS]);chunks+=1;colored+=c;max_ms=max(max_ms,ms);duration_ms+=ms
   if time.monotonic()-last_sync>=1:sync_pending();last_sync=time.monotonic()
   stats={'points':total,'chunks':chunks,'initial_colored':colored,'write_max_ms':max_ms,'write_ms_total':duration_ms,'rss_peak_mb':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024}
   temp=Path(root)/'writer_status.json.part';temp.write_text(json.dumps(stats));temp.replace(Path(root)/'writer_status.json')
 finally:sync_pending();db.close()

