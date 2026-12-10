"""JT16 navigation tuning contract, loaded by both Web and ROS launch."""
import copy, hashlib, json, math, os, subprocess, time
from pathlib import Path
import importlib.util
spec=importlib.util.spec_from_file_location('legacy_safety_utils',Path.home()/'ros2_ws/install/share/core_2026/safety_config.py')
utils=importlib.util.module_from_spec(spec);spec.loader.exec_module(utils)
strict_json=utils.strict_json
ConflictError=utils.ConflictError
SCHEMA_VERSION=3
POLICY={'sensor_source':'lidar','calibration_required':False}
FIELDS=[]
def field(group,name,label,unit,value,lo,hi,step,description,kind='number'):
 FIELDS.append(dict(group=group,name=name,label=label,unit=unit,default=value,min=lo,max=hi,step=step,description=description,type=kind,advanced=False))
field('control','max_vx','导航最大线速度','m/s',0.5,0.01,0.7,0.01,'任务与预览速度上限；PWM归一化和最低有效幅度保持独立。')
field('control','max_wz','导航最大角速度','rad/s',0.4,0.01,1.0,0.01,'任务与预览转向速度上限。')
field('control','turn_in_place_angle_deg','原地转向角度门槛','°',90.0,1.0,90.0,1.0,'目标方向偏差超过此值时停止前进，先原地转向。')
field('control','unknown_is_free','未知格按自由空间处理','',True,0,1,1,'开启后未观测或障碍证据过期的格子可通行；已观测障碍仍阻挡。','boolean')
field('control','map_timeout_s','地图与定位超时','s',2.0,0.1,3.0,0.01,'超过此年龄立即输出零速度并等待新数据。')
field('control','map_wait_s','连续过期等待时间','s',25.0,0.2,35.0,0.1,'停车等待更新的最长时间，超时结束任务。')
field('control','clearance_wait_s','近场阻挡等待时间','s',5.0,0.2,30.0,0.1,'最终姿态等直接阻挡的等待时间；绕行恢复引擎另有内置预算。')
field('control','footprint_front','车体中心至前端','m',0.5,0.01,3.0,0.01,'用于碰撞与制停检查的前向尺寸。')
field('control','footprint_rear','车体中心至后端','m',0.5,0.01,3.0,0.01,'用于碰撞与制停检查的后向尺寸。')
field('control','half_width','车体半宽','m',0.5,0.01,2.0,0.01,'当前1米宽车体对应0.5米。')
field('control','margin','期望保护间距','m',0.15,0.0,1.0,0.01,'车身外总间距；关闭软缓冲时整个间距均按硬边界处理。')
field('control','soft_buffer_enabled','启用软缓冲','',False,0,1,1,'开启后可低速消耗硬保护之外的缓冲区。','boolean')
field('control','hard_margin','硬保护距离','m',0.05,0.0,0.2,0.01,'软缓冲开启时使用；不得大于期望保护间距。')
field('control','buffer_max_vx','软缓冲线速度上限','m/s',0.3,0.01,0.5,0.01,'消耗软缓冲时的最大线速度，同时受导航上限限制。')
field('control','buffer_max_wz','软缓冲角速度上限','rad/s',0.45,0.01,1.0,0.01,'消耗软缓冲时的最大角速度，同时受导航上限限制。')
field('control','reaction_s','反应时间','s',0.35,0.01,3.0,0.01,'制停预测中计入的反应延迟。')
field('control','decel','制动减速度','m/s²',0.3,0.01,5.0,0.01,'制停预测参数，需按实际制动能力调整。')
field('control','angular_decel','角制动减速度','rad/s²',0.5,0.01,10.0,0.01,'转向制停预测参数。')
field('control','rollout_s','轨迹预测时长','s',1.0,0.1,3.0,0.1,'候选运动轨迹向前模拟的时长。')
field('control','max_lateral_shift','目标最大侧向修正','m',1.5,0.0,3.0,0.05,'允许规划器调整局部目标的侧向距离。')
field('control','max_longitudinal_loss','目标最大纵向退让','m',0.2,0.0,1.0,0.01,'允许规划器调整局部目标的纵向退让。')
field('perception','ground_z','车体坐标系地面高度','m',0.0,-2.0,2.0,0.01,'地面相对车体原点的高度，通常为0；障碍高度按车体与雷达安装位置计算，不跟随SLAM垂直漂移。')
field('perception','floor_tolerance','地面高度容差','m',0.035,0.005,0.2,0.005,'地面证据高度范围，必须小于最低障碍高度。')
field('perception','obstacle_min_height','最低障碍高度','m',0.1,0.01,0.5,0.01,'高于地面此值的回波开始作为障碍。')
field('perception','obstacle_max_height','最高障碍高度','m',0.9,0.1,2.0,0.01,'高于地面此值的回波不计入车体高度障碍。')
field('perception','obstacle_ttl_s','障碍证据有效期','s',1.5,0.2,10.0,0.1,'无新回波刷新时，障碍证据到期变为未知；连续回波持续保留。')
field('perception','free_ttl_s','自由空间证据有效期','s',0.8,0.1,10.0,0.05,'射线空闲证据的保留时长。')
field('perception','floor_ttl_s','地面证据有效期','s',1.5,0.1,10.0,0.05,'地面观测证据的保留时长。')
field('perception','clear_frames','清除障碍所需帧数','帧',3,2,20,1,'用连续自由证据清除障碍的帧数。','integer')
field('perception','max_observation_age_s','最大观测年龄','s',0.8,0.05,1.0,0.01,'旧点云拒绝使用；不得超过地图超时。')
field('perception','max_pose_gap_s','位姿插值最大间隔','s',0.28,0.02,0.3,0.01,'点云配准允许的最大相邻位姿间隔。')
field('perception','resolution','栅格分辨率','m',0.1,0.05,0.25,0.01,'局部避障地图每格边长。')
field('perception','width','栅格边长格数','格',120,20,160,1,'地图物理边长=分辨率×格数；感知距离必须落在图内。','integer')
field('perception','max_range_m','障碍感知距离','m',5.0,0.5,5.0,0.1,'障碍证据最大距离。')
field('perception','max_return_range_m','射线回波最大距离','m',10.0,0.5,10.0,0.1,'用于自由空间清除的最远有效回波；不得小于感知距离。')
field('perception','min_range_m','近点过滤半径','m',0.6,0.0,4.0,0.05,'局部避障过滤半径；雷达驱动本身仍过滤0.5米内点。')
field('perception','max_clear_rays_per_cloud','每帧最大清除射线数','条',12000,100,50000,100,'限制射线清除计算量；障碍命中仍全部处理。','integer')
field('perception','self_half_length','自车过滤框半长','m',0.5,0.01,0.8,0.01,'排除车体自身回波，不代表框内为自由空间。')
field('perception','self_half_width','自车过滤框半宽','m',0.5,0.01,0.5,0.01,'排除车体自身回波的左右半宽。')
field('perception','self_min_z','自车过滤最低高度','m',-0.1,-1.0,0.9,0.01,'导航车体坐标内自车过滤框下界。')
field('perception','self_max_z','自车过滤最高高度','m',0.55,-0.9,1.0,0.01,'自车过滤框上界，必须高于下界。')

field('perception','jump_distance_02s_m','0.2秒位移跳变门槛','m',1.,.2,5.,.1,'相邻位姿按实际间隔缩放；超过阈值清图并要求重新初始化导航。')
field('perception','jump_angle_02s_deg','0.2秒姿态跳变门槛','°',90.,10.,180.,1.,'三维旋转变化门槛，按实际位姿间隔缩放。')
field('perception','startup_stable_s','启动位姿稳定等待','s',3.,.5,10.,.1,'连续稳定达到此时长后允许生成有效避障地图。')
# v2.4-R18: 位姿跳变 fault 自愈。仅在位姿回到跳变前位置附近时才会自动恢复；
# 漂到别处判为坐标系位移，保持锁存并要求重新下发任务。hold=0 且 stable=0 关闭自愈。
field('perception','recover_hold_s','跳变自愈最小等待','s',6.,0.,60.,.5,'锁存后至少等待这么久才开始判定；0 表示关闭自愈。')
field('perception','recover_stable_s','跳变自愈稳定时长','s',4.,0.,60.,.5,'位姿连续稳定达到此时长才允许解除锁存。')
field('perception','recover_return_radius_m','跳变自愈回位半径','m',1.,0.,10.,.1,'位姿回到跳变前位置此半径内判为瞬时抖动可就地恢复；超出则判为坐标系位移。')
R18_MIGRATION_FIELDS={'recover_hold_s','recover_stable_s','recover_return_radius_m'}
MIGRATION_FIELDS={'heading_start_deg','heading_stop_deg','heading_gain','heading_angular_accel','goal_position_tolerance_m','goal_yaw_tolerance_deg','recovery_position_tolerance_m','recovery_yaw_tolerance_deg','recovery_rejoin_clear_s'}
field('control','heading_start_deg','开始纠偏角度','°',40.,.5,90.,.5,'偏差小于此值时保持直行；不得超过原地转向门槛。')
field('control','heading_stop_deg','停止纠偏角度','°',20.,0.,89.5,.5,'开始纠偏后回到此角度以内才停止，避免阈值附近反复切换；必须小于开始角度。')
field('control','heading_gain','行驶方向修正增益','1/s',.4,.05,2.,.05,'越小纠偏越柔和；到点后的终点朝向精度不受此容差影响。')
field('control','heading_angular_accel','行驶角速度变化率','rad/s²',.3,.05,2.,.05,'限制正常行驶纠偏的角速度变化；停车与障碍保护不延迟。')
field('control','goal_position_tolerance_m','到达目标位置死区','m',.2,.02,1.,.01,'当前位置与目标的XY平面距离不超过此值即判定位置到达；不检查高度。')
field('control','goal_yaw_tolerance_deg','到达目标朝向死区','°',7.,.5,90.,.5,'仅用于“带航向到点”：位置到达且最终朝向误差不超过此值才完成；普通到点不要求朝向。')
field('control','recovery_position_tolerance_m','绕行路径点位置容差','m',.10,.04,.15,.01,'内部路径点容差上限；精细小步按步长缩小容差，防止整步跳过。独立于任务终点死区。')
field('control','recovery_yaw_tolerance_deg','绕行路径点朝向容差','°',8.,1.,20.,.5,'内部转向点容差上限；精细转角按转角缩小容差，避免跳过必要的脱离动作。')
field('control','recovery_rejoin_clear_s','通路恢复稳定时间','s',.5,.2,2.,.1,'正常通路连续畅通达到此时间后自动退出绕行，恢复原航点；等待期间仅发送已通过安全检查的正常指令。')
def config_path():return Path.home()/'.config/robodog/jt16_navigation.json'
def defaults():
 c={'mode':'enforce','control':{},'perception':{}}
 for f in FIELDS:c[f['group']][f['name']]=f['default']
 return c
def validate(c):
 if not isinstance(c,dict) or set(c)!={'mode','control','perception'} or c['mode']!='enforce':raise ValueError('避障固定开启，配置结构无效')
 for g in ('control','perception'):
  if not isinstance(c[g],dict) or set(c[g])!={f['name'] for f in FIELDS if f['group']==g}:raise ValueError('参数缺失或包含未知字段')
 for f in FIELDS:
  v=c[f['group']][f['name']]
  valid=type(v) is bool if f['type']=='boolean' else type(v) in (int,float) and math.isfinite(v) and f['min']<=v<=f['max'] and (f['type']!='integer' or int(v)==v)
  if not valid:raise ValueError(f["label"]+' 数值或类型无效')
 p=c['perception'];a=c['control']
 checks=[(a['heading_stop_deg']<a['heading_start_deg']<=a['turn_in_place_angle_deg'],'停止纠偏角度须小于开始角度，开始角度不得超过原地转向门槛'),
 (a['hard_margin']<=a['margin'],'硬保护距离不得超过期望间距'),
 (p['floor_tolerance']<p['obstacle_min_height']<p['obstacle_max_height'],'地面容差、最低障碍、最高障碍必须递增'),
 (p['max_pose_gap_s']<=p['max_observation_age_s']<=a['map_timeout_s'],'位姿插值间隔≤观测年龄≤地图超时'),
 (p['max_range_m']<=p['width']*p['resolution']/2-p['resolution'],'感知距离超出栅格边界，请增加地图尺寸或减少距离'),
 (p['min_range_m']<p['max_range_m']<=p['max_return_range_m'],'近点过滤半径必须小于感知距离，回波距离不得小于感知距离'),
 (p['self_min_z']<p['self_max_z'],'自车过滤框最低高度必须小于最高高度')]
 for ok,msg in checks:
  if not ok:raise ValueError(msg)
 return copy.deepcopy(c)
def revision(c):return hashlib.sha256(json.dumps(validate(c),sort_keys=True,separators=(',',':')).encode()).hexdigest()
def document(c,saved=True):return dict(schema_version=3,config=validate(c),revision=revision(c),policy=POLICY,saved=saved)
def load():
 try:
  d=strict_json(config_path().read_text())
  raw_revision=hashlib.sha256(json.dumps(d.get('config'),sort_keys=True,separators=(',',':')).encode()).hexdigest()
  if set(d)!=set(document(defaults())) or d['schema_version']!=3 or d['revision']!=raw_revision or d['policy']!=POLICY:raise ValueError('JT16配置校验失败')
  # Migrate prior signed tuning documents in memory, preserving all saved values.
  for name in MIGRATION_FIELDS:
   d['config']['control'].setdefault(name,defaults()['control'][name])
  # v2.4-R18: 自愈参数加入 perception 组。旧配置文档没有这三个键，
  # 必须补默认值，否则 validate() 会因「参数缺失」直接让导航 launch 失败。
  _r18_defaults=defaults()['perception']
  for name in R18_MIGRATION_FIELDS:
   d['config']['perception'].setdefault(name,_r18_defaults[name])
  return document(d['config'])
 except FileNotFoundError:return document(defaults(),False)
def save(c,expected_revision):
 with utils.file_lock(config_path()):
  if expected_revision!=load()['revision']:raise ConflictError('配置已被其他页面修改，请重新读取')
  utils.atomic_write(config_path(),document(c))
 return response()
def runtime():
 try:
  state=dict(x.split('=',1) for x in subprocess.check_output(['systemctl','show','jxg-jt16-navigation.service','-p','ActiveState','-p','InvocationID','-p','ControlGroup'],text=True,timeout=2).splitlines() if '=' in x)
  d=strict_json((Path.home()/'.local/state/jt16-navigation-applied.json').read_text())
  if state.get('ActiveState')!='active' or d.get('invocation_id')!=state.get('InvocationID'):return None
  procs=(Path('/sys/fs/cgroup')/state['ControlGroup'].lstrip('/')/'cgroup.procs').read_text().split()
  counts={'jt16_navigation_preview':0,'local_obstacle_node':0}
  for pid in procs:
   try:
    exe=Path(Path('/proc',pid,'cmdline').read_bytes().split(b'\0')[0].decode()).name
    if exe in counts:counts[exe]+=1
   except (OSError,ValueError):pass
  if counts!={'jt16_navigation_preview':2,'local_obstacle_node':1}:return None
  return d['document']
 except (OSError,ValueError,subprocess.SubprocessError):return None
def response():
 return dict(ok=True,**load(),defaults=defaults(),fields=copy.deepcopy(FIELDS),backend='jt16',runtime=runtime(),
 calibration={'required':False,'validated':False,'reason':''})
def launch_config():
 d=load()
 utils.atomic_write(Path.home()/'.local/state/jt16-navigation-applied.json',{'invocation_id':os.environ.get('INVOCATION_ID',''),'document':d,'loaded_at':time.time()})
 c=copy.deepcopy(d['config'])
 for f in FIELDS:
  if f['type']=='integer':c[f['group']][f['name']]=int(c[f['group']][f['name']])
  elif f['type']=='number':c[f['group']][f['name']]=float(c[f['group']][f['name']])
 return c
