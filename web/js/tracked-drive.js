const namespace = '/tracked_base';
const ENABLE_ACK_TIMEOUT_MS = 900;
const HEARTBEAT_TIMEOUT_MS = 2500;
const commandTopic = namespace + '/command';
let velocityTopic = null;
const ackTopic = namespace + '/cmd_state';
const heartbeatTopic = namespace + '/heartbeat';
const panel = document.querySelector('[data-tracked-drive]');
const legacy = new URL(location.href);
legacy.port = '8080';
legacy.pathname = '/';
legacy.search = '';
legacy.hash = '';
panel.querySelector('#jt16-legacy-link').href = legacy.href;
const movement = panel.closest('#movement-control-view');
const status = panel.querySelector('[data-drive-status]');
const arm = panel.querySelector('[data-drive-arm]');
const pwm = panel.querySelector('[data-drive-pwm]');
const modeButtons = [...panel.querySelectorAll('[data-drive-mode]')];
const modeStatus = panel.querySelector('[data-drive-mode-status]');
let actualInput = null, modeBusy = false, driverMaxVx = 0.5, driverMaxWz = 2.5;
const levers = ['throttle', 'steering'].map((name) => panel.querySelector('[data-drive-' + name + ']'));
const pointers = new Map();
const url = new URL(location.href);
url.protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
url.pathname = '/ws';
url.search = '';
url.hash = '';

let socket;
let heartbeatAt = -Infinity;
let ready = false;
let connectedAt = -Infinity;
let permitted = false;
let dragging = false;
let pending = 0;
let requestedAt = 0;
let enabled = false;
let lastVelocityAt = 0;
let remoteBlocked = false;   // 云平台正在遥控: 本地手柄整体让位

let seq = Date.now() * 1000 + Math.floor(Math.random() * 1000);

function send(message) {
  // 2026-12-06: 阈值 2048 太窄,ROS 心跳回传时极易触发,导致速度帧被丢→disarm。放到 64KB。
  if (socket?.readyState !== WebSocket.OPEN || socket.bufferedAmount > 65536) return false;
  socket.send(JSON.stringify(message));
  return true;
}

function command(cmd, id = ++seq) {
  return send({ op: 'publish', topic: commandTopic, msg: { data: JSON.stringify({ cmd, seq: id }) } });
}

function refresh() {
  for (const button of modeButtons) {
    const selected = button.dataset.driveMode === actualInput;
    button.setAttribute('aria-pressed', String(selected));
    button.disabled = modeBusy || remoteBlocked || selected;
  }
  if (modeBusy) modeStatus.textContent = '正在停车并切换输入模式…';
  else if (actualInput) modeStatus.textContent = '当前模式：' + (actualInput === 'manual' ? '手柄控制' : '导航模式');
  if (remoteBlocked) {          // 云平台在控: 本地全部禁用
    arm.disabled = true;
    for (const lever of levers) lever.disabled = true;
    return;
  }
  arm.disabled = modeBusy || !ready || permitted;
  for (const lever of levers) lever.disabled = modeBusy || !permitted;
}

function stop(lock = false, force = false) {
  const active = dragging || pending || enabled;
  dragging = false;
  enabled = false;
  pending = 0;
  pointers.clear();
  for (const lever of levers) lever.value = 0;
  if (lock) permitted = false;
  if ((active || force) && !command('disable')) socket?.close();
  refresh();
}

function connect() {
  const ws = new WebSocket(url);
  socket = ws;
  ws.addEventListener('open', () => {
    connectedAt = performance.now();
    status.textContent = '等待差速桥上线…';
    send({ op: 'subscribe', topic: heartbeatTopic, type: 'std_msgs/msg/String', queue_length: 1 });
    send({ op: 'subscribe', topic: ackTopic, type: 'std_msgs/msg/String' });
    send({ op: 'advertise', topic: commandTopic, type: 'std_msgs/msg/String', queue_size: 1 });
  });
  ws.addEventListener('message', (event) => {
    let message, data;
    try {
      message = JSON.parse(event.data);
      // 非 rosbridge 帧: 云平台控制权的广播控制帧(broadcastFrame 直发, 无 op 字段)
      if (message.type === 'control_blocked') {
        if (!remoteBlocked) {
          remoteBlocked = true;
          stop(true, true);          // 立刻卸力并锁定手柄
          status.textContent = message.reason === 'platform_estop_latched'
            ? '云平台已急停，本地手柄禁用' : '云平台遥控中，本地手柄已让位';
          refresh();
        }
        return;
      }
      if (message.type === 'control_released') {
        if (remoteBlocked) {
          remoteBlocked = false;
          status.textContent = '云平台已释放控制权，手柄已锁定';
          refresh();
        }
        return;
      }
      if (message.op !== 'publish') return;
      data = JSON.parse(message.msg.data);
    } catch {
      return;
    }
    if (message.topic === heartbeatTopic) {
      heartbeatAt = performance.now();
      if (Array.isArray(data.commanded_pulse_us)) {
        const [left, right] = data.commanded_pulse_us;
        pwm.textContent = '目标 PWM · 油门 ' + left + ' µs · 转向 ' + right + ' µs';
      }
      if (Number.isFinite(data.max_wz_rps) && data.max_wz_rps > 0 && data.max_wz_rps <= 2.5) driverMaxWz = data.max_wz_rps;
      const navigationInput = data.velocity_topic === namespace + '/autonomy_cmd_vel';
      actualInput = navigationInput ? 'navigation' : ['rc_cmd_vel','cmd_vel'].some(t => data.velocity_topic === namespace + '/' + t) ? 'manual' : null;
      if (Number.isFinite(data.max_vx_mps) && data.max_vx_mps > 0 && data.max_vx_mps <= 0.7) driverMaxVx = data.max_vx_mps;
      ready = !navigationInput && ['usbgpio', 'sysfs'].includes(data.backend) && ['rc_mixed', 'wheel_pwm'].includes(data.drive_mode)
        && data.mapping_confirmed && data.state !== 'FAULT';
      const fallbackTopic = data.drive_mode === 'rc_mixed'
        ? namespace + '/rc_cmd_vel' : namespace + '/cmd_vel';
      const nextVelocityTopic = [namespace + '/rc_cmd_vel', namespace + '/cmd_vel'].includes(data.velocity_topic)
        ? data.velocity_topic : fallbackTopic;
      if (ready && velocityTopic !== nextVelocityTopic) {
        stop(true);
        if (velocityTopic) send({ op: 'unadvertise', topic: velocityTopic });
        velocityTopic = nextVelocityTopic;
        send({ op: 'advertise', topic: velocityTopic, type: 'geometry_msgs/msg/Twist', queue_size: 1 });
      }
      if (!ready || (enabled && data.state !== 'ENABLED' && heartbeatAt - requestedAt > ENABLE_ACK_TIMEOUT_MS)) stop(true);
      status.textContent = navigationInput ? '底盘在线，导航输入模式（手柄已锁定）'
        : ready ? (permitted ? '手柄已就绪' : '底盘在线，手柄已锁定') : '底盘未就绪或故障';
      refresh();
    } else if (message.topic === ackTopic && pending && data.seq === pending && data.code !== 0) {
      pending = 0;
      if (data.code === 2 && data.state === 'ENABLED' && dragging) {
        enabled = true;
        publishVelocity();
      } else {
        stop(true);
        status.textContent = '底盘拒绝使能';
      }
    }
  });
  ws.addEventListener('close', () => {
    ready = false;
    stop(true);
    velocityTopic = null;
    pwm.textContent = '目标 PWM 未连接';
    status.textContent = '连接已断开，正在重连…';
    setTimeout(connect, 1500);
  });
}

function publishVelocity() {
  if (modeBusy || !ready || !velocityTopic || remoteBlocked) return;
  const [throttle, steering] = levers.map((lever) => Number(lever.value) / 100);
  // The receiving controller mixes the throttle and steering channels into wheel speeds.
  const forward = driverMaxVx * throttle;
  const yaw = driverMaxWz * steering;
  // 2026-12-06: 发送失败仅跳过本轮(50ms 后自然重发),不能 stop(true)。
  // 原逻辑一遇缓冲区拥塞就 disable+锁死,是"车只动一下"的直接原因。
  send({ op: 'publish', topic: velocityTopic, msg: {
    linear: { x: forward, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: yaw },
  } });
}


for (const button of modeButtons) button.addEventListener('click', async () => {
  if (modeBusy || remoteBlocked || button.dataset.driveMode === actualInput) return;
  const desiredMode = button.dataset.driveMode;
  modeBusy = true;
  stop(true, true);
  refresh();
  try {
    const began = performance.now();
    const response = await fetch('/api/chassis/mode', {
      method: 'POST', headers: {'Content-Type':'application/json'},
      body: JSON.stringify({mode:desiredMode}), signal:AbortSignal.timeout(35000),
    });
    const result = await response.json();
    if (!response.ok || !result.ok) throw Error(result.error || '模式切换失败');
    const deadline = performance.now() + 4000;
    while ((actualInput !== desiredMode || heartbeatAt <= began) && performance.now() < deadline)
      await new Promise(resolve => setTimeout(resolve, 100));
    if (actualInput !== desiredMode || heartbeatAt <= began) throw Error('未收到新模式心跳，请检查底盘状态');
    modeBusy = false;
    refresh();
  } catch (error) {
    modeBusy = false;
    refresh();
    modeStatus.textContent = '切换未确认：' + error.message;
  }
});

arm.addEventListener('click', () => {
  if (modeBusy || !ready || movement?.hidden) return;
  permitted = true;
  status.textContent = '手柄已就绪';
  refresh();
});
panel.querySelector('[data-drive-stop]').addEventListener('click', () => {
  stop(true, true);
  status.textContent = '手柄已锁定';
});
window.addEventListener('blur', () => stop(true));
window.addEventListener('pagehide', () => stop(true));
if (movement) {
  new MutationObserver(() => {
    if (movement.hidden) stop(true);
  }).observe(movement, { attributes: true, attributeFilter: ['hidden'] });
}
document.addEventListener('visibilitychange', () => { if (document.hidden) stop(true); });
for (const lever of levers) {
  const release = (event) => {
    if (pointers.get(lever) !== event.pointerId) return;
    pointers.delete(lever);
    lever.value = 0;
    if (!pointers.size) stop();
    else if (enabled) publishVelocity();
  };

  lever.addEventListener('pointerdown', (event) => {
    event.preventDefault();
    if (event.button !== 0 || !permitted || !ready || pointers.has(lever)) return;
    lever.setPointerCapture(event.pointerId);
    pointers.set(lever, event.pointerId);
    updateLever(lever, event);
    if (dragging) {
      if (enabled) publishVelocity();
      return;
    }
    dragging = true;
    requestedAt = performance.now();
    pending = ++seq;
    if (!command('enable', pending)) stop(true);
  });
  lever.addEventListener('pointermove', (event) => {
    if (pointers.get(lever) === event.pointerId) updateLever(lever, event);
  });
  for (const eventName of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    lever.addEventListener(eventName, release);
  }
  lever.addEventListener('keydown', (event) => {
    if (event.key !== 'Tab') event.preventDefault();
  });
}

function updateLever(lever, event) {
  const rect = lever.getBoundingClientRect();
  const position = 1 - (event.clientY - rect.top - 8) / Math.max(1, rect.height - 16);
  lever.value = Math.round(Math.max(-1, Math.min(1, 2 * position - 1)) * 100);
}

setInterval(() => {
  const now = performance.now();
  if (!ready && socket?.readyState === WebSocket.OPEN
      && now - Math.max(connectedAt, heartbeatAt) > 5000) {
    status.textContent = '底盘心跳未到达，请检查控制链路';
    pwm.textContent = '目标 PWM 未连接';
  }
  if (ready && now - heartbeatAt > HEARTBEAT_TIMEOUT_MS) {
    ready = false;
    stop(true);
    velocityTopic = null;
    status.textContent = '底盘心跳超时';
  } else if (pending && now - requestedAt > ENABLE_ACK_TIMEOUT_MS) {
    stop(true);
    status.textContent = '底盘使能超时';
  } else if (enabled && now - lastVelocityAt >= 50) {
    // 2026-12-08: 限频 10Hz(100ms)->20Hz(50ms),提升跟手度;速度帧仅60字节,20Hz=1.2KB/s,拥塞实为点云非速度帧。
    lastVelocityAt = now;
    publishVelocity();
  }
}, 50);
connect();
