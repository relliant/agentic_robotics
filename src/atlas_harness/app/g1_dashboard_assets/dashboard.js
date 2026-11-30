const token = document.querySelector('meta[name="atlas-token"]').content;
const $ = id => document.getElementById(id);
const phaseNames = {
  starting_body_control: '启动中', waiting_for_tick: '等待首条身体写入',
  standing_transition: '站姿过渡', standing_tracking: '闭环跟踪',
  preparing_task: '任务准备中', task: '任务运行中', running: '任务运行中',
  paused: '保持中', waiting_for_frame: '等待新的相机帧',
  exiting: '正在退出', exited: '已退出', error: '错误'
};
const handoffNames = {
  idle: '尚未查询运动模式', checking: '查询运动模式', releasing: '请求释放原运动服务',
  verifying: '复核运动模式', ready: '已确认无活动运动服务', failed: '模式交接失败'
};
let pendingStartNotice = false;
let current = null;
let busy = false;
let lastUpdate = 0;

function display(value) {
  if (value === null || value === undefined || value === '') return '不可用';
  return typeof value === 'object' ? JSON.stringify(value) : String(value);
}

function age(now, timestamp) {
  if (!Number.isFinite(now) || !Number.isFinite(timestamp)) return null;
  return Math.max(0, now - timestamp);
}

function ageText(seconds) {
  return seconds === null ? '不可用' : `${seconds.toFixed(1)} 秒前`;
}

function renderRows(id, items) {
  const root = $(id);
  root.replaceChildren();
  for (const [label, value] of items) {
    const row = document.createElement('div');
    const left = document.createElement('span');
    const right = document.createElement('span');
    row.className = 'row';
    left.textContent = label;
    right.textContent = display(value);
    row.append(left, right);
    root.append(row);
  }
}

function metric(label, value, unit = '') {
  const root = document.createElement('div');
  const name = document.createElement('label');
  const number = document.createElement('strong');
  root.className = 'metric';
  name.textContent = label;
  number.textContent = value == null ? '不可用' : `${display(value)}${unit}`;
  root.append(name, number);
  return root;
}

function renderCamera(snapshot, now) {
  const camera = snapshot.camera;
  const received = camera?.received;
  const cameraAge = age(now, received?.received_monotonic_s);
  const view = $('cameraView');
  const encoded = snapshot.preview?.jpeg_base64;
  view.replaceChildren();
  if (typeof encoded === 'string' && /^[A-Za-z0-9+/=]+$/.test(encoded)) {
    const image = document.createElement('img');
    image.alt = '机器人前视相机最新画面';
    image.src = `data:image/jpeg;base64,${encoded}`;
    view.append(image);
  } else {
    view.textContent = '暂无相机画面';
  }
  $('cameraStatus').textContent = !camera ? '任务尚未启用' : !received ? '等待画面'
    : cameraAge !== null && cameraAge > 5 ? '无近期数据' : camera.paired ? '已配对' : '已接收 · 等待配对';
  renderRows('cameraRows', [
    ['帧号', received?.receipt_sequence],
    ['接收时间（单调时钟秒）', received?.received_monotonic_s],
    ['接收距今', ageText(cameraAge)],
    ['最近配对', camera?.paired],
    ['模型使用的帧', camera?.model_frame_id],
    ['最近错误', camera?.error || camera?.fatal_error]
  ]);
}

function renderBody(snapshot, now) {
  const body = snapshot.body || {};
  const task = snapshot.task || {};
  // Task measurements replace the last standing measurement during an episode.
  const source = snapshot.phase === 'task' ? task : snapshot.standing || {};
  $('metrics').replaceChildren(
    metric('骨盆高度', source.pelvis_height_m, ' m'),
    metric('骨盆倾角', source.pelvis_tilt_rad, ' rad'),
    metric('LowState tick', body.measured?.tick),
    metric('接收年龄', source.lowstate_age_ms, ' ms'),
    metric('完整周期', source.control_tick_ms, ' ms'),
    metric('ScaleBFM 推理', source.actor_inference_ms, ' ms'),
    metric('启动模式交接', handoffNames[body.handoff?.state]),
    metric('交接前运动服务', body.handoff?.previous_mode === '' ? '无' : body.handoff?.previous_mode),
    metric('最近查询的运动服务', body.handoff?.active_mode === '' ? '无' : body.handoff?.active_mode),
    metric('DDS 写入次数', body.write_count),
    metric('DDS 写入耗时', body.write_ms, ' ms'),
    metric('站姿参考', snapshot.standing?.standing_target_height_m, ' m')
  );
  $('joints').textContent = JSON.stringify({
    measured: body.measured || null,
    transmitted: body.transmitted || null,
    measurement_age: ageText(age(now, body.measured?.timestamp_monotonic_s)),
    transmission_age: ageText(age(now, body.transmitted?.timestamp_monotonic_s))
  }, null, 2);
  const hand = snapshot.hand || {};
  const sent = hand.transmitted;
  const sentAge = age(now, sent?.sender_monotonic_ns / 1e9);
  const leaseMs = sent?.lease_ms;
  renderRows('handRows', [
    ['最后发送', sent?.mode],
    ['命令发送距今', ageText(sentAge)],
    ['命令租约', leaseMs == null ? null : `${leaseMs} ms`],
    ['发送间隔', hand.last_send_interval_ms == null ? null : `${hand.last_send_interval_ms} ms`],
    ['反馈接收距今', ageText(age(now, hand.feedback_received_monotonic_s))]
  ]);
  $('hands').textContent = JSON.stringify({transmitted: sent || null, feedback: hand.feedback || null}, null, 2);
}

function renderEvents(snapshot) {
  const root = $('events');
  root.replaceChildren();
  const events = Array.isArray(snapshot.events) ? snapshot.events : [];
  if (!events.length) root.textContent = '暂无事件';
  for (const event of events.slice(-40).reverse()) {
    const item = document.createElement('div');
    const time = document.createElement('time');
    const text = document.createElement('p');
    item.className = 'event';
    time.textContent = display(event.time || event.timestamp || (event.tick == null ? null : `tick ${event.tick}`));
    text.textContent = event.kind
      ? [event.kind, event.role, event.request_id, JSON.stringify(event.public || {})].filter(Boolean).join(' · ')
      : display(event.message || event.summary || event.type || event);
    item.append(time, text);
    root.append(item);
  }
  $('dropped').textContent = snapshot.events_dropped ? `漏失 ${snapshot.events_dropped} 条` : '';
}

function render(data) {
  current = data;
  lastUpdate = Date.now();
  const snapshot = data.snapshot || {};
  const task = snapshot.task || {};
  const phase = snapshot.phase;
  const now = data.server_monotonic_s;
  const updateKey = phase === 'task' ? 'task' : phase?.startsWith('standing') ? 'standing' : 'phase';
  const stateAge = age(now, snapshot.updated_monotonic_s?.[updateKey]);
  // This is a display freshness check, not an observation admission rule.
  const stale = data.connected && (stateAge === null || stateAge > 3);
  const requests = Object.values(snapshot.action_requests || {});
  const latestAck = requests.at(-1);
  const pending = requests.some(request => ['queued', 'applying'].includes(request.state));
  $('connection').className = `pill${data.connected && !stale ? ' connected' : ''}`;
  $('connectionText').textContent = !data.connected ? (data.starting ? '正在启动' : '未连接')
    : stale ? `状态未更新 · ${ageText(stateAge)}` : `已连接 · ${new Date().toLocaleTimeString()}`;
  $('phase').textContent = data.connected ? (phaseNames[phase] || display(phase))
    : data.starting ? '启动中' : '身体控制未连接';
  if (data.connected && phase === 'task' && task.state && task.state !== 'running') {
    $('phase').textContent = phaseNames[task.state] || task.state;
  }
  $('phaseDetail').textContent = data.message || (pending ? '请求已排队，等待控制周期处理'
    : stale ? '状态可能过时，操作暂不可用' : '状态以控制进程回执为准');
  const handoff = snapshot.body?.handoff;
  if (data.connected && ['checking', 'releasing', 'verifying'].includes(handoff?.state)) {
    $('phase').textContent = handoffNames[handoff.state];
  }
  if (pendingStartNotice && (data.connected || !data.starting)) {
    pendingStartNotice = false;
    $('notice').textContent = data.connected ? '' : data.message || '身体控制未连接';
  }
  if (handoff?.state === 'failed') {
    $('notice').textContent = `模式交接失败：${display(handoff.error)}`;
  } else if (latestAck?.state === 'failed') {
    $('notice').textContent = `请求失败：${display(latestAck.error || latestAck.error_type || latestAck)}`;
  } else if (snapshot.error) {
    $('notice').textContent = `控制错误：${display(snapshot.error)}`;
  }
  $('start').disabled = busy || data.connected || data.starting;
  $('pause').disabled = busy || pending || stale || !data.connected || phase !== 'task'
    || !['running', 'waiting_for_frame'].includes(task.state || 'running');
  $('resume').disabled = busy || pending || stale || !data.connected || phase !== 'task' || task.state !== 'paused';
  renderCamera(snapshot, now);
  renderBody(snapshot, now);
  const model = snapshot.model || {};
  const action = snapshot.action || {};
  renderRows('modelRows', [
    ['任务阶段', task.stage], ['任务编译', model.compilation], ['在线请求', model.request],
    ['公开摘要', model.summary], ['SAM3', model.sam3]
  ]);
  renderRows('actionRows', [
    ['动作提议', action.proposal], ['接受', action.acceptance], ['拒绝', action.rejection],
    ['已激活', action.activated], ['目标插值结束', action.interpolation_completed],
    ['最近成功身体写入', snapshot.body?.transmitted?.timestamp_monotonic_s],
    ['模型宣布完成', action.model_finish], ['独立物理结论', action.physical_result],
    ['最近终止', action.termination]
  ]);
  $('actionDetail').textContent = JSON.stringify({
    action, targets: task.targets, interpolated_nominal: task.interpolated_nominal,
    hand_stages: task.hand_stages, last_request: latestAck
  }, null, 2);
  renderEvents(snapshot);
}

async function poll() {
  try {
    const response = await fetch('/api/status', {cache: 'no-store', signal: AbortSignal.timeout(2500)});
    if (!response.ok) throw new Error('status unavailable');
    render(await response.json());
  } catch (error) {
    current = null;
    $('connection').className = 'pill';
    $('connectionText').textContent = `连接中断 · 最后更新 ${lastUpdate ? new Date(lastUpdate).toLocaleTimeString() : '无'}`;
    for (const id of ['start', 'pause', 'resume']) $(id).disabled = true;
  } finally {
    setTimeout(poll, 1000);
  }
}

async function act(action) {
  if (!current || busy) return;
  if (action === 'start' && !confirm('启动会请求释放当前运动服务，机器人可能失去原有支撑。已在现场可靠支撑机器人并准备接管？')) return;
  busy = true;
  for (const id of ['start', 'pause', 'resume']) $(id).disabled = true;
  try {
    const response = await fetch('/api/action', {
      method: 'POST',
      headers: {'Content-Type': 'application/json', 'X-Atlas-Token': token},
      body: JSON.stringify({action, owner_id: current.owner_id, request_id: crypto.randomUUID()})
    });
    const result = await response.json();
    pendingStartNotice = action === 'start' && result.ok;
    $('notice').textContent = result.message || '请求已提交';
  } catch (error) {
    $('notice').textContent = '请求未确认，请查看控制进程状态后再操作';
  } finally {
    busy = false;
  }
}

for (const id of ['start', 'pause', 'resume']) $(id).addEventListener('click', () => act(id));
poll();
