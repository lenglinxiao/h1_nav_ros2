import { createArmViewer } from './viewer.js';

const hands = {left_hand: '左手', right_hand: '右手'};
const handActions = {none: '不控制', open: '张开', fist: '握拳', release: '松开'};
const handHelp = '手臂到位后按设置控制双手。松开会恢复本次执行开始时的手型，单点执行也一样。要主动伸展请选择张开。';

function handSummary(point) {
  return Object.entries(hands).filter(([key]) => point[key] && point[key] !== 'none')
    .map(([key, label]) => label + handActions[point[key]]).join('、');
}

function savedPoint(point) {
  const data = {name: point.name.trim(), joints: [...point.joints], duration: point.duration, source: point.source};
  for (const key of Object.keys(hands)) {
    if (point[key] && point[key] !== 'none') data[key] = point[key];
  }
  return data;
}

const jointNames = ['肩 Pitch', '肩 Roll', '肩 Yaw', '肘', '腕 Roll', '腕 Pitch', '腕 Yaw'];
const dialog = document.getElementById('arm-preview-dialog');
const dialogTitle = document.getElementById('arm-preview-title');
const open = document.getElementById('arm-preview-open');
const close = document.getElementById('arm-preview-close');
const model = document.getElementById('arm-preview-model');
const list = document.getElementById('arm-preview-points');
const joints = document.getElementById('arm-preview-joints');
const record = document.getElementById('arm-preview-record');
const updatePoint = document.getElementById('arm-preview-update-point');
const deletePoint = document.getElementById('arm-preview-delete-point');
const status = document.getElementById('arm-preview-status');
const taskName = document.getElementById('arm-preview-task-name');
const taskList = document.getElementById('arm-preview-tasks');
const saveButton = document.getElementById('arm-preview-save');
const playButton = document.getElementById('arm-preview-play');
const stopButton = document.getElementById('arm-preview-stop');
const executeButton = document.getElementById('arm-preview-execute');
const executePointButton = document.getElementById('arm-preview-execute-point');
const cancelExecution = document.getElementById('arm-preview-cancel-execution');
const executionStatus = document.getElementById('arm-preview-execution-status');
let taskId = null, revision = null, dirty = false, saving = false, loading = false;
let playback = 0, pointSerial = 0, requestSerial = 0;
let executionAvailable = false;
let taskRun = null;
stopButton.disabled = true;

function stopPlayback() {
  if (playback) cancelAnimationFrame(playback);
  playback = 0;
  stopButton.disabled = true;
  syncControls();
}

function changed() { dirty = true; syncControls(); }
taskName.addEventListener('input', changed);

async function requestJson(url, options) {
  const response = await fetch(url, options);
  const result = await response.json();
  if (!response.ok || !result.success) throw new Error(result.message || '请求失败');
  return result;
}

async function refreshTasks() {
  try {
    const result = await requestJson('/api/arm_action_tasks');
    taskList.replaceChildren();
    result.tasks.forEach(task => {
      const button = document.createElement('button');
      button.type = 'button'; button.className = 'btn';
      button.textContent = `${task.name}（${task.point_count} 点）`;
      button.addEventListener('click', () => { void openTask(task.id); });
      taskList.append(button);
    });
  } catch (error) { taskList.textContent = '任务列表加载失败：' + error.message; }
}

async function openTask(id) {
  if (saving || loading || closing) return;
  if (dirty && !confirm('当前草稿尚未保存，打开其他任务会丢弃草稿。继续吗？')) return;
  const token = ++requestSerial;
  loading = true; close.disabled = true; stopPlayback();
  try {
    const result = await requestJson('/api/arm_action_tasks/' + encodeURIComponent(id));
    if (token !== requestSerial) return;
    const task = result.task;
    taskId = task.id; revision = task.revision; taskName.value = task.name;
    armSide = task.arm === 'left' ? 'left' : 'right';
    if (armSideSelect) armSideSelect.value = armSide;
    points = task.points.map(point => ({...point, joints: [...point.joints], id: ++pointSerial}));
    selectedId = null; dirty = false; renderPoints();
    await openDialog();
  } catch (error) { alert('打开任务失败：' + error.message); }
  finally { loading = false; close.disabled = false; syncControls(); }
}

saveButton.addEventListener('click', async () => {
  if (saving || loading || closing) return;
  const name = taskName.value.trim();
  if (!name) { status.textContent = '请输入任务名称。'; return; }
  if (!points.length) { status.textContent = '请先记录至少一个点位。'; return; }
  if (points.some(point => !point.name.trim() || !validDuration(point.duration))) {
    status.textContent = '请填写点位名称和 0.1–30 秒的到达时间。'; return;
  }
  const payload = {name, arm: armSide, points: points.map(savedPoint)};
  if (taskId !== null) { payload.id = taskId; payload.revision = revision; }
  saving = true; saveButton.disabled = true; close.disabled = true; syncControls();
  try {
    const result = await requestJson('/api/arm_action_tasks', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(payload)});
    taskId = result.task.id; revision = result.task.revision;
    dialogTitle.textContent = '编辑动作任务';
    // Edits made while the request was in flight remain an unsaved draft.
    dirty = JSON.stringify(payload.points) !== JSON.stringify(points.map(savedPoint)) || taskName.value.trim() !== name || payload.arm !== armSide;
    status.textContent = dirty ? '已保存提交的版本；之后的修改仍未保存。' : '任务已保存。';
    void refreshTasks();
  } catch (error) { status.textContent = '保存失败：' + error.message + '；草稿仍保留。'; }
  finally { saving = false; saveButton.disabled = false; close.disabled = false; syncControls(); }
});

function validDuration(value) {
  return Number.isFinite(value) && value >= 0.1 && value <= 30;
}

playButton.addEventListener('click', () => {
  if (!viewer || points.length === 0) { status.textContent = '请先记录点位。'; return; }
  if (liveRequestInFlight || jogBusy || taskRun) {
    status.textContent = '请等待实机请求结束后再预览。';
    return;
  }
  stopPlayback();
  const poses = points.map(point => ({joints: [...point.joints], duration: point.duration, hands: handSummary(point)}));
  const previewHands = index => poses[index].hands ? `（${poses[index].hands}，仅文字提示）` : '';
  if (poses.some(point => !validDuration(point.duration))) { status.textContent = '请填写 0.1–30 秒的到达时间。'; return; }
  let problem = viewer.checkAngles(poses[0].joints);
  if (problem) { status.textContent = '点位 1 无效：' + problem; return; }
  for (let i = 1; i < poses.length; i++) {
    problem = viewer.checkTransition(poses[i - 1].joints, poses[i].joints);
    if (problem) { status.textContent = `点位 ${i} → ${i + 1} 被阻止：` + problem; return; }
  }
  viewingSaved = mode === 'live'; selectedId = null;
  current = [...poses[0].joints]; showPose(); syncControls();
  if (poses.length === 1) { status.textContent = '预览完成' + previewHands(poses.length - 1) + '。'; return; }
  let index = 1, start = null;
  function frame(now) {
    if (start === null) start = now;
    const from = poses[index - 1].joints, to = poses[index].joints;
    const duration = Math.max(poses[index].duration, ...to.map((value, i) => 1.875 * Math.abs(value - from[i]) / 0.5));
    const t = Math.min(1, (now - start) / (duration * 1000));
    status.textContent = `模型预览：点位 ${index}${previewHands(index - 1)} → ${index + 1}${previewHands(index)}，不会驱动机器人。`;
    const blend = t * t * t * (10 + t * (-15 + 6 * t));
    const candidate = t === 1 ? [...to] : from.map((value, i) => value + (to[i] - value) * blend);
    const error = viewer.checkAngles(candidate);
    if (error) {
      stopPlayback();
      status.textContent = `点位 ${index} → ${index + 1} 已停止：` + error;
      return;
    }
    current = candidate;
    showPose();
    if (t === 1) { index++; start = now; }
    if (index < poses.length) playback = requestAnimationFrame(frame);
    else { playback = 0; stopButton.disabled = true; syncControls(); status.textContent = '预览完成' + previewHands(poses.length - 1) + '。'; }
  }
  status.textContent = '正在播放模型预览，不会驱动机器人。';
  stopButton.disabled = false;
  playback = requestAnimationFrame(frame);
  syncControls();
});
stopButton.addEventListener('click', () => { stopPlayback(); status.textContent = '预览已停止。'; });

let viewer = null;
let session = 0;
let current = [];
let points = [];
let draggedId = null;
let selectedId = null;
let mode = 'offline';
let liveOutputEnabled = false;
let jogBusy = false;
let jogReady = false;
let jogBlock = '';
const jogHint = document.createElement('small');
jogHint.setAttribute('role', 'status');
joints.before(jogHint);
let freshActual = false;
let actualIdle = false;
let actualExpiresAt = 0;
let viewingSaved = false;
let liveTarget = null;
let liveActual = null;
let liveTimer = 0;
let closing = false;
let liveRequestInFlight = false;
let heldStatus = '';
let seenSeq = null;
const syncMode = document.getElementById('arm-preview-sync-mode');
const syncRead = document.getElementById('arm-preview-sync-read');
const syncEnable = document.getElementById('arm-preview-sync-enable');
const syncFollow = document.getElementById('arm-preview-sync-follow');
const confirmExclusive = document.getElementById('arm-preview-confirm-exclusive');
const confirmSupported = document.getElementById('arm-preview-confirm-supported');
const footNote = document.getElementById('arm-preview-foot-note');
const armSideSelect = document.getElementById('arm-preview-side');
let armSide = 'right';

const readouts = jointNames.map((name, index) => {
  const row = document.createElement('div');
  row.className = 'arm-preview-joint';
  const label = document.createElement('span');
  label.textContent = name;
  const value = document.createElement('output');
  value.setAttribute('aria-label', name + '角度');
  const buttons = [-1, 1].map(direction => {
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'btn';
    button.textContent = direction < 0 ? '−' : '+';
    button.setAttribute('aria-label', name + (direction < 0 ? '减小' : '增大'));
    button.addEventListener('click', () => {
      if (playback) return;
      if (mode === 'live') {
        void liveJog(index, direction);
        return;
      }
      if (!viewer) return;
      const [lower, upper] = viewer.limits[index];
      const angle = Number((current[index] + direction * 0.05).toFixed(6));
      const candidate = [...current];
      candidate[index] = Math.max(lower, Math.min(upper, angle));
      const problem = viewer.checkTransition(current, candidate);
      if (problem) {
        status.textContent = problem;
        return;
      }
      current = candidate;
      showPose();
      status.textContent = angle === current[index] ? '' : name + '已到 URDF 限位';
    });
    return button;
  });
  row.append(label, buttons[0], value, buttons[1]);
  joints.append(row);
  return {value, buttons};
});

function showPose() {
  if (viewer) viewer.setAngles(current);
  readouts.forEach(({value, buttons}, index) => {
    value.textContent = viewer ? current[index].toFixed(4) : '—';
    if (!viewer) {
      buttons.forEach(button => { button.disabled = true; });
      return;
    }
    const [lower, upper] = viewer.limits[index];
    const locked = mode === 'live' && (!jogReady || viewingSaved || jogBusy || taskRun);
    buttons[0].disabled = locked || current[index] <= lower;
    buttons[1].disabled = locked || current[index] >= upper;
  });
  record.disabled = !viewer || Boolean(taskRun) || (mode === 'live' && !freshActual);
}

function handControls(point, index) {
  const group = document.createElement('div');
  group.className = 'arm-preview-hands';
  for (const [key, text] of Object.entries(hands)) {
    const label = document.createElement('label');
    label.textContent = text;
    const select = document.createElement('select');
    select.setAttribute('aria-label', `第${index + 1}点${text}`);
    select.title = handHelp;
    for (const [value, name] of Object.entries(handActions)) select.add(new Option(name, value));
    select.value = point[key] ?? 'none';
    select.disabled = Boolean(taskRun || playback || saving || loading || closing);
    select.addEventListener('change', () => {
      point[key] = select.value;
      changed();
      status.textContent = handHelp;
    });
    label.append(select);
    group.append(label);
  }
  return group;
}

function movePoint(id, targetIndex) {
  if (taskRun || playback || saving || loading || closing) return;
  const sourceIndex = points.findIndex(point => point.id === id);
  if (sourceIndex === -1 || targetIndex < 0 || targetIndex >= points.length ||
      sourceIndex === targetIndex) return;
  const [point] = points.splice(sourceIndex, 1);
  points.splice(targetIndex, 0, point);
  changed();
  renderPoints();
  list.querySelector(`[data-point-handle="${id}"]`)?.focus();
  status.textContent = '已调整点位顺序';
}

function renderPoints() {
  list.replaceChildren();
  points.forEach((point, index) => {
    const row = document.createElement('li');
    row.className = 'arm-preview-point';
    const handle = document.createElement('button');
    handle.type = 'button';
    handle.className = 'btn arm-preview-handle';
    handle.textContent = '⠿';
    handle.title = '拖拽排序，或用 Alt + ↑ / ↓';
    handle.setAttribute('aria-label', '调整点位 ' + (index + 1) + ' 的顺序');
    handle.dataset.pointHandle = point.id;
    handle.draggable = true;
    handle.addEventListener('dragstart', event => {
      draggedId = point.id;
      event.dataTransfer.effectAllowed = 'move';
      event.dataTransfer.setData('text/plain', String(point.id));
    });
    handle.addEventListener('dragend', () => {
      draggedId = null;
      list.querySelectorAll('.drag-over').forEach(item => item.classList.remove('drag-over'));
    });
    handle.addEventListener('keydown', event => {
      if (!event.altKey || !['ArrowUp', 'ArrowDown'].includes(event.key)) return;
      event.preventDefault();
      movePoint(point.id, index + (event.key === 'ArrowUp' ? -1 : 1));
    });
    row.addEventListener('dragover', event => {
      if (draggedId === null || point.id === draggedId) return;
      event.preventDefault();
      event.dataTransfer.dropEffect = 'move';
      row.classList.add('drag-over');
    });
    row.addEventListener('dragleave', event => {
      if (!row.contains(event.relatedTarget)) row.classList.remove('drag-over');
    });
    row.addEventListener('drop', event => {
      if (draggedId === null) return;
      event.preventDefault();
      movePoint(draggedId, index);
      draggedId = null;
    });

    const select = document.createElement('button');
    select.type = 'button';
    select.className = 'btn arm-preview-select';
    select.textContent = String(index + 1);
    select.setAttribute('aria-label', '查看点位 ' + (index + 1));
    select.setAttribute('aria-current', String(selectedId === point.id));
    select.addEventListener('click', () => {
      if (!viewer || taskRun) return;
      stopPlayback();
      list.querySelector('[aria-current="true"]')?.setAttribute('aria-current', 'false');
      selectedId = point.id;
      select.setAttribute('aria-current', 'true');
      current = [...point.joints];
      viewingSaved = mode === 'live';
      showPose();
      syncControls();
      status.textContent = mode === 'live'
        ? '正在查看点位 ' + (index + 1) + '，不会驱动机器人。'
        : '正在查看点位 ' + (index + 1);
    });
    const name = document.createElement('input');
    name.value = point.name;
    name.maxLength = 40;
    name.setAttribute('aria-label', '点位名称');
    name.addEventListener('input', () => { point.name = name.value; changed(); });
    const duration = document.createElement('input');
    duration.type = 'number'; duration.min = '0.1'; duration.max = '30'; duration.step = '0.1';
    duration.value = point.duration; duration.setAttribute('aria-label', '到达秒数');
    duration.addEventListener('input', () => { point.duration = duration.value === '' ? NaN : Number(duration.value); changed(); });
    const moves = [-1, 1].map(delta => {
      const button = document.createElement('button'); button.type = 'button'; button.className = 'btn';
      button.textContent = delta < 0 ? '↑' : '↓'; button.setAttribute('aria-label', delta < 0 ? '上移' : '下移');
      button.disabled = index + delta < 0 || index + delta >= points.length;
      button.addEventListener('click', () => movePoint(point.id, index + delta)); return button;
    });
    row.append(handle, select, name, duration, ...moves, handControls(point, index));
    list.append(row);
  });
}

function controlMode() {
  if (document.body.dataset.uiOnly === 'true') return 'preview';
  if (document.body.dataset.uiOnly === 'false') return 'robot';
  return 'unknown';
}

function syncControls() {
  const hint = mode !== 'live' ? '' :
    taskRun ? '任务执行中，点动已锁定。' :
    viewingSaved ? '正在查看点位。点击「跟随实机」后可调整。' :
    jogBusy ? '正在等待点动确认。' : jogBlock;
  jogHint.hidden = !hint;
  if (jogHint.textContent !== hint) jogHint.textContent = hint;
  for (const select of list.querySelectorAll('.arm-preview-hands select')) {
    select.disabled = Boolean(taskRun || playback || saving || loading || closing);
  }
  const robot = controlMode() === 'robot';
  const confirmed = confirmExclusive.checked && confirmSupported.checked;
  syncRead.disabled = mode === 'live' || closing || liveRequestInFlight;
  syncEnable.textContent = liveOutputEnabled ? '关闭点动并交还' : '启用点动';
  syncEnable.disabled = !robot || mode !== 'live' || closing || liveRequestInFlight ||
    (liveOutputEnabled ? Boolean(taskRun?.stopping) :
      (!freshActual || jogBusy || Boolean(playback) || Boolean(taskRun) || !confirmed));
  syncFollow.hidden = !(mode === 'live' && viewingSaved);
  executeButton.disabled = !robot || !executionAvailable || mode !== 'live' || !jogReady ||
    !taskId || dirty || saving || closing || liveRequestInFlight || jogBusy || Boolean(playback) ||
    Boolean(taskRun) || !confirmed;
  executeButton.title = executionAvailable ? '执行已保存的任务' : '本服务尚未开放真机任务执行';
  const selectedIndex = points.findIndex(point => point.id === selectedId);
  const pointLocked = selectedIndex < 0 || saving || loading || closing || Boolean(taskRun) ||
    Boolean(playback) || liveRequestInFlight || jogBusy;
  if (armSideSelect) armSideSelect.disabled = Boolean(liveRequestInFlight || jogBusy || points.length || taskRun || playback || saving || loading || closing);
  deletePoint.disabled = pointLocked;
  updatePoint.disabled = pointLocked || !viewer || (mode === 'live' &&
    (!freshActual || !actualIdle || viewingSaved));
  executePointButton.textContent = selectedIndex < 0 ? '到此点' : `到第 ${selectedIndex + 1} 点`;
  executePointButton.disabled = executeButton.disabled || selectedIndex < 0;
  executePointButton.title = dirty ? '请先保存任务' :
    selectedIndex < 0 ? '请先选择点位' : '让真机直接到达此点';
  cancelExecution.hidden = !taskRun;
  cancelExecution.disabled = Boolean(taskRun?.stopping);
  syncMode.textContent = controlMode() === 'preview'
    ? '离线预览，不会驱动机器人'
    : mode === 'live' ? (jogReady ? '实机点动' : '已读取实机') : '离线编辑';
}

function stopLivePolling() {
  if (liveTimer) clearInterval(liveTimer);
  liveTimer = 0;
  mode = 'offline';
  liveOutputEnabled = false;
  jogReady = false;
  freshActual = false;
  actualIdle = false;
  actualExpiresAt = 0;
  viewingSaved = false;
  liveTarget = null;
  liveActual = null;
  heldStatus = '';
  taskRun = null;
  footNote.textContent = '仅预览躯干与当前手臂，不执行真机动作';
  syncControls();
}

async function postJson(path, body) {
  const response = await fetch(path, {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(body),
  });
  return response.json();
}

async function executeTask(pointIndex = null) {
  const point = pointIndex === null ? null : points[pointIndex];
  if (executeButton.disabled || taskRun || (pointIndex !== null && (!point || executePointButton.disabled))) return;
  const action = point ? `直接前往第 ${pointIndex + 1} 点「${point.name}」` :
    `执行已保存的「${taskName.value.trim()}」`;
  const commands = (point ? [point] : points).map((item, index) => {
    const summary = handSummary(item);
    return summary ? `第 ${(pointIndex ?? index) + 1} 点 · ${summary}` : '';
  }).filter(Boolean);
  const handPrompt = commands.length
    ? `\n${commands.join('\n')}\n${handHelp}\n请确认双手净空且无其他手控程序。\n` : '';
  if (!confirm(`真机${armSide === 'left' ? '左臂' : '右臂'}将${action}。${handPrompt}确认手臂支撑、活动范围和控制权后执行？`)) return;
  const run = {id: null, pointIndex, sending: true, stopping: false};
  taskRun = run;
  viewingSaved = false;
  if (viewer && liveActual && !viewer.checkAngles(liveActual)) current = [...liveActual];
  executionStatus.textContent = '正在校验并提交真机任务…';
  syncControls();
  showPose();
  try {
    const payload = {
      id: taskId, revision, confirm_exclusive: true, confirm_supported: true,
    };
    if (pointIndex !== null) payload.point_index = pointIndex;
    if (commands.length) payload.confirm_hands = true;
    const result = await postJson('/api/arm_action_tasks/execute', payload);
    if (taskRun !== run || run.stopping) return;
    if (!result.success) {
      executionStatus.textContent = result.message || '真机任务未获确认。';
      if (result.phase !== 'unknown') taskRun = null;
    } else {
      run.id = result.command_id;
      executionStatus.textContent = '控制器已接受任务，等待实测与交还结果。';
    }
  } catch {
    executionStatus.textContent = '未收到执行响应，请查看实机状态或停止任务，勿重复提交。';
  } finally {
    run.sending = false;
    syncControls();
    void refreshLive();
  }
}

executeButton.addEventListener('click', () => { void executeTask(); });
executePointButton.addEventListener('click', () => {
  if (executePointButton.disabled) return;
  const index = points.findIndex(point => point.id === selectedId);
  if (index >= 0) void executeTask(index);
});

cancelExecution.addEventListener('click', async () => {
  const run = taskRun;
  if (!run || run.stopping) return;
  run.stopping = true;
  executionStatus.textContent = '正在停止并等待控制权交还…';
  syncControls();
  try {
    const result = await postJson('/api/arm_teach/stop', {});
    if (taskRun !== run) return;
    if (result.success) {
      stopLivePolling();
      showPose();
      executionStatus.textContent = '已停止，控制进程已退出。';
    } else {
      executionStatus.textContent = result.message || '未确认控制权已交还。';
    }
  } catch {
    executionStatus.textContent = '停止响应未确认，请查看实机状态。';
  } finally {
    run.stopping = false;
    syncControls();
    void refreshLive();
  }
});

function updateExecution(process, state) {
  const run = taskRun;
  if (!run || run.sending || run.stopping) return;
  if (run.id !== null && state.command_kind === 'play' && state.command_id === run.id) {
    const result = run.pointIndex === null ? '任务指令已结束' : `第 ${run.pointIndex + 1} 点的指令已结束`;
    if (state.command_phase === 'complete' && state.motion === 'idle' && process?.running === true &&
        state.enabled === true && state.weight >= 0.999) {
      taskRun = null;
      executionStatus.textContent = result + '，点动仍开启。';
      return;
    }
    if (state.command_phase === 'complete' && process?.running === false && state.weight === 0) {
      stopLivePolling();
      executionStatus.textContent = result + '，手臂控制已交还。';
      return;
    }
    if (process?.running) {
      const pointIndex = run.pointIndex ?? state.point_index;
      executionStatus.textContent = state.motion === 'handback'
        ? '正在交还手臂控制…'
        : `真机任务执行中${Number.isInteger(pointIndex) ? ' · 点位 ' + (pointIndex + 1) : ''}。`;
      return;
    }
  }
  if (process?.running === false) {
    stopLivePolling();
    executionStatus.textContent = '控制进程已退出，任务未确认完成。';
  }
}

async function syncTeachSide() {
  if (mode !== 'live') return true;
  for (let attempt = 0; attempt < 40; attempt++) {
    try {
      const data = await (await fetch('/api/status')).json();
      const process = data.arm_teach?.process;
      if (process?.running && process.state?.side === armSide) {
        await refreshLive();
        return true;
      }
      if (process?.running) {
        const result = await postJson('/api/arm_teach/command', {command: 'side ' + armSide});
        if (!result.success && attempt > 15) status.textContent = result.message || '切换手臂失败。';
      }
    } catch (error) {}
    await new Promise(resolve => setTimeout(resolve, 100));
  }
  status.textContent = '示教臂尚未切换完成。';
  return false;
}

async function refreshLive() {
  if (mode !== 'live') return;
  let data;
  try {
    data = await (await fetch('/api/status')).json();
  } catch (error) {
    jogReady = false;
    freshActual = false;
    actualIdle = false;
    jogBlock = '实机状态读取失败。';
    status.textContent = jogBlock;
    syncControls();
    showPose();
    return;
  }
  if (mode !== 'live') return;
  executionAvailable = data.arm_teach?.arm_task_execution_available === true;
  const process = data.arm_teach?.process;
  const state = process?.state || {};
  liveOutputEnabled = process?.running === true && (state.enabled === true || process.enabled === true);
  const actual = Array.isArray(state.actual) && state.actual.length === 7 ? state.actual.map(Number) : null;
  const target = Array.isArray(state.target) && state.target.length === 7 ? state.target.map(Number) : null;
  const numbersOk = values => values && values.every(Number.isFinite);
  const sideOk = state.side === armSide;
  const fresh = process?.running === true && Number.isFinite(state.state_age) && state.state_age <= 0.1 &&
    numbersOk(actual) && numbersOk(target) && sideOk;
  freshActual = Boolean(fresh);
  actualIdle = Boolean(fresh && state.motion === 'idle' && state.command_phase !== 'accepted');
  actualExpiresAt = fresh ? performance.now() + Math.max(0, 100 - state.state_age * 1000) : 0;
  liveActual = fresh ? actual : null;
  liveTarget = fresh ? target : null;
  jogReady = Boolean(fresh && state.enabled === true && state.weight >= 0.999 &&
    state.motion === 'idle' && state.command_phase !== 'accepted');
  jogBlock = !process?.running ? '示教进程未运行。' :
    !state.actual ? '正在等待手臂状态。' :
    !sideOk ? '控制进程尚未选中' + (armSide === 'left' ? '左臂' : '右臂') + '，已锁定点动。' :
    !fresh ? '等待有效的关节反馈。' :
    state.enabled !== true ? '当前只读。确认下方两项安全条件后点击「启用点动」。' :
    !(state.weight >= 0.999) ? '正在接管手臂，请等待。' :
    !jogReady ? '等待当前动作完成。' : '';
  const measuredProblem = fresh && viewer && !viewingSaved ? viewer.checkAngles(actual) : null;
  if (fresh && !viewingSaved && !measuredProblem) {
    current = actual.slice();
  }
  if (heldStatus && state.seq != null && state.seq === seenSeq) status.textContent = heldStatus;
  else if (!viewingSaved) {
    heldStatus = '';
    seenSeq = state.seq;
    if (measuredProblem) status.textContent = '模型无法显示当前实测姿态：' + measuredProblem;
    else if (jogBlock) status.textContent = jogBlock;
    else status.textContent = '模型跟随实测角。目标与实测可能不同。';
  }
  updateExecution(process, state);
  syncControls();
  showPose();
}

async function liveJog(index, direction) {
  if (taskRun || jogBusy || !jogReady || viewingSaved || !viewer || !liveTarget || !liveActual) {
    status.textContent = viewingSaved ? '正在查看点位，不会驱动机器人。' : '当前不能点动，未发送。';
    return;
  }
  const candidate = liveTarget.slice();
  const [lower, upper] = viewer.limits[index];
  candidate[index] = Math.max(lower, Math.min(upper, Number((candidate[index] + direction * 0.05).toFixed(6))));
  if (viewer.checkAngles(liveActual) == null) {
    const problem = viewer.checkTransition(liveActual, candidate);
    if (problem) {
      heldStatus = problem;
      seenSeq = null;
      status.textContent = problem;
      return;
    }
  }
  const seqAtClick = seenSeq;
  jogBusy = true;
  syncControls();
  showPose();
  try {
    const result = await postJson('/api/arm_teach/command', {
      command: `jog ${armSide} ${index + 1} ${direction < 0 ? '-' : '+'}`,
      expected_target: liveTarget,
    });
    heldStatus = result.message || (result.success ? '点动已接受。' : '点动未发送。');
    seenSeq = seqAtClick;
    status.textContent = heldStatus;
    if (result.success) viewingSaved = false;
  } catch (error) {
    heldStatus = '点动请求失败，模型未改动。';
    seenSeq = null;
    status.textContent = heldStatus;
  } finally {
    jogBusy = false;
    syncControls();
    showPose();
    void refreshLive();
  }
}

syncRead.addEventListener('click', async () => {
  if (liveRequestInFlight || closing) return;
  stopPlayback();
  if (document.body.dataset.uiOnly === 'true') {
    syncMode.textContent = '当前页面不会驱动机器人';
    status.textContent = '当前是离线预览，不会驱动机器人。';
    return;
  }
  liveRequestInFlight = true;
  syncControls();
  syncRead.textContent = '正在读取…';
  syncMode.textContent = '正在读取实机…';
  status.textContent = '正在读取实机…';
  try {
    const result = await postJson('/api/arm_teach/start', {});
    if (!result.success) {
      syncMode.textContent = '读取失败';
      status.textContent = result.message || '未能读取实机。';
      return;
    }
    mode = 'live';
    viewingSaved = false;
    footNote.textContent = '实机同步 · 模型跟随实测角';
    liveTimer = window.setInterval(() => { void refreshLive(); }, 200);
    await refreshLive();
    if (!await syncTeachSide()) return;
  } catch (error) {
    syncMode.textContent = '读取失败';
    status.textContent = '读取实机失败。';
  } finally {
    liveRequestInFlight = false;
    syncRead.textContent = '读取实机';
    const note = status.textContent;
    syncControls();
    if (mode !== 'live' && note) syncMode.textContent = note;
  }
});

syncEnable.addEventListener('click', async () => {
  if (liveOutputEnabled && !syncEnable.disabled) {
    if (taskRun) {
      cancelExecution.click();
      return;
    }
    stopPlayback();
    liveRequestInFlight = true;
    syncControls();
    status.textContent = '正在关闭点动并交还手臂控制…';
    try {
      const result = await postJson('/api/arm_teach/stop', {});
      if (!result.success) {
        status.textContent = result.message || '未确认控制权已交还。';
        return;
      }
      stopLivePolling();
      showPose();
      status.textContent = '点动已关闭，手臂控制进程已退出。';
    } catch {
      status.textContent = '关闭响应未确认，请查看实机状态。';
    } finally {
      liveRequestInFlight = false;
      syncControls();
    }
    return;
  }
  if (controlMode() !== 'robot' || mode !== 'live' || playback || liveRequestInFlight || closing) return;
  if (!confirmExclusive.checked || !confirmSupported.checked) {
    status.textContent = '启用前需要确认独占和支撑。';
    return;
  }
  liveRequestInFlight = true;
  syncControls();
  try {
    const result = await postJson('/api/arm_teach/command', {
      command: 'enable',
      confirm_exclusive: true,
      confirm_supported: true,
    });
    heldStatus = result.message || '';
    seenSeq = null;
    status.textContent = heldStatus;
    if (result.success) {
      await refreshLive();
      await syncTeachSide();
    }
  } catch (error) {
    status.textContent = '启用请求失败，未改动模型。';
  } finally {
    liveRequestInFlight = false;
    syncControls();
  }
});

syncFollow.addEventListener('click', () => {
  stopPlayback();
  viewingSaved = false;
  void refreshLive();
});

confirmExclusive.addEventListener('change', syncControls);
confirmSupported.addEventListener('change', syncControls);
new MutationObserver(syncControls).observe(document.body, {attributes: true, attributeFilter: ['data-ui-only']});

async function openDialog() {
  if (!dialog.open) {
    dialogTitle.textContent = taskId === null ? '新建动作任务' : '编辑动作任务';
    executionStatus.textContent = '';
    dialog.showModal();
  }
  await loadViewer();
}

async function loadViewer() {
  const opening = ++session;
  viewer?.dispose();
  viewer = null;
  selectedId = null;
  draggedId = null;
  status.textContent = '正在加载 H1-2 模型…';
  renderPoints();
  showPose();
  const viewport = document.createElement('div');
  viewport.className = 'arm-preview-viewport';
  model.replaceChildren(viewport);
  try {
    const loaded = await createArmViewer(viewport, armSide);
    if (opening !== session || !dialog.open) {
      loaded.dispose();
      return;
    }
    viewer = loaded;
    current = [...viewer.initialAngles];
    showPose();
    syncControls();
    status.textContent = '';
  } catch (error) {
    if (opening !== session || !dialog.open) return;
    viewer?.dispose();
    viewer = null;
    model.replaceChildren();
    showPose();
    status.textContent = 'H1-2 模型加载失败，请关闭后重试。';
    console.error('Arm preview failed', error);
  }
}

open.addEventListener('click', async () => {
  if (dialog.open || saving || loading || closing) return;
  if (dirty && !confirm('当前草稿尚未保存，新建任务会丢弃草稿。继续吗？')) {
    await openDialog();
    return;
  }
  taskId = null; revision = null; points = []; taskName.value = ''; dirty = false;
  armSide = 'right';
  if (armSideSelect) armSideSelect.value = armSide;
  await openDialog();
});

async function switchArmSide(next) {
  if (next !== 'left' && next !== 'right') return;
  if (next === armSide) return;
  if (points.length) {
    armSideSelect.value = armSide;
    status.textContent = '已有点位时不能切换手臂，请先清空或保存后新建。';
    return;
  }
  const previous = armSide;
  jogReady = false;
  freshActual = false;
  armSide = next;
  syncControls();
  showPose();
  if (mode === 'live' && !await syncTeachSide()) {
    armSide = previous;
    armSideSelect.value = previous;
    return;
  }
  await openDialog();
}

armSideSelect?.addEventListener('change', () => { void switchArmSide(armSideSelect.value); });

record.addEventListener('click', () => {
  if (!viewer || playback) return;
  if (points.length >= 64) {
    status.textContent = '每个任务最多记录 64 个点位。';
    return;
  }
  const pose = mode === 'live' ? liveActual : current;
  if (!pose || (mode === 'live' && !freshActual)) {
    status.textContent = '没有新鲜实测角，不能记录。';
    return;
  }
  const problem = viewer.checkAngles(pose);
  if (problem) {
    status.textContent = problem;
    return;
  }
  const id = ++pointSerial;
  points.push({id, name: '点位 ' + (points.length + 1), joints: [...pose], duration: 1, source: mode === 'live' ? 'measured' : 'offline'});
  changed();
  selectedId = id;
  viewingSaved = false;
  renderPoints();
  syncControls();
  status.textContent = mode === 'live' ? '已记录当前实测为点位 ' + id : '已记录点位 ' + id;
});

updatePoint.addEventListener('click', async () => {
  if (updatePoint.disabled || saving || loading || closing || taskRun || playback || liveRequestInFlight || jogBusy) return;
  const point = points.find(item => item.id === selectedId);
  if (!point || !viewer) return;
  if (mode === 'live' && performance.now() > actualExpiresAt) {
    const editingSession = session;
    await refreshLive();
    if (session !== editingSession || !dialog.open || mode !== 'live' || selectedId !== point.id ||
        !points.includes(point) || updatePoint.disabled) return;
  }
  if (mode === 'live' && (!freshActual || !actualIdle || viewingSaved || performance.now() > actualExpiresAt)) {
    status.textContent = '请跟随实机并等待新鲜、空闲的实测状态后更新。';
    void refreshLive();
    return;
  }
  const pose = mode === 'live' ? liveActual : current;
  const problem = pose && viewer.checkAngles(pose);
  if (!pose || problem) {
    status.textContent = problem || '当前姿态不可用，未更新点位。';
    return;
  }
  point.joints = [...pose];
  point.source = mode === 'live' ? 'measured' : 'offline';
  changed();
  status.textContent = '已更新选中点，保存任务后生效。';
});

deletePoint.addEventListener('click', () => {
  if (deletePoint.disabled || saving || loading || closing || taskRun || playback || liveRequestInFlight || jogBusy) return;
  const index = points.findIndex(point => point.id === selectedId);
  if (index < 0) return;
  points.splice(index, 1);
  selectedId = null;
  changed();
  renderPoints();
  status.textContent = '已删除选中点，保存任务后生效。';
});

async function closeDialog() {
  if (closing || saving || loading) return;
  if (liveRequestInFlight) {
    status.textContent = '实机请求尚未结束，请等待状态更新后关闭。';
    return;
  }
  if (dirty && !confirm('任务尚未保存，关闭后草稿仍保留在当前页面。关闭吗？')) return;
  stopPlayback();
  closing = true;
  close.disabled = true;
  if (mode === 'live' && controlMode() === 'robot') {
    status.textContent = '正在交还手臂控制…';
    try {
      const result = await postJson('/api/arm_teach/stop', {});
      if (!result.success && !String(result.message || '').includes('未运行')) {
        status.textContent = result.message || '交还未完成，请使用页面上的交还按钮。';
        closing = false;
        close.disabled = false;
        return;
      }
    } catch (error) {
      status.textContent = '交还请求失败，请使用页面上的交还按钮。';
      closing = false;
      close.disabled = false;
      return;
    }
  }
  stopLivePolling();
  closing = false;
  close.disabled = false;
  dialog.close();
}

close.addEventListener('click', () => { void closeDialog(); });
dialog.addEventListener('cancel', event => {
  event.preventDefault();
  void closeDialog();
});
dialog.addEventListener('close', () => {
  if (dialog.open) return;
  session++;
  viewer?.dispose();
  viewer = null;
  model.replaceChildren();
});

syncControls();
showPose();
void refreshTasks();
