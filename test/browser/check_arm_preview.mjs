// Run with Chrome on 19333 and a UI-only server (localhost:18765 by default).
import assert from 'node:assert/strict';
import {writeFile} from 'node:fs/promises';
import {setTimeout as delay} from 'node:timers/promises';

const origin = new URL(process.env.H1_ARM_PREVIEW_ORIGIN || 'http://127.0.0.1:18765').origin;
const debug = process.env.H1_ARM_PREVIEW_DEBUG || 'http://127.0.0.1:19333';
// Enable only against UI-only with a disposable workspace.
const testTaskSave = process.env.H1_ARM_TASKS === '1';
const target = await (await fetch(debug + '/json/new?about:blank', {method: 'PUT'})).json();
const socket = new WebSocket(target.webSocketDebuggerUrl);
await new Promise((resolve, reject) => {
  socket.addEventListener('open', resolve, {once: true});
  socket.addEventListener('error', reject, {once: true});
});

let sequence = 0;
let failModel = false;
let failTaskSave = false;
let discardDraft = false;
let fakeHardware = null;
let executeCalls = 0;
let readCalls = 0;
let enableCalls = 0;
let handbackCalls = 0;
let jogCalls = 0;
let lastExecutePayload = null;
let lastDialog = '';
const pending = new Map();
const exceptions = [];
const forbidden = [];
function cdp(method, params = {}) {
  return new Promise((resolve, reject) => {
    const id = ++sequence;
    pending.set(id, {resolve, reject});
    socket.send(JSON.stringify({id, method, params}));
  });
}

function stubJson(requestId, value, responseCode = 200) {
  return cdp('Fetch.fulfillRequest', {
    requestId, responseCode,
    responseHeaders: [{name: 'Content-Type', value: 'application/json'}],
    body: Buffer.from(JSON.stringify(value)).toString('base64'),
  });
}

socket.addEventListener('message', ({data}) => {
  const event = JSON.parse(data);
  if (event.id) {
    const callback = pending.get(event.id);
    pending.delete(event.id);
    if (event.error) callback.reject(new Error(JSON.stringify(event.error)));
    else callback.resolve(event.result);
  } else if (event.method === 'Runtime.exceptionThrown') {
    exceptions.push(event.params.exceptionDetails);
  } else if (event.method === 'Network.webSocketCreated') {
    forbidden.push(event.params.url);
  } else if (event.method === 'Page.javascriptDialogOpening') {
    lastDialog = event.params.message;
    if (!discardDraft) forbidden.push('Unexpected dialog: ' + event.params.message);
    void cdp('Page.handleJavaScriptDialog', {accept: discardDraft});
  } else if (event.method === 'Fetch.requestPaused') {
    const {requestId, request} = event.params;
    const url = new URL(request.url);
    if (fakeHardware && url.origin === origin) {
      if (request.method === 'GET' && url.pathname === '/api/status') {
        void stubJson(requestId, fakeHardware);
        return;
      }
      if (request.method === 'POST' && url.pathname === '/api/arm_teach/start') {
        readCalls++;
        void stubJson(requestId, {success: true});
        return;
      }
      if (request.method === 'POST' && url.pathname === '/api/arm_teach/command') {
        const {command, expected_target} = JSON.parse(request.postData);
        const state = fakeHardware.arm_teach.process.state;
        if (command === 'enable') {
          enableCalls++;
          Object.assign(state, {enabled: true, weight: 1, side: 'right'});
        } else if (command === 'side left' || command === 'side right') {
          state.side = command.slice(5);
        } else {
          const side = jogCalls === 0 ? 'right' : 'left';
          assert.equal(state.side, side);
          assert.equal(command, 'jog ' + side + ' 4 +');
          assert.deepEqual(expected_target, state.target);
          jogCalls++;
          const pose = [...state.actual];
          pose[3] = 0.05;
          Object.assign(state, {actual: pose, target: pose, seq: state.seq + 1,
            command_kind: 'jog', command_phase: 'complete', motion: 'idle'});
        }
        void stubJson(requestId, {success: true});
        return;
      }
      if (request.method === 'POST' && url.pathname === '/api/arm_teach/stop') {
        handbackCalls++;
        fakeHardware.arm_teach.process.running = false;
        Object.assign(fakeHardware.arm_teach.process.state, {enabled: false, weight: 0});
        void stubJson(requestId, {success: true});
        return;
      }
      if (request.method === 'POST' && url.pathname === '/api/arm_action_tasks/execute') {
        executeCalls++;
        lastExecutePayload = JSON.parse(request.postData);
        assert.match(lastExecutePayload.id, /^[0-9a-f]{32}$/);
        void stubJson(requestId, {success: true, phase: 'accepted', command_id: 6 + executeCalls});
        return;
      }
    }
    const localRead = request.method === 'GET' && url.origin === origin;
    const taskSave = testTaskSave && request.method === 'POST' && url.origin === origin &&
      url.pathname === '/api/arm_action_tasks';
    if (!localRead && !taskSave) forbidden.push(request.method + ' ' + request.url);
    if (taskSave && failTaskSave) {
      void stubJson(requestId, {success: false, message: '测试保存失败'}, 500);
    } else if ((!localRead && !taskSave) || (failModel && url.pathname.endsWith('/model/h1_2.urdf'))) {
      void cdp('Fetch.failRequest', {requestId, errorReason: 'BlockedByClient'});
    } else {
      void cdp('Fetch.continueRequest', {requestId});
    }
  }
});

async function evaluate(expression) {
  const response = await cdp('Runtime.evaluate', {expression, returnByValue: true});
  assert.equal(response.exceptionDetails, undefined, JSON.stringify(response.exceptionDetails));
  return response.result.value;
}

async function until(expression) {
  for (let attempt = 0; attempt < 120; attempt++) {
    if (await evaluate(expression)) return;
    await delay(100);
  }
  throw new Error('Timed out: ' + expression);
}

function modelBounds() {
  return evaluate(`(() => {
    const {x, y, width, height} = document.querySelector('#arm-preview-model canvas').getBoundingClientRect();
    return {x, y, width, height};
  })()`);
}

async function imageOfModel() {
  const bounds = await modelBounds();
  const {data} = await cdp('Page.captureScreenshot', {format: 'png', clip: {...bounds, scale: 1}});
  return data;
}

const dialog = 'document.querySelector("#arm-preview-dialog")';
const open = 'document.querySelector("#arm-preview-open").click()';
const record = 'document.querySelector("#arm-preview-record")';
const rows = 'document.querySelectorAll(".arm-preview-joint")';
const angles = `Array.from(${rows}, row => Number(row.querySelector("output").textContent))`;
const points = 'document.querySelectorAll("#arm-preview-points li")';
const handValues = `Array.from(${points}, row => Array.from(row.querySelectorAll('.arm-preview-hands select'), select => select.value))`;
const allZero = Array(7).fill(0);
const taskName = 'document.querySelector("#arm-preview-task-name")';
const save = 'document.querySelector("#arm-preview-save")';
const play = 'document.querySelector("#arm-preview-play")';
const stop = 'document.querySelector("#arm-preview-stop")';
const savedName = '开门预览-' + Date.now();
const savedTask = `Array.from(document.querySelectorAll("#arm-preview-tasks button")).find(button => button.textContent.includes(${JSON.stringify(savedName)}))`;
const status = 'document.querySelector("#arm-preview-status").textContent';

async function checkSevenAxes() {
  for (let index = 0; index < 7; index++) {
    const buttons = `${rows}[${index}].querySelectorAll("button")`;
    await evaluate(`${buttons}[1].click()`);
    const expected = [...allZero];
    expected[index] = 0.05;
    assert.deepEqual(await evaluate(angles), expected);
    await evaluate(`${buttons}[0].click()`);
    assert.deepEqual(await evaluate(angles), allZero);
  }
}

try {
  await cdp('Runtime.enable');
  await cdp('Page.enable');
  await cdp('Network.enable');
  await cdp('Network.setCacheDisabled', {cacheDisabled: true});
  await cdp('Fetch.enable', {patterns: [{urlPattern: '*'}]});
  await cdp('Emulation.setDeviceMetricsOverride', {
    width: 1440, height: 1040, deviceScaleFactor: 1, mobile: false,
  });
  await cdp('Page.navigate', {url: origin + '/'});
  await until(`${rows}.length === 7`);
  assert.equal(await evaluate('document.querySelector("#arm_teach_panel .panel-head").textContent.includes("手臂动作")'), true);
  assert.equal(await evaluate('document.querySelector("#arm-preview-open").textContent.includes("新建任务")'), true);
  assert.equal(await evaluate('document.querySelector("#arm-preview-live, #arm_teach_start, #arm_teach_enable, #arm_action_create") === null'), true);
  assert.equal(await evaluate('document.querySelector("#arm_teach_stop")?.hidden'), true);
  assert.equal(await evaluate(`(() => {
    const previous = latestStatus;
    const stop = document.querySelector('#arm_teach_stop');
    latestStatus = {...previous, arm_teach: {process: {running: true}}};
    updateArmTeachControls();
    const visible = !stop.hidden;
    latestStatus = {...previous, arm_teach: {process: {running: false}}};
    updateArmTeachControls();
    latestStatus = previous;
    return visible && stop.hidden;
  })()`), true, 'handback is only visible for an existing session');
  await evaluate(open);
  await until(`!${record}.disabled && document.querySelector("#arm-preview-model canvas")?.width > 0`);
  await until('document.body.dataset.uiOnly === "true"');
  await evaluate('document.querySelector("#arm-preview-sync-read").click()');
  assert.equal(await evaluate('document.querySelector("#arm-preview-status").textContent.includes("不会驱动机器人")'), true);
  assert.deepEqual(await evaluate(angles), allZero);
  await evaluate(`document.querySelector("#arm-preview-side").value = "left"; document.querySelector("#arm-preview-side").dispatchEvent(new Event("change"))`);
  await until(`!${record}.disabled && document.querySelector("#arm-preview-model canvas")?.width > 0`);
  assert.equal(await evaluate('document.querySelector("#arm-preview-side").value'), 'left');
  assert.deepEqual(await evaluate(angles), allZero);
  await checkSevenAxes();
  await evaluate(`document.querySelector("#arm-preview-side").value = "right"; document.querySelector("#arm-preview-side").dispatchEvent(new Event("change"))`);
  await until(`!${record}.disabled && document.querySelector("#arm-preview-model canvas")?.width > 0`);
  assert.equal(await evaluate('document.querySelector("#arm-preview-side").value'), 'right');
  if (process.env.H1_ARM_PREVIEW_SCREENSHOT) {
    const {data} = await cdp('Page.captureScreenshot', {format: 'png'});
    await writeFile(process.env.H1_ARM_PREVIEW_SCREENSHOT, Buffer.from(data, 'base64'));
  }
  const neutralImage = await imageOfModel();
  await checkSevenAxes();
  assert.equal(await evaluate('document.querySelector("#arm-preview-task-name").value'), '');
  await evaluate(`${taskName}.value="开门任务"; ${taskName}.dispatchEvent(new Event("input"))`);
  await evaluate(`${record}.click(); ${rows}[3].querySelectorAll("button")[1].click(); ${record}.click()`);
  assert.deepEqual(await evaluate(handValues), [['none', 'none'], ['none', 'none']]);
  if (testTaskSave) assert.ok(await evaluate(`${points}[0].querySelector("input").offsetWidth >= 60`));
  assert.equal(await evaluate('document.querySelector("#arm-preview-task-name").value'), '开门任务');
  await evaluate(`${taskName}.value=${JSON.stringify(savedName)}; ${taskName}.dispatchEvent(new Event("input"))`);
  assert.equal(await evaluate(`${taskName}.value`), savedName);
  await delay(150);
  assert.notEqual(await imageOfModel(), neutralImage, 'elbow adjustment should change rendered pixels');
  await evaluate(`(() => {
    const first = ${points}[0];
    const name = first.querySelector("input");
    name.value = "起始";
    for (const [i, values] of [['open', 'fist'], ['none', 'release']].entries()) {
      ${points}[i].querySelectorAll('.arm-preview-hands select').forEach((select, side) => {
        select.value = values[side];
        select.dispatchEvent(new Event('change'));
      });
    }
    name.dispatchEvent(new Event("input"));
    const dataTransfer = new DataTransfer();
    first.querySelector(".arm-preview-handle").dispatchEvent(new DragEvent("dragstart", {dataTransfer}));
    ${points}[1].dispatchEvent(new DragEvent("drop", {dataTransfer, cancelable: true}));
  })()`);
  assert.deepEqual(await evaluate(`Array.from(${points}, row => row.querySelector("input").value)`), ['点位 2', '起始']);
  await evaluate(`${points}[1].querySelector(".arm-preview-select").click()`);
  assert.deepEqual(await evaluate(angles), allZero);
  await evaluate(`${points}[0].querySelector(".arm-preview-select").click()`);
  assert.equal((await evaluate(angles))[3], 0.05);
  assert.deepEqual(await evaluate(handValues), [['none', 'release'], ['open', 'fist']]);
  const beforeZoom = await imageOfModel();
  const bounds = await modelBounds();
  await cdp('Input.dispatchMouseEvent', {
    type: 'mouseWheel', x: bounds.x + bounds.width / 2, y: bounds.y + bounds.height / 2,
    deltaX: 0, deltaY: -100,
  });
  await delay(250);
  assert.notEqual(await imageOfModel(), beforeZoom, 'zoom should change rendered pixels');
  assert.equal((await evaluate(angles))[3], 0.05, 'zoom should preserve joint angles');

  await evaluate(`${points}[1].querySelector(".arm-preview-select").click()`);
  const yawPlus = `${rows}[2].querySelectorAll("button")[1]`;
  let rejected = false;
  for (let attempt = 0; attempt < 20; attempt++) {
    const before = await evaluate(angles);
    await evaluate(`${yawPlus}.click()`);
    if ((await evaluate(status)).includes('碰撞')) {
      assert.deepEqual(await evaluate(angles), before, 'collision should leave the pose unchanged');
      assert.ok(before[2] > 0, 'harmless yaw steps should still work');
      rejected = true;
      break;
    }
  }
  assert.equal(rejected, true, 'yaw toward torso should be blocked before one radian');
  assert.equal(await evaluate(`${points}.length`), 2);

  await evaluate(`${points}[1].querySelector(".arm-preview-select").click()`);
  const wristPlus = `${rows}[5].querySelectorAll("button")[1]`;
  await evaluate(`for (let click = 0; click < 12; click++) ${wristPlus}.click()`);
  assert.equal((await evaluate(angles))[5], 0.4625, 'wrist pitch should stop at its exact URDF limit');
  assert.equal(await evaluate(`${wristPlus}.disabled`), true);

  if (testTaskSave) {
    const duration = `${points}[1].querySelector('input[type="number"]')`;
    await evaluate(`${duration}.value="1.5"; ${duration}.dispatchEvent(new Event("input")); ${duration}.dispatchEvent(new Event("change"))`);
    failTaskSave = true;
    await evaluate(`${save}.click()`);
    await until(`${status}.includes("测试保存失败")`);
    assert.equal(await evaluate(`${taskName}.value`), savedName);
    assert.equal(await evaluate(`${points}.length`), 2);
    failTaskSave = false;
    await evaluate(`${save}.click()`);
    await until(`Boolean(${savedTask})`);
    await cdp('Page.navigate', {url: origin + '/'});
    await until(`Boolean(${savedTask})`);
    await evaluate(`${savedTask}.click()`);
    await until(`${dialog}.open && !${play}.disabled && ${points}.length === 2`);
    assert.equal(await evaluate(`${taskName}.value`), savedName);
    assert.deepEqual(await evaluate(`Array.from(${points}, row => row.querySelector("input").value)`), ['点位 2', '起始']);
    assert.equal(await evaluate(`${duration}.value`), '1.5');
    assert.deepEqual(await evaluate(handValues), [['none', 'release'], ['open', 'fist']]);
    await evaluate(`${play}.click()`);
    await until(`!${stop}.disabled`);
    assert.equal(await evaluate(`(${angles})[3] > 0`), true);
    await evaluate(`${stop}.click()`);
    const stopped = await evaluate(angles);
    await delay(200);
    assert.deepEqual(await evaluate(angles), stopped);
    await evaluate(`${play}.click()`);
    await until(`!${stop}.disabled`);
    await until(`${stop}.disabled`);
    assert.deepEqual(await evaluate(angles), allZero);
    const execute = 'document.querySelector("#arm-preview-execute")';
    const executePoint = 'document.querySelector("#arm-preview-execute-point")';
    const execution = 'document.querySelector("#arm-preview-execution-status").textContent';
    const toggleJog = 'document.querySelector("#arm-preview-sync-enable")';
    const updatePoint = 'document.querySelector("#arm-preview-update-point")';
    const deletePoint = 'document.querySelector("#arm-preview-delete-point")';
    assert.equal(await evaluate(`${execute}.disabled`), true, 'UI-only denies hardware execution');
    assert.equal(await evaluate(`${executePoint}.disabled`), true, 'UI-only denies waypoint execution');
    fakeHardware = await (await fetch(origin + '/api/status')).json();
    fakeHardware.arm_teach = {arm_task_execution_available: true, process: {
      running: true, state: {actual: allZero, target: allZero, enabled: false, weight: 0,
        state_age: 0.01, motion: 'idle', seq: 1},
    }};
    await evaluate(`document.body.dataset.uiOnly = "false";
      document.querySelector("#arm-preview-confirm-exclusive").click();
      document.querySelector("#arm-preview-confirm-supported").click();
      document.querySelector("#arm-preview-sync-read").click()`);
    await until(`!${toggleJog}.disabled`);
    assert.equal(await evaluate(`${toggleJog}.textContent`), '启用点动');
    await evaluate(`${toggleJog}.click()`);
    await until(`!${execute}.disabled && ${toggleJog}.textContent.includes("关闭点动")`);
    assert.equal(await evaluate(`${executePoint}.disabled`), true, 'a waypoint must be selected');
    await evaluate(`${points}[1].querySelector(".arm-preview-select").click()`);
    assert.equal(executeCalls, 0, 'selecting a waypoint only previews it');
    assert.equal(await evaluate(`${executePoint}.textContent`), '到第 2 点');
    assert.equal(await evaluate(`${executePoint}.disabled`), false);
    discardDraft = true;
    await evaluate(`${executePoint}.click()`);
    discardDraft = false;
    await until(`${execution}.includes("已接受")`);
    assert.equal(await evaluate(`${execute}.disabled`), true);
    assert.equal(executeCalls, 1);
    assert.equal(lastExecutePayload.point_index, 1);
    assert.equal(lastExecutePayload.confirm_hands, true);
    assert.match(lastDialog, /左手张开、右手握拳/);
    assert.match(lastDialog, /双手净空且无其他手控程序/);
    assert.doesNotMatch(lastDialog, /右手松开/);
    assert.equal(await evaluate(`Array.from(document.querySelectorAll('.arm-preview-hands select')).every(s => s.disabled)`), true);
    fakeHardware.arm_teach.process.state = {
      ...fakeHardware.arm_teach.process.state, seq: 2, command_kind: 'play',
      command_id: 7, point_index: 0, command_phase: 'accepted', motion: 'moving',
    };
    await until(`${execution}.includes("执行中") && ${execution}.includes("点位 2")`);
    fakeHardware.arm_teach.process.state = {
      ...fakeHardware.arm_teach.process.state, seq: 3, command_phase: 'complete', motion: 'idle',
    };
    await until(`${execution}.includes("第 2 点的指令已结束") && !${execute}.disabled`);
    assert.equal(await evaluate(`${toggleJog}.textContent`), '关闭点动并交还');
    assert.equal(handbackCalls, 0);
    assert.equal(await evaluate(`${points}[1].querySelector(".arm-preview-select").getAttribute("aria-current")`), 'true');
    const savedId = lastExecutePayload.id;
    const readTask = async () => (await (await fetch(origin + '/api/arm_action_tasks/' + savedId)).json()).task;
    assert.equal((await readTask()).points[1].joints[3], 0);
    await evaluate(`${rows}[3].querySelectorAll("button")[1].click()`);
    await until(`(${angles})[3] === 0.05 && !${updatePoint}.disabled`);
    await evaluate(`${updatePoint}.click()`);
    await until(`${execute}.disabled`);
    assert.equal(await evaluate(`${points}.length`), 2, 'updating must not append a point');
    assert.equal(await evaluate(`${execute}.disabled`), true, 'save the update before running');
    assert.equal((await readTask()).points[1].joints[3], 0, 'unsaved update remains in draft');
    await evaluate(`${save}.click()`);
    await until(`!${execute}.disabled`);
    const updated = await readTask();
    assert.deepEqual(updated.points.map(point => point.name), ['点位 2', '起始']);
    assert.equal(updated.points[1].duration, 1.5);
    assert.equal(updated.points[1].joints[3], 0.05);
    assert.equal(updated.points[1].source, 'measured');
    assert.equal(updated.points[1].left_hand, 'open');
    assert.equal(updated.points[1].right_hand, 'fist');
    assert.equal(updated.points[0].right_hand, 'release');
    discardDraft = true;
    await evaluate(`${execute}.click()`);
    discardDraft = false;
    await until(`${execution}.includes("已接受")`);
    assert.equal(executeCalls, 2);
    assert.equal('point_index' in lastExecutePayload, false);
    assert.equal(lastExecutePayload.confirm_hands, true);
    assert.match(lastDialog, /右手松开/);
    assert.equal(readCalls, 1);
    assert.equal(enableCalls, 1);
    fakeHardware.arm_teach.process.state = {
      ...fakeHardware.arm_teach.process.state, seq: 4, command_id: 8,
      command_kind: 'play', command_phase: 'complete', motion: 'idle',
    };
    await until(`${execution}.includes("任务指令已结束") && !${execute}.disabled`);
    assert.equal(handbackCalls, 0);
    await evaluate(`${points}[0].querySelector(".arm-preview-select").click()`);
    assert.equal(await evaluate(`${deletePoint}.disabled`), false);
    await evaluate(`${deletePoint}.click()`);
    assert.equal(await evaluate(`${points}.length`), 1);
    assert.equal((await readTask()).points.length, 2, 'unsaved delete remains in draft');
    await evaluate(`${save}.click()`);
    await until(`!${execute}.disabled`);
    assert.deepEqual((await readTask()).points, [updated.points[1]]);
    assert.equal(executeCalls, 2);
    assert.equal(jogCalls, 1);
    await evaluate(`${toggleJog}.click()`);
    await until(`${status}.includes("点动已关闭")`);
    assert.equal(handbackCalls, 1);
    assert.equal(await evaluate(`${execute}.disabled`), true);
    // Start a new left-arm session. Output startup replaces the read-only process.
    await evaluate('document.querySelector("#arm-preview-close").click()');
    await evaluate(open);
    await until(`!${record}.disabled`);
    await evaluate(`document.querySelector("#arm-preview-side").value = "left";
      document.querySelector("#arm-preview-side").dispatchEvent(new Event("change"))`);
    await until(`!${record}.disabled`);
    fakeHardware.arm_teach.process = {running: true, state: {
      actual: allZero, target: allZero, enabled: false, weight: 0, side: 'right',
      state_age: 0.01, motion: 'idle', seq: 1,
    }};
    await evaluate(`document.querySelector("#arm-preview-sync-read").click()`);
    await until(`!${toggleJog}.disabled`);
    assert.equal(fakeHardware.arm_teach.process.state.side, 'left');
    const leftElbow = `${rows}[3].querySelectorAll("button")[1]`;
    const jogHint = 'document.querySelector("#arm-preview-joints").previousElementSibling.textContent';
    await until(`${leftElbow}.disabled && ${jogHint}.includes("当前只读")`);
    await evaluate(`${toggleJog}.click()`);
    await until(`!${toggleJog}.disabled && !${leftElbow}.disabled && ${toggleJog}.textContent.includes("关闭点动")`);
    fakeHardware.arm_teach.process.state.side = 'right';
    await until(`${leftElbow}.disabled && ${jogHint}.includes("尚未选中左臂")`);
    await evaluate(`${leftElbow}.click()`);
    assert.equal(jogCalls, 1);
    fakeHardware.arm_teach.process.state.side = 'left';
    await until(`!${leftElbow}.disabled`);
    await evaluate(`${leftElbow}.click()`);
    await until(`(${angles})[3] === 0.05`);
    assert.equal(jogCalls, 2);
    await evaluate(`${toggleJog}.click()`);
    await until(`${status}.includes("点动已关闭")`);
    assert.equal(handbackCalls, 2);
    fakeHardware = null;
    await evaluate('document.body.dataset.uiOnly = "true"');
  }
  discardDraft = true;
  await evaluate('document.querySelector("#arm-preview-close").click()');
  failModel = true;
  await evaluate(open);
  discardDraft = false;
  await until('document.querySelector("#arm-preview-status").textContent.includes("加载失败")');
  assert.equal(await evaluate('document.querySelector("#arm-preview-task-name").value'), '');
  assert.equal(await evaluate(`${record}.disabled && ${points}.length === 0`), true);
  assert.equal(await evaluate(`${dialog}.open`), true);
  assert.deepEqual(forbidden, []);
  assert.deepEqual(exceptions, []);
  console.log(testTaskSave ?
    'Passed: load/play, edit a reached point after a mocked jog, preserve metadata, delete one point, save both edits, repeat execution and handback. No robot requests.' :
    'Passed: offline editor, seven joint controls, point capture and reorder, self-collision and limits, no control requests.');
} finally {
  socket.close();
  await fetch(debug + '/json/close/' + target.id);
}
