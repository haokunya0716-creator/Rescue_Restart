import { encodeControl, KEY, PERIOD_MS, StatusParser, TIMEOUT_MS } from './protocol.mjs';

const connectButton = document.querySelector('#connect');
const portSelect = document.querySelector('#serial-port');
const refreshPortsButton = document.querySelector('#refresh-ports');
const connectionStatus = document.querySelector('#connection-status');
const driveSpeed = document.querySelector('#drive-speed');
const turnSpeed = document.querySelector('#turn-speed');
const forwardTurnSpeed = document.querySelector('#forward-turn-speed');
const reverseTurnSpeed = document.querySelector('#reverse-turn-speed');
// 旧档位按 rpm 编码，轮径与 STM32 的 WHEEL_DIAMETER 一致。
const CM_PER_SECOND_PER_RPM = Math.PI * 54 / 600;
const LEGACY_MAX_SPEED_CODE = 213;
const LEGACY_MAX_WHEEL_SPEED_CM_S = 60;
const EXTENDED_SPEED_STEP_CM_S = 0.5;
const driveState = document.querySelector('#drive-state');
const keyIndicators = document.querySelectorAll('[data-key]');
const servoButtons = document.querySelectorAll('[data-servo]');
const servoShortcuts = new Map([...servoButtons].map((button) => [button.getAttribute('aria-keyshortcuts'), button]));
const servoAngles = {
  frame: document.querySelector('#frame-angle'),
  pitch: document.querySelector('#pitch-angle'),
};

let link = null;
let heldKeys = 0;
let opening = false;
let loadingPorts = false;

function setText(element, value) {
  if (element.textContent !== value) element.textContent = value;
}

function updateConnectionControls() {
  portSelect.disabled = loadingPorts || Boolean(link) || portSelect.options.length <= 1;
  refreshPortsButton.disabled = loadingPorts || Boolean(link);
  connectButton.disabled = opening || Boolean(link?.closing) || (!link && (loadingPorts || !portSelect.value));
  connectButton.dataset.connected = String(Boolean(link));
  setText(connectButton, link ? '断开串口' : '连接串口');
}

function showConnection(state, label) {
  connectionStatus.dataset.state = state;
  setText(connectionStatus, label);
  updateConnectionControls();
}

async function loadPorts() {
  if (link || loadingPorts) return;
  if (location.protocol !== 'http:') {
    showConnection('idle', '请通过工程的本机服务打开网页');
    return;
  }
  const previous = portSelect.value;
  loadingPorts = true;
  showConnection('waiting', '正在读取串口');
  try {
    const response = await fetch('/ports', { cache: 'no-store' });
    if (!response.ok) throw new Error('无法读取串口列表');
    const devices = await response.json();
    portSelect.replaceChildren(new Option('选择串口', ''));
    for (const { device, description } of devices) {
      const label = description && description !== device ? device + ' · ' + description : device;
      portSelect.add(new Option(label, device));
    }
    portSelect.value = devices.some(({ device }) => device === previous) ? previous : '';
    showConnection('idle', devices.length ? '未连接' : '未找到串口');
  } catch {
    portSelect.replaceChildren(new Option('选择串口', ''));
    showConnection('idle', '无法读取串口列表');
  } finally {
    loadingPorts = false;
    updateConnectionControls();
  }
}

function getMotion(keys) {
  const forward = Number(Boolean(keys & KEY.KeyW)) - Number(Boolean(keys & KEY.KeyS));
  const turn = Number(Boolean(keys & KEY.KeyD)) - Number(Boolean(keys & KEY.KeyA));
  let speed = driveSpeed;
  if (turn !== 0) {
    if (forward > 0) speed = forwardTurnSpeed;
    else if (forward < 0) speed = reverseTurnSpeed;
    else speed = turnSpeed;
  }
  return { forward, turn, speedCode: speed.valueAsNumber };
}

function renderDrive() {
  for (const indicator of keyIndicators) {
    indicator.classList.toggle('is-held', Boolean(heldKeys & Number(indicator.dataset.key)));
  }
  const { forward, turn, speedCode } = getMotion(heldKeys);
  const moving = speedCode > 0 && (forward !== 0 || turn !== 0);
  const direction = `${forward > 0 ? '前进' : forward < 0 ? '后退' : ''}${turn > 0 ? '右转' : turn < 0 ? '左转' : ''}`;
  driveState.dataset.active = String(moving);
  setText(driveState, moving ? direction : '停车');
}

function renderServos(status) {
  const angles = { frame: status?.frameAngle, pitch: status?.pitchAngle };
  for (const [servo, element] of Object.entries(servoAngles)) {
    setText(element, angles[servo] === undefined ? '—' : `目标 ${angles[servo]}°`);
  }
  for (const button of servoButtons) {
    button.disabled = !status?.ready;
    button.setAttribute('aria-pressed', String(angles[button.dataset.servo] === Number(button.dataset.angle)));
  }
}

function forgetInputs(current) {
  heldKeys = 0;
  current.ready = false;
  current.requests.frame = null;
  current.requests.pitch = null;
  renderDrive();
  renderServos(null);
}

function sendControl(current, immediate = false) {
  if (current !== link || current.closing || !current.opened || current.socket.readyState !== WebSocket.OPEN) return;
  if (current.writing) {
    current.flush ||= immediate;
    return;
  }

  const sequence = current.sequence;
  current.sequence = (sequence + 1) & 0xff;
  const frame = current.requests.frame;
  const pitch = current.requests.pitch;
  current.sent[sequence] = { at: performance.now(), frame, pitch };
  const keys = current.ready ? heldKeys : 0;
  const { speedCode } = getMotion(keys);
  const bytes = encodeControl(sequence, keys, speedCode, frame?.command ?? 0, pitch?.command ?? 0);
  current.writing = true;
  current.socket.send(bytes);
}

function handleStatus(current, status) {
  const sent = current.sent[status.sequence];
  const now = performance.now();
  if (current !== link || current.closing || !sent || now - sent.at >= TIMEOUT_MS) return;
  current.sent[status.sequence] = undefined;
  const requestWasMoving = current.ready && heldKeys !== 0;
  current.lastStatus = now;
  current.firstReplyPending = false;

  if (!status.ready) {
    forgetInputs(current);
    showConnection('waiting', '等待停车确认');
    if (requestWasMoving) sendControl(current, true);
    return;
  }
  current.ready = true;
  if (sent.frame === current.requests.frame && sent.frame?.angle === status.frameAngle) current.requests.frame = null;
  if (sent.pitch === current.requests.pitch && sent.pitch?.angle === status.pitchAngle) current.requests.pitch = null;
  showConnection('ready', '手动固件已连接');
  renderServos(status);
}

function refreshControl(current) {
  const now = performance.now();
  if (current.lastStatus !== null && now - current.lastStatus >= TIMEOUT_MS) {
    current.lastStatus = null;
    current.sent.fill(undefined);
    forgetInputs(current);
    showConnection('waiting', '等待无线链路恢复');
  } else if (current.firstReplyPending && now - current.openedAt >= TIMEOUT_MS) {
    current.firstReplyPending = false;
    showConnection('waiting', current.port + ' 已打开，未收到小车回包');
  }
  sendControl(current);
}

function connect() {
  const port = portSelect.value;
  if (link || opening || loadingPorts || !port) return;
  const socket = new WebSocket(`ws://${location.host}/serial?port=${encodeURIComponent(port)}`);
  socket.binaryType = 'arraybuffer';
  const parser = new StatusParser();
  const current = {
    socket,
    port,
    opened: false,
    sequence: 0,
    ready: false,
    closing: false,
    writing: false,
    flush: false,
    sent: new Array(256),
    lastStatus: null,
    firstReplyPending: false,
    requests: { frame: null, pitch: null },
    error: null,
  };
  link = current;
  opening = true;
  showConnection('waiting', '正在连接 ' + port);

  socket.addEventListener('message', ({ data }) => {
    if (current.closing) return;
    if (data instanceof ArrayBuffer) {
      parser.push(new Uint8Array(data), (status) => handleStatus(current, status));
      return;
    }
    const message = JSON.parse(data);
    if (message.type === 'opened') {
      current.opened = true;
      current.openedAt = performance.now();
      current.firstReplyPending = true;
      opening = false;
      showConnection('waiting', current.port + ' 已打开，等待小车回包');
      current.timer = setInterval(() => refreshControl(current), PERIOD_MS);
      sendControl(current);
    } else if (message.type === 'written') {
      current.writing = false;
      if (current.flush) {
        current.flush = false;
        sendControl(current);
      }
    } else if (message.type === 'error') {
      current.error = message.message;
    }
  });
  socket.addEventListener('error', () => {
    current.error ??= '本机串口服务未连接';
  });
  socket.addEventListener('close', () => {
    clearInterval(current.timer);
    forgetInputs(current);
    link = null;
    opening = false;
    showConnection('idle', current.closing ? '未连接' : current.error ?? current.port + ' 连接中断');
  });
}

function disconnect(current) {
  if (current.closing) return;
  current.closing = true;
  clearInterval(current.timer);
  forgetInputs(current);
  showConnection('waiting', '正在断开');

  // 本机服务关闭会话时向车端补发全松状态。
  current.socket.close();
}

function releaseKeys() {
  if (heldKeys === 0) return;
  heldKeys = 0;
  renderDrive();
  if (link) sendControl(link, true);
}

window.addEventListener('keydown', (event) => {
  if (!link?.ready || event.repeat || event.ctrlKey || event.altKey || event.metaKey || document.hidden) return;
  const servoButton = servoShortcuts.get(event.key);
  if (servoButton) {
    event.preventDefault();
    servoButton.click();
    return;
  }
  const key = KEY[event.code];
  if (!key) return;
  event.preventDefault();
  heldKeys |= key;
  renderDrive();
  sendControl(link, true);
});

window.addEventListener('keyup', (event) => {
  const key = KEY[event.code];
  if (!key || (heldKeys & key) === 0) return;
  event.preventDefault();
  heldKeys &= ~key;
  renderDrive();
  if (link) sendControl(link, true);
});

window.addEventListener('blur', releaseKeys);
window.addEventListener('pagehide', () => {
  if (link) disconnect(link);
});
document.addEventListener('visibilitychange', () => {
  if (document.hidden) releaseKeys();
});

for (const slider of [driveSpeed, turnSpeed, forwardTurnSpeed, reverseTurnSpeed]) {
  const value = document.querySelector('#' + slider.id + '-value');
  function updateSpeed() {
    const speedCode = slider.valueAsNumber;
    const speed = speedCode <= LEGACY_MAX_SPEED_CODE
      ? Math.min(speedCode * CM_PER_SECOND_PER_RPM, LEGACY_MAX_WHEEL_SPEED_CM_S)
      : LEGACY_MAX_WHEEL_SPEED_CM_S + (speedCode - LEGACY_MAX_SPEED_CODE) * EXTENDED_SPEED_STEP_CM_S;
    const label = speed.toFixed(1);
    setText(value, label);
    slider.setAttribute('aria-valuetext', label + ' cm/s');
    renderDrive();
  }
  slider.addEventListener('input', updateSpeed);
  updateSpeed();
}

for (const button of servoButtons) {
  button.addEventListener('click', () => {
    if (!link?.ready) return;
    link.requests[button.dataset.servo] = {
      command: Number(button.dataset.command),
      angle: Number(button.dataset.angle),
    };
    sendControl(link, true);
  });
}

connectButton.addEventListener('click', () => {
  if (link) disconnect(link);
  else connect();
});
portSelect.addEventListener('change', () => showConnection('idle', '未连接'));
refreshPortsButton.addEventListener('click', () => { void loadPorts(); });

if (location.hostname === '127.0.0.1' && location.port === '8766') {
  location.replace('http://127.0.0.1:8767/');
} else {
  void loadPorts();
}
