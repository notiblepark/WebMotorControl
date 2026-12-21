let ws = null;
let latestState = null;
let chartHistory = [];
const chartMaxPoints = 60;
let motorRealtimeEnabled = false;
let lastSelectedMotorId = null;
let motorControlRepeatTimer = null;
let motorControlRepeatIndex = 1;
let motorTargetOverrides = {};
let motorControlRepeatMotorNo = null;

let moduleMotorListSignature = "";
let moduleMotorSettings = {};
let moduleSequenceActive = false;

let operationMode = "individual";
let pendingOperationMode = null;

function addLog(text) {
  const box = document.getElementById("logBox");
  if (!box) return;
  const now = new Date().toLocaleTimeString();
  box.textContent += `[${now}] ${text}\n`;
  const lines = box.textContent.split("\n");
  if (lines.length > 300) box.textContent = lines.slice(lines.length - 300).join("\n");
  box.scrollTop = box.scrollHeight;
}

function fmt(v) { return typeof v === "number" ? v.toFixed(2) : (v ?? "-"); }
function setText(id, value) { const el = document.getElementById(id); if (el) el.textContent = value; }

function setStatusText(id, value) {
  const el = document.getElementById(id);
  if (!el) return;

  const text = value ?? "-";
  el.textContent = text;

  el.classList.remove("status-online", "status-offline", "status-wait");

  if (text === "ONLINE") {
    el.classList.add("status-online");
  } else if (text === "OFFLINE") {
    el.classList.add("status-offline");
  } else {
    el.classList.add("status-wait");
  }
}

function updateSystem(state) {
  const sys = state.system || {};

  setStatusText("serverState", sys.server ?? "-");
  setStatusText("canState", sys.can ?? "-");

  setStatusText("sidebarServerState", sys.server ?? "-");
  setStatusText("sidebarCanState", sys.can ?? "-");
}

function switchPage(pageId) {
  document.querySelectorAll(".content-page").forEach(page => page.classList.toggle("active", page.id === pageId));
  document.querySelectorAll(".menu-btn").forEach(btn => btn.classList.toggle("selected", btn.dataset.page === pageId));
}

function updateOperationModeUI(mode) {
  if (mode !== "individual" &&
      mode !== "module" &&
      mode !== "switching") {
    mode = "individual";
  }

  operationMode = mode;

  if (pendingOperationMode === mode) {
    pendingOperationMode = null;
  }

  const individualButton =
    document.getElementById("individualModeBtn");

  const moduleButton =
    document.getElementById("moduleModeBtn");

  const waiting =
    pendingOperationMode !== null ||
    mode === "switching";

  individualButton?.classList.toggle(
    "active",
    mode === "individual"
  );

  moduleButton?.classList.toggle(
    "active",
    mode === "module"
  );

  if (individualButton) {
    individualButton.disabled =
      waiting || mode === "individual";
  }

  if (moduleButton) {
    moduleButton.disabled =
      waiting || mode === "module";
  }

  setText(
    "operationModeState",
    mode.toUpperCase()
  );

  updateControlScopeUI(mode);
}

async function requestOperationMode(mode) {
  if (mode !== "individual" &&
      mode !== "module") {
    return;
  }

  if (operationMode === mode ||
      pendingOperationMode !== null) {
    return;
  }

  stopMotorControlRepeat("Repeat stopped: operation mode changing");

  pendingOperationMode = mode;

  updateOperationModeUI(operationMode);

  addLog(
    `Operation mode change requested: ${mode}`
  );

  try {
    await sendCommand({
      op: "set_operation_mode",
      mode
    });
  }
  catch (error) {
    pendingOperationMode = null;

    updateOperationModeUI(operationMode);

    addLog(
      `Operation mode change failed: ${error}`
    );
  }
}

function normalizeMotorEntries(state) {
  const connected = Array.isArray(state.connected_motors) ? state.connected_motors : [];
  const motorMap = state.motors || {};

  if (connected.length > 0) {
    return connected.map((item, index) => {
      const no = Number(item.no ?? index + 1);
      const key = String(no);
      const runtime = motorMap[key] || {};
      const canIdValue = runtime.can_id ?? item.can_id ?? item.id ?? no;

      return {
        no,
        id: String(canIdValue),
        type: runtime.type ?? item.type ?? "-",
        can_id: canIdValue,
        pos: runtime.pos ?? 0,
        vel: runtime.vel ?? 0,
        cur: runtime.cur ?? 0,
        target_pos: runtime.target_pos ?? runtime.pos ?? 0,
        target_vel: runtime.target_vel ?? runtime.vel ?? 0,
        target_cur: runtime.target_cur ?? runtime.cur ?? 0,
        status: runtime.status ?? "-",
        error: runtime.error ?? 0,
      };
    });
  }

  return Object.keys(motorMap)
    .filter(no => motorMap[no].status !== "DISCONNECTED")
    .sort((a, b) => Number(a) - Number(b))
    .map(no => {
      const runtime = motorMap[no];
      const motorNo = Number(runtime.no ?? no);
      const canIdValue = runtime.can_id ?? runtime.id ?? motorNo;

      return {
        no: motorNo,
        id: String(canIdValue),
        type: runtime.type ?? "-",
        can_id: canIdValue,
        pos: runtime.pos ?? 0,
        vel: runtime.vel ?? 0,
        cur: runtime.cur ?? 0,
        target_pos: runtime.target_pos ?? runtime.pos ?? 0,
        target_vel: runtime.target_vel ?? runtime.vel ?? 0,
        target_cur: runtime.target_cur ?? runtime.cur ?? 0,
        status: runtime.status ?? "-",
        error: runtime.error ?? 0,
        detail_status: runtime.detail_status ?? null,
      };
    });
}

function getActiveMotor(motors) {
  const select = document.getElementById("motorSelect");
  const selectedNo = String(select?.value || latestState?.selected_motor_no || "");

  let motor = motors.find(motor => String(motor.no) === selectedNo);

  if (!motor && motors.length > 0) {
    motor = motors[0];
  }

  return motor || null;
}

function renderMotorList(motors) {
  const list = document.getElementById("motorList");
  if (!list) return;

  if (!motors || motors.length === 0) {
    list.innerHTML = `<div class="motor-empty">No motor connected</div>`;
    return;
  }

  const active = getActiveMotor(motors);
  list.innerHTML = motors.map(motor => `
    <div class="motor-item${active && String(active.id) === String(motor.id) ? " active-motor" : ""}">
      <div class="motor-id">No ${motor.no ?? "-"} : CAN ID ${motor.can_id ?? motor.id}</div>
      <div class="motor-type">Type: ${motor.type}</div>
    </div>
  `).join("");
}

function updateMotorSelect(motors, selectedMotorNo, event) {
  const select = document.getElementById("motorSelect");
  if (!select) return;

  const currentValue =
    event === "motor_scan" && selectedMotorNo != null
      ? String(selectedMotorNo)
      : String(select.value || selectedMotorNo || "");

  select.innerHTML = "";

  motors.forEach(motor => {
    const option = document.createElement("option");
    option.value = String(motor.no);
    option.textContent = `${motor.no ?? "-"} : CAN ID ${motor.can_id ?? motor.id} (${motor.type})`;
    select.appendChild(option);
  });

  if (motors.length > 0) {
    const hasSelected = motors.some(motor => String(motor.no) === currentValue);
    select.value = hasSelected ? currentValue : String(motors[0].no);
  }
}

function getSelectedMotor() {
  if (!latestState) return null;

  const select = document.getElementById("motorSelect");
  if (!select || !select.value) return null;

  const selectedNo = Number(select.value);
  const motors = normalizeMotorEntries(latestState);

  return motors.find(motor => Number(motor.no) === selectedNo) ?? null;
}

function saveModuleMotorSettings() {
  const tbody = document.getElementById("moduleMotorTableBody");
  if (!tbody) return;

  tbody.querySelectorAll("tr[data-motor-key]").forEach(row => {
    const key = row.dataset.motorKey;

    moduleMotorSettings[key] = {
      selected:
        row.querySelector(".module-motor-select")?.checked ?? false,

      order:
        Number(row.querySelector(".module-motor-order")?.value || 0),

      target1:
        Number(row.querySelector(".module-target-1")?.value || 0),

      target2:
        Number(row.querySelector(".module-target-2")?.value || 0),

      limitSpeed:
        Number(row.querySelector(".module-limit-speed")?.value || 0),

      limitCurrent:
        Number(row.querySelector(".module-limit-current")?.value || 0)
    };
  });
}

function makeModuleMotorSignature(motors) {
  return motors
    .map(motor => [
      motor.no,
      motor.can_id ?? motor.id,
      motor.type
    ].join(":"))
    .join("|");
}

function updateModuleMotorStatus(motors) {
  const tbody = document.getElementById("moduleMotorTableBody");
  if (!tbody) return;

  motors.forEach(motor => {
    const key = String(motor.can_id ?? motor.id);

    const row = tbody.querySelector(
      `tr[data-motor-key="${key}"]`
    );

    if (!row) return;

    const positionElement =
      row.querySelector(".module-motor-position");

    const statusElement =
      row.querySelector(".module-motor-status");

    if (positionElement) {
      positionElement.textContent = `${fmt(motor.pos)}°`;
    }

    if (statusElement) {
      statusElement.textContent = motor.status ?? "-";
    }
  });
}

function updateModuleControlTable(motors) {
  const tbody = document.getElementById("moduleMotorTableBody");
  if (!tbody) return;

  const signature = makeModuleMotorSignature(motors);

  // 모터 구성이 같으면 입력창을 다시 만들지 않고 상태만 갱신합니다.
  if (signature === moduleMotorListSignature) {
    updateModuleMotorStatus(motors);
    return;
  }

  // 테이블을 다시 만들기 전에 기존 사용자 입력값을 저장합니다.
  saveModuleMotorSettings();

  moduleMotorListSignature = signature;
  tbody.innerHTML = "";

  motors.forEach((motor, index) => {
    const motorKey = String(motor.can_id ?? motor.id);

    const settings = moduleMotorSettings[motorKey] ?? {
      selected: false,
      order: index + 1,
      target1: 0,
      target2: 0,
      limitSpeed: 100,
      limitCurrent: 2
    };

    moduleMotorSettings[motorKey] = settings;

    const row = document.createElement("tr");

    row.dataset.motorKey = motorKey;
    row.dataset.motorNo = String(motor.no);
    row.dataset.motorCanId = String(motor.can_id ?? motor.id);
    row.dataset.motorType = String(motor.type ?? "");

    row.innerHTML = `
      <td>
        <input
          type="checkbox"
          class="module-motor-select module-control"
          ${settings.selected ? "checked" : ""}>
      </td>

      <td>
        <input
          type="number"
          class="module-motor-order module-control"
          value="${settings.order}"
          min="1"
          step="1">
      </td>

      <td>${motor.no ?? "-"}</td>

      <td>${motor.can_id ?? motor.id ?? "-"}</td>

      <td>${motor.type ?? "-"}</td>

      <td>
        <span class="module-motor-position">
          ${fmt(motor.pos)}°
        </span>
      </td>      

      <td>
        <input
          type="number"
          class="module-target-1 module-control"
          value="${settings.target1}"
          step="0.1">
      </td>

      <td>
        <input
          type="number"
          class="module-target-2 module-control"
          value="${settings.target2}"
          step="0.1">
      </td>

      <td>
        <input
          type="number"
          class="module-limit-speed module-control"
          value="${settings.limitSpeed}"
          min="0"
          step="1">
      </td>

      <td>
        <input
          type="number"
          class="module-limit-current module-control"
          value="${settings.limitCurrent}"
          min="0"
          step="0.1">
      </td>

      <td>
        <span class="module-motor-status">
          ${motor.status ?? "-"}
        </span>
      </td>
    `;

    tbody.appendChild(row);
  });
}

function updateControlScopeUI(mode) {
  const modeChangePending =
    pendingOperationMode !== null;

  const individualEnabled =
    mode === "individual" &&
    !modeChangePending;

  const moduleEnabled =
    mode === "module" &&
    !modeChangePending;

  document
    .querySelectorAll(".individual-control")
    .forEach(element => {
      element.disabled =
        !individualEnabled;
    });

  document
    .querySelectorAll(".module-control")
    .forEach(element => {
      element.disabled =
        !moduleEnabled;
    });

  const startButton =
  document.getElementById("moduleStartBtn");

  const stopButton =
    document.getElementById("moduleStopBtn");

  if (startButton) {
    startButton.disabled =
      !moduleEnabled ||
      moduleSequenceActive;
  }

  if (stopButton) {
    stopButton.disabled =
      !moduleSequenceActive;
  }    
}

function collectModuleSequenceSettings() {
  const controlModeElement =
    document.getElementById("moduleControlMode");

  const targetMoveTimeElement =
    document.getElementById("moduleTargetInterval");

  const nextMotorDelayElement =
    document.getElementById("moduleMotorInterval");

  const repeatCountElement =
    document.getElementById("moduleRepeatCount");

  const controlMode =
    controlModeElement?.value ?? "";

  const targetMoveTimeMs =
    readNumberInput(targetMoveTimeElement);

  const nextMotorDelayMs =
    readNumberInput(nextMotorDelayElement);

  const repeatCount =
    readNumberInput(repeatCountElement);

  if (controlMode !== "position") {
    return reportModuleInputError(
      "지원하지 않는 제어 모드입니다.",
      controlModeElement
    );
  }

  if (
    !Number.isInteger(targetMoveTimeMs) ||
    targetMoveTimeMs < 100
  ) {
    return reportModuleInputError(
      "Target Move Time은 100ms 이상의 정수여야 합니다.",
      targetMoveTimeElement
    );
  }

  if (
    !Number.isInteger(nextMotorDelayMs) ||
    nextMotorDelayMs < 0
  ) {
    return reportModuleInputError(
      "Next Motor Delay는 0ms 이상의 정수여야 합니다.",
      nextMotorDelayElement
    );
  }

  if (
    !Number.isInteger(repeatCount) ||
    repeatCount < 1
  ) {
    return reportModuleInputError(
      "Repeat Count는 1 이상의 정수여야 합니다.",
      repeatCountElement
    );
  }

  return {
    control_mode: controlMode,
    target_move_time_ms: targetMoveTimeMs,
    next_motor_delay_ms: nextMotorDelayMs,
    repeat_count: repeatCount
  };
}

function collectSelectedModuleMotors() {
  const tbody =
    document.getElementById("moduleMotorTableBody");

  if (!tbody) {
    return reportModuleInputError(
      "Module Control 테이블을 찾을 수 없습니다."
    );
  }

  const rows = Array.from(
    tbody.querySelectorAll("tr[data-motor-key]")
  );

  const selectedRows = rows.filter(row => {
    return row.querySelector(".module-motor-select")?.checked;
  });

  if (selectedRows.length === 0) {
    return reportModuleInputError(
      "제어할 모터를 하나 이상 선택하세요."
    );
  }

  const motors = [];

  for (const row of selectedRows) {
    const selectElement =
      row.querySelector(".module-motor-select");

    const orderElement =
      row.querySelector(".module-motor-order");

    const target1Element =
      row.querySelector(".module-target-1");

    const target2Element =
      row.querySelector(".module-target-2");

    const limitSpeedElement =
      row.querySelector(".module-limit-speed");

    const limitCurrentElement =
      row.querySelector(".module-limit-current");

    const motorNo = Number(row.dataset.motorNo);
    const motorCanId = Number(row.dataset.motorCanId);

    const order = readNumberInput(orderElement);
    const target1 = readNumberInput(target1Element);
    const target2 = readNumberInput(target2Element);
    const limitSpeed = readNumberInput(limitSpeedElement);
    const limitCurrent = readNumberInput(limitCurrentElement);

    if (
      !Number.isInteger(motorNo) ||
      motorNo <= 0 ||
      !Number.isInteger(motorCanId) ||
      motorCanId <= 0
    ) {
      return reportModuleInputError(
        "유효하지 않은 모터 정보가 있습니다.",
        selectElement
      );
    }

    if (!Number.isInteger(order) || order < 1) {
      return reportModuleInputError(
        `CAN ID ${motorCanId}: Order는 1 이상의 정수여야 합니다.`,
        orderElement
      );
    }

    if (!Number.isFinite(target1)) {
      return reportModuleInputError(
        `CAN ID ${motorCanId}: Target 1 값을 확인하세요.`,
        target1Element
      );
    }

    if (!Number.isFinite(target2)) {
      return reportModuleInputError(
        `CAN ID ${motorCanId}: Target 2 값을 확인하세요.`,
        target2Element
      );
    }

    if (
      !Number.isFinite(limitSpeed) ||
      limitSpeed <= 0
    ) {
      return reportModuleInputError(
        `CAN ID ${motorCanId}: Speed Limit은 0보다 커야 합니다.`,
        limitSpeedElement
      );
    }

    if (
      !Number.isFinite(limitCurrent) ||
      limitCurrent <= 0
    ) {
      return reportModuleInputError(
        `CAN ID ${motorCanId}: Current Limit은 0보다 커야 합니다.`,
        limitCurrentElement
      );
    }

    motors.push({
      order,
      motor_no: motorNo,
      motor_can_id: motorCanId,
      target_1: target1,
      target_2: target2,
      limit_speed: limitSpeed,
      limit_current: limitCurrent
    });
  }

  const usedOrders = new Set();

  for (const motor of motors) {
    if (usedOrders.has(motor.order)) {
      const orderElement = selectedRows
        .find(row =>
          Number(
            row.querySelector(".module-motor-order")?.value
          ) === motor.order
        )
        ?.querySelector(".module-motor-order");

      return reportModuleInputError(
        `Order ${motor.order}가 중복되었습니다.`,
        orderElement
      );
    }

    usedOrders.add(motor.order);
  }

  motors.sort((left, right) => {
    return left.order - right.order;
  });

  return motors;
}

function buildModuleSequenceCommand() {
  clearModuleInputErrors();

  const settings = collectModuleSequenceSettings();

  if (!settings) {
    return null;
  }

  const motors = collectSelectedModuleMotors();

  if (!motors) {
    return null;
  }

  saveModuleMotorSettings();

  return {
    op: "module_sequence_start",
    ...settings,
    motors
  };
}

async function stopModuleSequence() {
  const stopButton =
    document.getElementById("moduleStopBtn");

  if (stopButton) {
    stopButton.disabled = true;
  }

  setText(
    "moduleSequenceStatus",
    "STOPPING"
  );

  setText(
    "moduleSequenceStep",
    "Stop requested"
  );

  try {
    await sendCommand({
      op: "module_sequence_stop"
    });
  }
  catch (error) {
    addLog(
      `Module sequence stop failed: ${error}`
    );
  }
}

function updateSelectedMotor(state, motors) {
  const motor = getActiveMotor(motors);

  if (!motor) {
    setText("selectedMotorLabel", "-");
    setText("selectedMotorType", "-");
    setText("selectedMotorPos", "0.0");
    setText("selectedMotorVel", "0.0");
    setText("selectedMotorCur", "0.0");
    setText("selectedMotorStatus", "-");
    setText("motorSetupType", "-");
    setText("motorLivePos", "0.0");
    setText("motorLiveVel", "0.0");
    setText("motorLiveStatus", "-");
    return;
  }

  setText("selectedMotorLabel", motor.can_id ?? motor.id);
  setText("selectedMotorType", motor.type ?? "-");
  setText("selectedMotorPos", fmt(motor.pos));
  setText("selectedMotorVel", fmt(motor.vel));
  setText("selectedMotorCur", fmt(motor.cur));
  setText("selectedMotorStatus", motor.status ?? "-");
  setText("motorSetupType", motor.type ?? "-");
  setText("motorLivePos", fmt(motor.pos));
  setText("motorLiveVel", fmt(motor.vel));
  setText("motorLiveStatus", motor.status ?? "-");

  const selectedMotorId = String(motor.can_id ?? motor.id);
  const canInput = document.getElementById("motorCanId");

  if (canInput && lastSelectedMotorId !== selectedMotorId) {
    canInput.value = motor.can_id ?? motor.id;
    lastSelectedMotorId = selectedMotorId;
  }
}

function pushChartSample(motor) {
  if (!motor) return;

  const override = motorTargetOverrides[String(motor.no)] || {};

  chartHistory.push({
    t: Date.now(),
    posTarget: Number(override.target_pos ?? motor.target_pos ?? 0),
    posCurrent: Number(motor.pos ?? 0),
    velTarget: Number(override.target_vel ?? motor.target_vel ?? 0),
    velCurrent: Number(motor.vel ?? 0),
    curTarget: Number(override.target_cur ?? motor.target_cur ?? 0),
    curCurrent: Number(motor.cur ?? 0),
  });

  if (chartHistory.length > chartMaxPoints) chartHistory.shift();

  drawMotorChart("positionChart", "posTarget", "posCurrent", "Waiting for position data...", -180, 180);
  drawMotorChart("speedChart", "velTarget", "velCurrent", "Waiting for speed data...");
  drawMotorChart("currentChart", "curTarget", "curCurrent", "Waiting for current data...", -2.5, 2.5);
}

function drawMotorChart(canvasId, targetKey, currentKey, emptyText, fixedMin = null, fixedMax = null) {
  const canvas = document.getElementById(canvasId);
  if (!canvas) return;

  const ctx = canvas.getContext("2d");
  const width = canvas.width;
  const height = canvas.height;

  ctx.clearRect(0, 0, width, height);
  ctx.fillStyle = "#ffffff";
  ctx.fillRect(0, 0, width, height);

  const pad = { left: 50, right: 18, top: 18, bottom: 36 };
  const plotW = width - pad.left - pad.right;
  const plotH = height - pad.top - pad.bottom;

  ctx.strokeStyle = "#e5e7eb";
  ctx.lineWidth = 1;

  for (let i = 0; i <= 4; i++) {
    const y = pad.top + (plotH / 4) * i;
    ctx.beginPath();
    ctx.moveTo(pad.left, y);
    ctx.lineTo(width - pad.right, y);
    ctx.stroke();
  }

  if (chartHistory.length < 2) {
    ctx.fillStyle = "#64748b";
    ctx.font = "14px Arial";
    ctx.fillText(emptyText, pad.left, height / 2);
    return;
  }

  let minV;
  let maxV;

  if (fixedMin !== null && fixedMax !== null) {
    minV = fixedMin;
    maxV = fixedMax;
  } else {
    const values = chartHistory.flatMap(p => [p[targetKey], p[currentKey]]);
    minV = Math.min(...values);
    maxV = Math.max(...values);

    if (minV === maxV) {
      minV -= 1;
      maxV += 1;
    }

    const margin = (maxV - minV) * 0.15;
    minV -= margin;
    maxV += margin;
  }

  ctx.fillStyle = "#64748b";
  ctx.font = "12px Arial";
  ctx.fillText(maxV.toFixed(1), 8, pad.top + 4);
  ctx.fillText(minV.toFixed(1), 8, height - pad.bottom);

  function xAt(index) {
    return pad.left + (plotW * index) / (chartHistory.length - 1);
  }

  function yAt(value) {
    return pad.top + ((maxV - value) / (maxV - minV)) * plotH;
  }

  function drawSeries(key, color) {
    ctx.strokeStyle = color;
    ctx.lineWidth = 0.8;
    ctx.beginPath();

    chartHistory.forEach((p, i) => {
      const x = xAt(i);
      const y = yAt(p[key]);

      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });

    ctx.stroke();
  }

  drawSeries(targetKey, "#2563eb");
  drawSeries(currentKey, "#e71313");
}

function updateState(state) {
  latestState = state;

  if (typeof state.motor_realtime_enabled === "boolean") {
    motorRealtimeEnabled = state.motor_realtime_enabled;
  }

  const motors = normalizeMotorEntries(state);

  updateSystem(state);

  if (state.event === "operation_mode_error") {
    pendingOperationMode = null;
  }

  if (state.event === "module_sequence_ready") {
    moduleSequenceActive = true;

    setText(
      "moduleSequenceStatus",
      "READY"
    );

    setText(
      "moduleSequenceStep",
      state.log ?? "Sequence prepared"
    );
  }
  else if (
    state.event === "module_sequence_running" ||
    state.event === "module_sequence_waiting"
  ) {
    moduleSequenceActive = true;

    setText(
      "moduleSequenceStatus",
      "RUNNING"
    );

    setText(
      "moduleSequenceStep",
      state.log ?? "Sequence running"
    );
  }
  else if (state.event === "module_sequence_stopping") {
    moduleSequenceActive = true;

    setText(
      "moduleSequenceStatus",
      "STOPPING"
    );

    setText(
      "moduleSequenceStep",
      state.log ?? "Stopping sequence"
    );
  }
  else if (state.event === "module_sequence_completed") {
    moduleSequenceActive = false;

    setText(
      "moduleSequenceStatus",
      "COMPLETED"
    );

    setText(
      "moduleSequenceStep",
      state.log ?? "Sequence completed"
    );
  }
  else if (state.event === "module_sequence_stopped") {
    moduleSequenceActive = false;

    setText(
      "moduleSequenceStatus",
      "STOPPED"
    );

    setText(
      "moduleSequenceStep",
      state.log ?? "Sequence stopped"
    );
  }
  else if (state.event === "module_sequence_error") {
    moduleSequenceActive = false;

    setText(
      "moduleSequenceStatus",
      "ERROR"
    );

    setText(
      "moduleSequenceStep",
      state.log ?? "Sequence error"
    );
  }

  updateMotorSelect(motors, state.selected_motor_no, state.event);
  renderMotorList(motors);
  updateSelectedMotor(state, motors);
  updateModuleControlTable(motors);
  pushChartSample(getActiveMotor(motors));
  updateRealtimeButtons();

  /*
 * 동적으로 생성된 Module 입력까지 처리하기 위해
 * 마지막에 호출합니다.
 */
  updateOperationModeUI(state.operation_mode ?? "individual");
}

async function sendCommand(payload) {
  try {
    const res = await fetch("/api/command", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });
    const data = await res.json();
    addLog("CMD SENT: " + JSON.stringify(data));
    return data;
  } catch (err) {
    addLog("CMD ERROR: " + err);
    throw err;
  }
}

function getSelectedMotorId() {
  const motor = getSelectedMotor();
  return motor ? Number(motor.can_id ?? motor.id) : null;
}


function getSelectedMotorNo() {
  const motor = getSelectedMotor();
  return motor ? Number(motor.no) : null;
}

function syncSelectedMotorToState() {
  if (!latestState) return;

  const motor = getSelectedMotor();
  if (!motor) return;

  const motorNo = Number(motor.no);
  const canId = Number(motor.can_id ?? motor.id);

  latestState.selected_motor_no = motorNo;
  latestState.selected_motor_can_id = canId;

  updateState(latestState);

  sendCommand({
    op: "select_motor",
    motor_no: motorNo,
    motor_id: canId
  });
}

function sendSimpleCommand(op) {
  const motorId = getSelectedMotorId();
  sendCommand({ op, motor_id: motorId });
}

function scanMotors() {
  motorRealtimeEnabled = false;
  updateRealtimeButtons();
  sendCommand({ op: "scan_motor" });
}

async function startMotorRealtime() {
  motorRealtimeEnabled = true;
  updateRealtimeButtons();
  await sendCommand({ op: "start_motor_realtime" });
}

async function stopMotorRealtime() {
  motorRealtimeEnabled = false;
  updateRealtimeButtons();
  await sendCommand({ op: "stop_motor_realtime" });
}

function updateRealtimeButtons() {
  const startBtn = document.getElementById("startRealtimeBtn");
  const stopBtn = document.getElementById("stopRealtimeBtn");

  if (startBtn) startBtn.disabled = motorRealtimeEnabled;
  if (stopBtn) stopBtn.disabled = !motorRealtimeEnabled;
}

function updateMotorControlModeUI() {
  const mode = document.getElementById("motorControlMode")?.value || "position";
  const labels = [
    document.getElementById("motorTargetLabel1"),
    document.getElementById("motorTargetLabel2")
  ];
  const inputs = [
    document.getElementById("motorTargetValue1"),
    document.getElementById("motorTargetValue2")
  ];

  let text = "Target Position";
  let step = "0.1";

  if (mode === "speed") {
    text = "Target Speed";
    step = "1";
  } else if (mode === "current") {
    text = "Target Current";
    step = "0.1";
  }

  labels.forEach((label, index) => {
    if (label) label.textContent = `${text} ${index + 1}`;
  });

  inputs.forEach(input => {
    if (input) input.step = step;
  });
}

function sendMotorControlValue(targetValue) {
  const motor = getSelectedMotor();
  if (!motor) return;

  const mode = document.getElementById("motorControlMode")?.value || "position";
  const limitSpeed = Number(document.getElementById("motorLimitSpeed")?.value || 50);
  const limitCurrent = Number(document.getElementById("motorLimitCurrent")?.value || 2.0);

  const motorKey = String(motor.no);
  motorTargetOverrides[motorKey] = motorTargetOverrides[motorKey] || {};

  if (mode === "position") {
    motorTargetOverrides[motorKey].target_pos = Number(targetValue);
  } else if (mode === "speed") {
    motorTargetOverrides[motorKey].target_vel = Number(targetValue);
  } else if (mode === "current") {
    motorTargetOverrides[motorKey].target_cur = Number(targetValue);
  }

  sendCommand({
    op: "motor_control",
    control_mode: mode,
    motor_no: Number(motor.no),
    motor_can_id: Number(motor.can_id ?? motor.id),
    target_value: Number(targetValue),
    limit_speed: limitSpeed,
    limit_current: limitCurrent
  });
}

function sendMotorControlTarget(index, fromRepeat = false) {
  /*
   * Move 버튼에서 직접 호출한 경우에는
   * 기존 Repeat를 중단합니다.
   */
  if (!fromRepeat) {
    stopMotorControlRepeat(
      "Repeat stopped: manual Move command"
    );
  }

  const targetValue = Number(
    document.getElementById(
      `motorTargetValue${index}`
    )?.value || 0
  );

  sendMotorControlValue(targetValue);
}

function startMotorControlRepeat() {
  stopMotorControlRepeat();

  const motor = getSelectedMotor();

  if (!motor) {
    addLog("Repeat start failed: no motor selected");
    return;
  }

  const intervalMs = Number(
    document.getElementById("motorRepeatInterval")?.value || 1000
  );

  motorControlRepeatMotorNo = Number(motor.no);
  motorControlRepeatIndex = 1;

  motorControlRepeatTimer = setInterval(() => {
    const currentMotor = getSelectedMotor();

    if (
      !currentMotor ||
      Number(currentMotor.no) !== motorControlRepeatMotorNo
    ) {
      stopMotorControlRepeat(
        "Repeat stopped: selected motor changed"
      );
      return;
    }

    sendMotorControlTarget(motorControlRepeatIndex, true);

    motorControlRepeatIndex =
      motorControlRepeatIndex === 1 ? 2 : 1;
  }, intervalMs);

  sendMotorControlTarget(1, true);
  motorControlRepeatIndex = 2;
}

function stopMotorControlRepeat(reason = "") {
  const wasRunning = motorControlRepeatTimer !== null;

  if (motorControlRepeatTimer) {
    clearInterval(motorControlRepeatTimer);
    motorControlRepeatTimer = null;
  }

  motorControlRepeatMotorNo = null;

  if (wasRunning && reason) {
    addLog(reason);
  }
}

function stopSelectedMotor() {
  stopMotorControlRepeat();

  const motor = getSelectedMotor();
  if (!motor) return;

  sendCommand({
    op: "motor_stop",
    motor_no: Number(motor.no),
    motor_can_id: Number(motor.can_id ?? motor.id)
  });
}

function setMotorStallTime() {
  const motor = getSelectedMotor();

  if (!motor) {
    addLog("No motor selected");
    return;
  }

  if (motor.type !== "V4") {
    addLog("Motor Stall Time is supported only for V4 motors");
  return;
  }

  const value = Number(
    document.getElementById("motorStallTime")?.value
  );

  if (!Number.isFinite(value) || value <= 0) {
    addLog("Invalid motor stall time");
    return;
  }

  const ok = confirm(
    `Motor Stall Time을 ${value} s로 설정할까요?\n\n` +
    `Motor No: ${motor.no}\n` +
    `CAN ID: ${motor.can_id ?? motor.id}`
  );

  if (!ok) {
    addLog("Set motor stall time canceled");
    return;
  }
  
  sendCommand({
    op: "set_motor_stall_time",
    motor_no: Number(motor.no),
    motor_can_id: Number(motor.can_id ?? motor.id),
    value: value
  });
}

function setMotorOverVoltage() {
  const motor = getSelectedMotor();

  if (!motor) {
    addLog("No motor selected");
    return;
  }

  if (String(motor.type).toUpperCase() !== "V4") {
    addLog("Over Voltage setting is supported only for V4 motors");
    return;
  }

  const value = Number(document.getElementById("motorOverVoltage")?.value);

  if (!Number.isFinite(value) || value <= 0) {
    addLog("Invalid over voltage value");
    return;
  }

  const ok = confirm(
    `Over Voltage를 ${value} V로 설정할까요?\n\n` +
    `Motor No: ${motor.no}\n` +
    `CAN ID: ${motor.can_id ?? motor.id}`
  );

  if (!ok) {
    addLog("Set over voltage canceled");
    return;
  }

  sendCommand({
    op: "set_motor_over_voltage",
    motor_no: Number(motor.no),
    motor_can_id: Number(motor.can_id ?? motor.id),
    value: value
  });
}

function setCanId() {
  const motor = getSelectedMotor();
  if (!motor) return;

  const canId = Number(document.getElementById("motorCanId")?.value || 0);

  sendCommand({
    op: "set_can_id",
    motor_no: Number(motor.no),
    motor_can_id: Number(motor.can_id ?? motor.id),
    can_id_new: canId
  });
}

function setOrigin() {
  const motor = getSelectedMotor();
  if (!motor) return;

  sendCommand({
    op: "set_origin",
    motor_no: Number(motor.no),
    motor_can_id: Number(motor.can_id ?? motor.id)
  });
}

function goHome() {
  const motor  = getSelectedMotor();
  if (!motor) return;

  sendCommand({
    op: "go_home",
    motor_no: Number(motor.no),
    motor_can_id: Number(motor.can_id ?? motor.id)
  });
}

function readNumberInput(input) {
  if (!input) return Number.NaN;

  const text = input.value.trim();

  if (text === "") {
    return Number.NaN;
  }

  return Number(text);
}

function clearModuleInputErrors() {
  document
    .querySelectorAll(".module-input-error")
    .forEach(element => {
      element.classList.remove("module-input-error");
    });
}

function reportModuleInputError(message, element = null) {
  if (element) {
    element.classList.add("module-input-error");
    element.focus();
  }

  addLog(`MODULE ERROR: ${message}`);
  console.error(`[Module Control] ${message}`);

  return null;
}

function connectWS() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  ws = new WebSocket(`${proto}://${location.host}/ws`);

  ws.onopen = () => { addLog("WebSocket connected"); };
  ws.onmessage = (event) => {
    try {
      const packet = JSON.parse(event.data);
      if (packet.type === "state") updateState(packet.data);
      else if (packet.type === "log") addLog(packet.data);
      else addLog("RECV: " + event.data);
    } catch (e) { addLog("WS parse error: " + e); }
  };
  ws.onclose = () => { addLog("WebSocket disconnected"); setTimeout(connectWS, 1000); };
  ws.onerror = () => { addLog("WebSocket error"); };
}

async function init() {
  document.querySelectorAll(".menu-btn").forEach(btn => {
    btn.addEventListener("click", () => switchPage(btn.dataset.page));
  });

  document.getElementById("motorSelect")?.addEventListener("change", () => {
    stopMotorControlRepeat( "Repeat stopped: selected motor changed" );
    syncSelectedMotorToState();
    chartHistory = [];
  });

  document.getElementById("moduleSelectAllBtn")?.addEventListener("click", () => {
    document
      .querySelectorAll(".module-motor-select")
      .forEach(checkbox => {
        checkbox.checked = true;
      });

    saveModuleMotorSettings();
  });

  document.getElementById("moduleClearSelectionBtn")?.addEventListener("click", () => {
    document
      .querySelectorAll(".module-motor-select")
      .forEach(checkbox => {
        checkbox.checked = false;
      });

    saveModuleMotorSettings();
  });

  document
  .getElementById("individualModeBtn")
  ?.addEventListener("click", () => {
    requestOperationMode("individual");
  });

  document
  .getElementById("moduleModeBtn")
  ?.addEventListener("click", () => {
    requestOperationMode("module");
  });

  document
  .getElementById("moduleStartBtn")
  ?.addEventListener("click", async () => {
    const command = buildModuleSequenceCommand();

    if (!command) {
      return;
    }

    console.log(
      "[Module Control] Sequence command:",
      command
    );

    addLog(
      "MODULE COMMAND SEND: " +
      JSON.stringify(command)
    );

    setText("moduleSequenceStatus", "SENDING");
    setText(
      "moduleSequenceStep",
      "Waiting for server validation"
    );

    try {
      const result = await sendCommand(command);

      console.log(
        "[Module Control] Server response:",
        result
      );

      setText("moduleSequenceStatus", "QUEUED");
      setText(
        "moduleSequenceStep",
        "Command queued on server"
      );
    }
    catch (error) {
      setText("moduleSequenceStatus", "ERROR");
      setText(
        "moduleSequenceStep",
        "Failed to send command"
      );
    }
  }); 

  document
    .getElementById("moduleStopBtn")
    ?.addEventListener(
      "click",
      stopModuleSequence
    );

  document
    .getElementById("moduleMotorTableBody")
    ?.addEventListener("change", saveModuleMotorSettings);  

  try {
    const res = await fetch("/api/state");
    const state = await res.json();
    updateState(state);
    addLog("Initial state loaded");
  } catch (e) { addLog("Initial state load failed"); }

  connectWS();
  
  // drawMotorChart("positionChart", "posTarget", "posCurrent", "Waiting for position data...");
  drawMotorChart("positionChart", "posTarget", "posCurrent", "Waiting for position data...", -360, 360);
  drawMotorChart("speedChart", "velTarget", "velCurrent", "Waiting for speed data...");
  drawMotorChart("currentChart", "curTarget", "curCurrent", "Waiting for current data...");
  updateRealtimeButtons();
  updateMotorControlModeUI();
}
window.addEventListener("load", init);
