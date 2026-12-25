"use strict";

const state = {
  status: null,
  statusAvailable: false,
  activeSource: null,
  selectedTopic: null,
  topicSelecting: false,
  topicRequest: null,
  topicTimer: null,
  statusRequest: null,
  dashboardRequest: null,
  logTimer: null,
  heartbeatTimer: null,
  heartbeatGeneration: null,
  controlGeneration: 0,
  controlStarting: false,
  controlStopping: false,
  controlStatusMessage: "",
  gamepadTimer: null,
  jogTimer: null,
  baseKeys: new Set(),
  baseLoop: null,
  gamepadPollInFlight: false,
  lastGamepadGrip: { left: null, right: null },
  gamepadGripLocked: { left: false, right: false },
  cartesianArm: null,
  cartesianSyncing: false,
  cartesianSyncFailedArm: null,
  cartesianCommandInFlight: false,
  lastCartesianCommand: 0,
  gyroDelta: { roll: 0, pitch: 0, yaw: 0 },
  gyroRawDps: [0, 0, 0],
  gyroInputAt: 0,
  gyroLastTimestampUs: null,
  gyroStream: null,
  gyroConnected: false,
  gripTimers: { left: null, right: null },
  toastTimer: null,
  topics: [],
  robotModelLoaded: false,
  robotModelLoading: false,
  robotModelLastAttempt: 0,
  robotModelEpoch: 0,
  robotModelFollowerWasRunning: false,
  logLoaded: false,
  logProcess: null,
  vrModelChosen: false,
  logSnapshot: [],
  logDisplayLines: [],
  logRequest: null,
  jointPresets: [],
  desktopJointGroups: new Map(),
  cameraPreviewTimer: null,
  cameraPreviewRequest: null,
  cameraPreviewCursor: { left: 0, head: 0, right: 0 },
  cameraPreviewActive: false,
  liveCameraChoice: null,
  foxgloveStarting: false,
  playbackVideos: [],
  playbackSyncing: false,
  playbackCameraChoice: null,
};

const VIDEO_CAMERA_ORDER = ["left", "head", "right"];
const VIDEO_CAMERA_LABELS = { left: "Left wrist", head: "Head", right: "Right wrist" };
const PAGE_TITLES = { dashboard: "Home", system: "Bringup", control: "Controls", foxglove: "Remote Operations", recordings: "Video", topics: "ROS Topics" };
const displayLayout = window.managerLayout;
const offlinePreview = window.location.protocol === "ai-worker-preview:";
const wideCameraView = window.matchMedia("(min-width: 660px) and (orientation: landscape), (min-width: 860px)");

const $ = (id) => document.getElementById(id);
const number = (value, digits = 3) => Number.isFinite(value) ? Number(value).toFixed(digits) : "—";
const clamp = (value, min, max) => Math.max(min, Math.min(max, value));

async function api(path, options = {}) {
  const headers = new Headers(options.headers || {});
  if (options.body !== undefined) headers.set("Content-Type", "application/json");
  const response = await fetch(path, {
    method: options.method || "GET",
    headers,
    credentials: "same-origin",
    cache: "no-store",
    signal: options.signal,
    keepalive: options.keepalive,
    body: options.body === undefined ? undefined : JSON.stringify(options.body),
  });
  let data = {};
  try { data = await response.json(); } catch { /* handled below */ }
  if (!response.ok) throw new Error(data.error || ("Request failed (" + response.status + ")"));
  return data;
}

function toast(message, isError = false) {
  const item = $("toast");
  item.textContent = message;
  item.classList.toggle("error", isError);
  item.classList.add("visible");
  clearTimeout(state.toastTimer);
  state.toastTimer = setTimeout(() => item.classList.remove("visible"), 4200);
}

function showApp() {
  setInterval(() => {
    if (!document.hidden) refreshStatus().catch(() => {});
  }, 2500);
  setInterval(() => {
    if (!document.hidden && isPage("dashboard")) refreshDashboard().catch(() => {});
  }, 30000);
  state.heartbeatTimer = setInterval(sendHeartbeat, 250);
  state.gamepadTimer = setInterval(pollGamepad, 40);
  refreshStatus().catch(() => {});
  refreshJointPresets().catch((error) => toast(error.message, true));
}

function setDot(id, value) {
  const node = $(id);
  node.classList.remove("good", "bad", "warn");
  if (value === true) node.classList.add("good");
  else if (value === false) node.classList.add("bad");
  else node.classList.add("warn");
}

function setPill(id, text, kind = "neutral") {
  const node = $(id);
  node.textContent = text;
  node.classList.remove("good", "bad", "warn", "neutral");
  node.classList.add(kind);
}

function profileLabel(profile) {
  return ({ sg2: "SG2", sh5: "SH5", sg2l_sh5r: "SG2 left · SH5 right" })[profile] || "No follower selected";
}

function setProcessDisplay(id, process, unknown) {
  const running = unknown ? null : Boolean(process?.running);
  const label = unknown ? "Status unavailable" : running ? "Running" : "Stopped";
  setPill(id, label, unknown ? "warn" : running ? "good" : "neutral");
  return running;
}

function refreshStatus(afterAction = false) {
  if (state.statusRequest) {
    return afterAction
      ? state.statusRequest.catch(() => {}).then(() => refreshStatus())
      : state.statusRequest;
  }
  state.statusRequest = readStatus().catch((error) => {
    state.statusAvailable = false;
    showConnection(false, "Status unavailable", error.message);
    if (state.activeSource || state.controlStarting) {
      stopControl(state.activeSource, "Controls disabled because robot status is unavailable.");
    } else {
      updateControlUI(null);
    }
    throw error;
  }).finally(() => { state.statusRequest = null; });
  return state.statusRequest;
}

async function readStatus() {
  const value = await api("/api/status");
  state.status = value;
  state.statusAvailable = true;
  showConnection(true, "Console connected");
  const ros = value.ros;
  const processes = ros ? ros.processes || {} : {};
  const zenohRunning = Boolean(value.zenoh && value.zenoh.running);
  const workerRunning = Boolean(value.ai_worker && value.ai_worker.running);
  const processesUnknown = workerRunning && !ros;
  const followerRunning = setProcessDisplay("bringup-pill", processes.follower, processesUnknown);
  const leaderRunning = setProcessDisplay("leader-pill", processes.leader, processesUnknown);
  const followerStopped = state.robotModelFollowerWasRunning && followerRunning === false;
  if (followerRunning !== null && state.robotModelFollowerWasRunning !== followerRunning) {
    state.robotModelEpoch += 1;
    state.robotModelFollowerWasRunning = followerRunning;
  }
  if (followerRunning === false && window.robotViewer && (state.robotModelLoaded || followerStopped)) {
    state.robotModelLoaded = false;
    window.robotViewer.clear();
    setRobotModelMessage("Start the follower to load the live 3D model.");
  }

  setPill("zenoh-pill", zenohRunning ? "Running" : (value.zenoh?.exists ? "Stopped" : "Not found"), zenohRunning ? "good" : "neutral");
  setDot("worker-dot", workerRunning);
  $("worker-status").textContent = workerRunning ? "Running" : (value.ai_worker && value.ai_worker.exists ? "Stopped" : "Not found");
  const followerSource = processes.follower?.managed_by === "s6" ? "Official service" : "Console service";
  const leaderSource = processes.leader?.managed_by === "s6" ? "Official service" : "Console service";
  $("follower-detail").textContent = followerRunning ? `${profileLabel(processes.follower.profile)} · ${followerSource}` : "";
  $("follower-detail").hidden = !followerRunning;
  $("leader-detail").textContent = leaderRunning ? leaderSource : "";
  $("leader-detail").hidden = !leaderRunning;
  setPill("active-profile", followerRunning ? profileLabel(processes.follower.profile) : processesUnknown ? "Follower status unavailable" : "Follower stopped",
    followerRunning ? "good" : processesUnknown ? "warn" : "neutral");
  setActionDisabled("start-robot", followerRunning !== false || leaderRunning !== false);
  setActionDisabled("stop-robot", followerRunning === false && leaderRunning === false);
  $("stop-robot").textContent = leaderRunning ? "Stop follower and LG2" : "Stop follower";
  const vrRunning = updateVr(value.vr_publisher, ros, followerRunning, leaderRunning, processesUnknown);
  setActionDisabled("start-leader", !followerRunning || leaderRunning !== false || vrRunning || Boolean(ros?.control_owner));
  setActionDisabled("stop-leader", leaderRunning === false);
  setActionDisabled("start-zenoh", zenohRunning);
  setActionDisabled("stop-zenoh", !zenohRunning || followerRunning !== false || leaderRunning !== false);
  if (!followerRunning && (state.activeSource || state.controlStarting)) {
    stopControl(state.activeSource, "Controls disabled because follower status is unavailable or the follower stopped.");
  }

  const rosConnected = Boolean(ros && ros.ros_connected);
  const fresh = Boolean(ros && ros.joint_feedback && ros.joint_feedback.available);
  const rosAgentError = value.ros_agent_error || "";
  setDot("ros-dot", rosConnected && fresh);
  $("ros-status").textContent = rosConnected ? (fresh ? "Healthy" : "Connected") : (rosAgentError ? "Bridge error" : "Waiting");
  $("ros-detail").textContent = fresh ? "Joint feedback is current" : (rosAgentError ? rosAgentError.split(/\r?\n/, 1)[0].slice(0, 96) : "Joint feedback unavailable");
  $("ros-detail").title = rosAgentError;
  const feedback = ros && ros.joint_feedback ? ros.joint_feedback : {};
  const jointTopicPresent = Number(feedback.publishers || 0) > 0;
  renderTopicHealth("camera-health-list", ros && ros.camera_health ? ros.camera_health : []);
  renderTopicHealth("lidar-health-list", ros && ros.lidar_health ? ros.lidar_health : []);
  renderTopicHealth("joint-health-list", ros ? [{
    label: "Joint position feedback",
    topic: feedback.topic || "/joint_states",
    present: Boolean(feedback.present),
    healthy: Boolean(feedback.available && jointTopicPresent),
    stale: jointTopicPresent && !feedback.available,
    missingLabel: "No publisher",
    detail: feedback.available ? (String(feedback.count || 0) + " robot joints updating") : "Waiting for recent joint data",
  }] : []);
  const routes = ros && ros.command_routes ? Object.values(ros.command_routes) : [];
  const cameraFeeds = ros && Array.isArray(ros.camera_health) ? ros.camera_health : [];
  const lidarFeeds = ros && Array.isArray(ros.lidar_health) ? ros.lidar_health : [];
  const healthyChecks = cameraFeeds.filter((item) => item.healthy).length +
    lidarFeeds.filter((item) => item.healthy).length +
    (fresh && jointTopicPresent ? 1 : 0) + routes.filter((route) => route.healthy).length;
  const totalChecks = ros ? cameraFeeds.length + lidarFeeds.length + 1 + routes.length : 0;
  setPill("ros-health-summary", !ros
    ? "Waiting for ROS"
    : (healthyChecks === totalChecks ? "All expected topics healthy" : (healthyChecks + "/" + totalChecks + " checks healthy")),
  ros && healthyChecks === totalChecks ? "good" : (ros ? "warn" : "neutral"));
  renderTopicHealth("joint-controller-health", routes.map((route) => ({
    label: route.label || "Joint controller",
    topic: route.topic,
    present: true,
    healthy: Boolean(route.healthy),
    missingLabel: "No controller",
    detail: route.healthy ? (Number(route.subscribers) === 1 ? "Controller listening" : (String(route.subscribers) + " controllers listening")) : "No controller is listening",
  })));
  renderBatteries(ros && ros.batteries ? ros.batteries : {});
  renderDashboardRobot(ros, followerRunning);
  updateGripperLabels();
  renderJointControls(ros && ros.joints ? ros.joints : []);
  renderJointPresets();
  updateFoxglove(ros && ros.processes ? ros.processes.foxglove : null);
  updateRecordingStatus(ros && ros.processes ? ros.processes.video_record : null);
  if (window.robotViewer && ros && Array.isArray(ros.joints)) window.robotViewer.setJoints(ros.joints);
  if (isVisibleView("system", "system", "logs") && !state.logLoaded) refreshLogs();
  if (isVisibleView("system", "system", "model") && !processesUnknown && !state.robotModelLoaded) {
    loadRobotModel().catch((error) => setRobotModelMessage(error.message, true));
  }
}

function formatSystemBytes(value) {
  if (!Number.isFinite(value)) return "—";
  const units = ["B", "KB", "MB", "GB", "TB"];
  let size = value;
  let index = 0;
  while (size >= 1024 && index < units.length - 1) { size /= 1024; index += 1; }
  return size.toFixed(index === 0 ? 0 : 1) + " " + units[index];
}

function appendTableMessage(body, columns, message) {
  const row = document.createElement("tr");
  const cell = document.createElement("td");
  cell.colSpan = columns;
  cell.className = "muted";
  cell.textContent = message;
  row.append(cell);
  body.replaceChildren(row);
}

function refreshDashboard() {
  if (!state.dashboardRequest) {
    state.dashboardRequest = readDashboard().catch((error) => {
      $("dashboard-host-subtitle").textContent = "Host information unavailable. " + error.message;
      throw error;
    }).finally(() => { state.dashboardRequest = null; });
  }
  return state.dashboardRequest;
}

async function readDashboard() {
  const data = await api("/api/dashboard");
  const host = data.host || {};
  const internet = data.internet || {};
  const memory = host.memory || {};
  const storage = host.storage || {};
  $("dashboard-host-title").textContent = host.hostname || "Robot PC";
  $("dashboard-host-subtitle").textContent = host.os || "Host information unavailable";
  $("dashboard-os").textContent = host.os || "Unknown";
  $("dashboard-architecture").textContent = host.architecture || "Unknown";
  $("dashboard-cpu-model").textContent = host.cpu_model || "Unknown";
  const internetStatus = $("dashboard-internet-status");
  internetStatus.textContent = internet.connected === true
    ? "Connected"
    : (internet.connected === false ? "No access" : "Unknown");
  internetStatus.title = internet.detail || "Internet connectivity could not be checked.";
  internetStatus.classList.remove("dashboard-internet-connected", "dashboard-internet-unavailable", "dashboard-internet-unknown");
  internetStatus.classList.add(internet.connected === true
    ? "dashboard-internet-connected"
    : (internet.connected === false ? "dashboard-internet-unavailable" : "dashboard-internet-unknown"));
  $("dashboard-docker-version").textContent = data.docker && data.docker.available
    ? (data.docker.server_version || "Available")
    : "Unavailable";
  setPill("dashboard-docker-pill", data.docker && data.docker.available ? "Docker online" : "Docker unavailable", data.docker && data.docker.available ? "good" : "bad");
  $("dashboard-cpu").textContent = Number.isFinite(host.load_1m) ? host.load_1m.toFixed(2) : "—";
  $("dashboard-cpu-detail").textContent = "1 minute load · " + (host.cpu_count || "?") + " logical cores";
  $("dashboard-memory").textContent = Number.isFinite(memory.percent) ? Math.round(memory.percent) + "%" : "—";
  $("dashboard-memory-detail").textContent = formatSystemBytes(memory.used) + " used / " + formatSystemBytes(memory.total);
  $("dashboard-storage").textContent = Number.isFinite(storage.percent) ? Math.round(storage.percent) + "%" : "—";
  $("dashboard-storage-detail").textContent = formatSystemBytes(storage.free) + " free / " + formatSystemBytes(storage.total);
  $("dashboard-temperature").textContent = Number.isFinite(host.temperature_c) ? host.temperature_c.toFixed(1) + " °C" : "—";

  const containers = Array.isArray(data.containers) ? data.containers : [];
  const containerRows = $("dashboard-container-rows");
  const runningContainers = containers.filter((container) => container.state === "running").length;
  const stoppedContainers = containers.length - runningContainers;
  const containerOverview = $("dashboard-container-overview");
  const containerOverviewDetail = $("dashboard-container-overview-detail");
  containerOverview.classList.remove("dashboard-metric-good", "dashboard-metric-warn", "dashboard-metric-bad");
  if (!data.docker || !data.docker.available) {
    containerOverview.textContent = "Unavailable";
    containerOverviewDetail.textContent = data.docker && data.docker.error ? data.docker.error : "Docker status unavailable";
    containerOverview.classList.add("dashboard-metric-bad");
  } else {
    containerOverview.textContent = runningContainers + " running";
    containerOverviewDetail.textContent = containers.length + " total · " + stoppedContainers + " not running";
    containerOverview.classList.add(containers.length && runningContainers === containers.length ? "dashboard-metric-good" : (runningContainers ? "dashboard-metric-warn" : "dashboard-metric-bad"));
  }
  const containerSummary = containers.length
    ? runningContainers + " running · " + stoppedContainers + " not running"
    : "No containers";
  setPill(
    "dashboard-container-count",
    containerSummary,
    containers.length
      ? (runningContainers === containers.length ? "good" : (runningContainers ? "warn" : "bad"))
      : (data.docker && data.docker.available ? "warn" : "bad"),
  );
  if (!containers.length) {
    appendTableMessage(containerRows, 3, data.docker && data.docker.error ? data.docker.error : "No Docker containers found.");
  } else {
    containerRows.replaceChildren();
    containers.forEach((container) => {
      const row = document.createElement("tr");
      const nameCell = document.createElement("td");
      nameCell.className = "container-name";
      nameCell.textContent = container.name || "Unknown container";

      const stateCell = document.createElement("td");
      stateCell.className = "container-state-cell";
      const stateName = String(container.state || "unknown").toLowerCase();
      const statePill = document.createElement("span");
      statePill.className = "pill " + (stateName === "running" ? "good" : (["created", "restarting", "paused"].includes(stateName) ? "warn" : "bad"));
      statePill.textContent = stateName.charAt(0).toUpperCase() + stateName.slice(1);
      const stateDetail = document.createElement("small");
      stateDetail.className = "container-state-detail";
      stateDetail.textContent = container.status || "Status unavailable";
      stateCell.append(statePill, stateDetail);

      const imageCell = document.createElement("td");
      imageCell.className = "container-image";
      imageCell.textContent = container.image || "—";
      row.append(nameCell, stateCell, imageCell);
      containerRows.append(row);
    });
  }

  const versions = Array.isArray(data.versions) ? data.versions : [];
  const versionRows = $("dashboard-version-rows");
  if (!versions.length) {
    appendTableMessage(versionRows, 3, "Version information unavailable.");
  } else {
    versionRows.replaceChildren();
    versions.forEach((version) => {
      const row = document.createElement("tr");
      [version.component, version.installed, version.update_status].forEach((value) => {
        const cell = document.createElement("td");
        cell.textContent = value || "—";
        row.append(cell);
      });
      versionRows.append(row);
    });
  }
}

function renderDashboardRobot(ros, followerRunning) {
  const follower = ros?.processes?.follower;
  $("dashboard-robot-profile").textContent = followerRunning && follower?.profile ? profileLabel(follower.profile) : "—";
  setPill("dashboard-robot-pill", followerRunning ? "Follower running" : followerRunning === null ? "Status unavailable" : "Follower stopped",
    followerRunning ? "good" : followerRunning === null ? "warn" : "neutral");
  $("dashboard-leader-status").textContent = followerRunning === null ? "Status unavailable" : ros?.processes?.leader?.running ? "Running" : "Stopped";
  $("dashboard-ros-status").textContent = ros?.ros_connected
    ? (ros.joint_feedback?.available ? "Live" : "Waiting for joints")
    : "Waiting for ROS 2";
}

function setRobotModelMessage(message, error = false, showRetry = error) {
  const status = $("robot-viewer-status");
  status.textContent = error ? "Model unavailable" : "Waiting for robot description";
  status.className = "pill " + (error ? "bad" : "neutral");
  $("robot-viewer-message-text").textContent = message;
  $("robot-model-retry").classList.toggle("hidden", !showRetry);
  $("robot-viewer-message").classList.remove("hidden");
  $("robot-zoom-out").disabled = true;
  $("robot-zoom-in").disabled = true;
}

async function loadRobotModel(force = false) {
  if (!window.robotViewer || state.robotModelLoading || (state.robotModelLoaded && !force)) return;
  if (!force && Date.now() - state.robotModelLastAttempt < 5000) return;
  const follower = currentRos() && currentRos().processes ? currentRos().processes.follower : null;
  if (!follower || !follower.running) {
    window.robotViewer.clear();
    state.robotModelLoaded = false;
    setRobotModelMessage("Start the follower to load the live 3D model.");
    return;
  }
  const requestEpoch = state.robotModelEpoch;
  state.robotModelLoading = true;
  state.robotModelLastAttempt = Date.now();
  setRobotModelMessage("Reading the active /robot_description…");
  try {
    const model = await api("/api/robot/model");
    const latestFollower = currentRos() && currentRos().processes ? currentRos().processes.follower : null;
    if (requestEpoch !== state.robotModelEpoch || !latestFollower || !latestFollower.running) return;
    if (!model.available || !model.description) {
      setRobotModelMessage(model.message || "Robot description is not available yet.", false, true);
      return;
    }
    setRobotModelMessage("Loading URDF meshes…");
    await window.robotViewer.load(model.description);
    const activeFollower = currentRos() && currentRos().processes ? currentRos().processes.follower : null;
    if (requestEpoch !== state.robotModelEpoch || !activeFollower || !activeFollower.running) {
      window.robotViewer.clear();
      return;
    }
    state.robotModelLoaded = true;
    $("robot-viewer-status").textContent = model.name || "URDF loaded";
    $("robot-viewer-status").className = "pill good";
    $("robot-model-retry").classList.add("hidden");
    $("robot-viewer-message").classList.add("hidden");
    $("robot-zoom-out").disabled = false;
    $("robot-zoom-in").disabled = false;
    window.robotViewer.resize();
    const ros = currentRos();
    if (ros && Array.isArray(ros.joints)) window.robotViewer.setJoints(ros.joints);
  } catch (error) {
    if (requestEpoch === state.robotModelEpoch) setRobotModelMessage(error.message, true);
  } finally {
    state.robotModelLoading = false;
  }
}

function renderBatteries(batteries) {
  const host = $("battery-health");
  host.replaceChildren();
  const entries = Object.entries(batteries || {});
  if (!entries.length) {
    const empty = document.createElement("div");
    empty.className = "sensor-row muted";
    empty.textContent = "No battery data received";
    host.append(empty);
    return;
  }
  entries.forEach(([topic, value]) => {
    const row = document.createElement("div");
    row.className = "sensor-row";
    const label = document.createElement("span");
    const side = value && value.side ? value.side : (topic.match(/\/battery\/(left|right)\//i) || [])[1];
    label.textContent = side ? (side[0].toUpperCase() + side.slice(1) + " battery") : "Battery";
    const reading = document.createElement("strong");
    const percentage = value && value.percentage;
    const present = Boolean(value && value.present);
    const parts = [];
    if (percentage === null || percentage === undefined) parts.push(present ? "Waiting for data" : "No topic");
    else parts.push(Math.round(percentage * 100) + "%");
    if (percentage !== null && percentage !== undefined && value && !value.fresh) parts.push("stale");
    reading.textContent = parts.join(" · ");
    row.append(label, reading);
    host.append(row);
  });
}

function renderTopicHealth(hostId, items) {
  const host = $(hostId);
  host.replaceChildren();
  if (!items.length) {
    const empty = document.createElement("div");
    empty.className = "muted topic-health-empty";
    empty.textContent = "Waiting for ROS status";
    host.append(empty);
    return;
  }
  items.forEach((item) => {
    const row = document.createElement("div");
    row.className = "topic-health-row";
    const info = document.createElement("div");
    info.className = "topic-health-info";
    const label = document.createElement("strong");
    label.textContent = item.label;
    const topic = document.createElement("code");
    topic.textContent = item.topic || "—";
    const detail = document.createElement("small");
    detail.textContent = item.detail || "";
    info.append(label, topic);
    if (item.detail) info.append(detail);

    const status = document.createElement("span");
    status.className = "pill " + (item.healthy ? "good" : (item.stale ? "warn" : "bad"));
    status.textContent = item.healthy
      ? "Healthy"
      : (item.stale ? "No recent data" : (item.present ? (item.missingLabel || "No publisher") : "Not found"));
    row.append(info, status);
    host.append(row);
  });
}

function currentRos() {
  return state.statusAvailable ? state.status.ros : null;
}

function controlJoints() {
  const ros = currentRos();
  return (ros && ros.joints ? ros.joints : []).filter((joint) =>
    joint.available && (joint.name.startsWith("arm_l_joint") || joint.name.startsWith("arm_r_joint") ||
      joint.name.startsWith("head_joint") || joint.name === "lift_joint")
  );
}

function groupForJoint(name) {
  if (name.startsWith("arm_l_joint")) return "arm_l";
  if (name.startsWith("arm_r_joint")) return "arm_r";
  if (name.startsWith("head_joint")) return "head";
  if (name === "lift_joint") return "lift";
  return "other";
}

const groupLabels = { arm_l: "Left arm", arm_r: "Right arm", head: "Head", lift: "Lift" };

function renderJointControls(joints) {
  const available = joints.filter((joint) => joint.available &&
    (joint.name.startsWith("arm_l_joint") || joint.name.startsWith("arm_r_joint") ||
      joint.name.startsWith("head_joint") || joint.name === "lift_joint"));
  renderJointControlRows(available);
  const selectedAvailable = Boolean(available.length);
  $("joint-availability").textContent = selectedAvailable
    ? "Drag a slider or enter a target value, then select Set. Live positions and robot joint limits are shown for each joint."
    : "No active joint controllers or fresh joint feedback are available.";
}

function jointOrder(a, b) {
  const groupOrder = ["arm_l", "arm_r", "head", "lift"];
  const groupDifference = groupOrder.indexOf(groupForJoint(a.name)) - groupOrder.indexOf(groupForJoint(b.name));
  if (groupDifference !== 0) return groupDifference;
  const aNumber = Number((a.name.match(/(\d+)$/) || [])[1] || 0);
  const bNumber = Number((b.name.match(/(\d+)$/) || [])[1] || 0);
  return aNumber - bNumber || a.name.localeCompare(b.name);
}

function jointShortLabel(joint) {
  if (joint.name === "lift_joint") return "Lift";
  const numberPart = (joint.name.match(/(\d+)$/) || [])[1];
  return numberPart ? "Joint " + numberPart : joint.name;
}

function jointDisplayPosition(value, unit, digits = 1) {
  if (!Number.isFinite(value)) return "—";
  return unit === "m" ? (value * 1000).toFixed(digits) : (value * 180 / Math.PI).toFixed(digits);
}

function jointDisplayLimit(value, unit) {
  return unit === "m" ? value * 1000 : value * 180 / Math.PI;
}

function jointRosPosition(value, unit) {
  return unit === "m" ? value / 1000 : value * Math.PI / 180;
}

function updateJointPrecision() {
  const step = Number($("joint-step").value);
  document.querySelectorAll(".joint-target-slider, .joint-target-number").forEach((input) => {
    input.step = String(step);
  });
}

function selectedMotionScale() {
  const scale = Number($("joint-motion-speed").value);
  return Number.isFinite(scale) && scale > 0 ? scale : 0.5;
}

function motionDurationForTargets(targets) {
  const joints = currentRos() && Array.isArray(currentRos().joints) ? currentRos().joints : [];
  const jointsByName = new Map(joints.map((joint) => [joint.name, joint]));
  const scale = selectedMotionScale();
  let seconds = 0;
  for (const [name, target] of Object.entries(targets)) {
    const joint = jointsByName.get(name);
    if (!joint || !Number.isFinite(joint.position)) continue;
    const speed = joint.unit === "m"
      ? 0.04
      : (name.startsWith("finger_") ? 0.55 : 0.35);
    seconds = Math.max(seconds, Math.abs(Number(target) - joint.position) / (speed * scale));
  }
  return clamp(seconds || 0.5, 0.5, 30.0);
}

function renderJointControlRows(joints) {
  const host = $("joint-controls-list");
  const sorted = [...joints].sort(jointOrder);
  const signature = sorted.map((joint) => joint.name + ":" + joint.unit).join("|");
  const currentByName = new Map(sorted.map((joint) => [joint.name, joint]));

  if (host.dataset.signature !== signature) {
    const openGroups = new Map(Array.from(host.querySelectorAll(".joint-control-group"), (group) => [group.dataset.group, group.open]));
    host.replaceChildren();
    host.dataset.signature = signature;
    if (!sorted.length) {
      const empty = document.createElement("p");
      empty.className = "joint-controls-empty";
      empty.textContent = "Joint controls appear when the robot reports active joint feedback.";
      host.append(empty);
      return;
    }

    let mobileGroup = [...openGroups].find(([, open]) => open)?.[0];
    if (!openGroups.size || (mobileGroup && !sorted.some((joint) => groupForJoint(joint.name) === mobileGroup))) {
      mobileGroup = groupForJoint(sorted[0].name);
    }
    ["arm_l", "arm_r", "head", "lift"].forEach((groupName) => {
      const members = sorted.filter((joint) => groupForJoint(joint.name) === groupName);
      if (!members.length) return;
      const group = document.createElement("details");
      group.className = "joint-control-group";
      group.dataset.group = groupName;
      group.open = displayLayout.isMobile() ? groupName === mobileGroup : (openGroups.get(groupName) ?? true);
      const summary = document.createElement("summary");
      const title = document.createElement("strong");
      title.textContent = groupLabels[groupName] || groupName;
      const count = document.createElement("span");
      count.textContent = members.length + (members.length === 1 ? " joint" : " joints");
      summary.append(title, count);
      const rows = document.createElement("div");
      rows.className = "joint-control-rows";
      members.forEach((joint) => {
        const row = document.createElement("div");
        row.className = "joint-control-row";
        row.dataset.joint = joint.name;

        const name = document.createElement("div");
        name.className = "joint-control-name";
        const shortName = document.createElement("strong");
        shortName.textContent = jointShortLabel(joint);
        const rosName = document.createElement("small");
        rosName.textContent = joint.name;
        name.append(shortName, rosName);

        const position = document.createElement("div");
        position.className = "joint-control-position";
        const value = document.createElement("strong");
        value.className = "joint-live-value";
        value.dataset.joint = joint.name;
        value.textContent = jointDisplayPosition(joint.position, joint.unit) + (joint.unit === "m" ? " mm" : "°");
        position.append(value);

        const slider = document.createElement("input");
        slider.type = "range";
        slider.className = "joint-target-slider";
        slider.dataset.joint = joint.name;
        slider.dataset.unit = joint.unit;
        slider.min = String(jointDisplayLimit(joint.lower, joint.unit));
        slider.max = String(jointDisplayLimit(joint.upper, joint.unit));
        slider.step = String(Number($("joint-step").value));
        slider.value = String(jointDisplayPosition(joint.position, joint.unit));
        slider.disabled = state.activeSource !== "browser";
        slider.setAttribute("aria-label", "Target " + joint.name);

        const numeric = document.createElement("input");
        numeric.type = "number";
        numeric.inputMode = "decimal";
        numeric.className = "joint-target-number";
        numeric.dataset.joint = joint.name;
        numeric.dataset.unit = joint.unit;
        numeric.min = slider.min;
        numeric.max = slider.max;
        numeric.step = slider.step;
        numeric.value = slider.value;
        numeric.disabled = state.activeSource !== "browser";
        numeric.setAttribute("aria-label", "Direct target value for " + joint.name + (joint.unit === "m" ? " in millimeters" : " in degrees"));

        const setButton = document.createElement("button");
        setButton.type = "button";
        setButton.className = "button secondary joint-set-button";
        setButton.dataset.joint = joint.name;
        setButton.textContent = "Set";
        setButton.disabled = state.activeSource !== "browser";

        const jogButtons = document.createElement("div");
        jogButtons.className = "joint-jog-buttons";
        [-1, 1].forEach((direction) => {
          const jogButton = document.createElement("button");
          jogButton.type = "button";
          jogButton.className = "button secondary joint-jog-button";
          jogButton.dataset.joint = joint.name;
          jogButton.dataset.direction = String(direction);
          jogButton.textContent = direction < 0 ? "−" : "+";
          jogButton.title = "Hold to jog " + (direction < 0 ? "down" : "up");
          jogButton.setAttribute("aria-label", "Jog " + jointShortLabel(joint) + " " + (direction < 0 ? "down" : "up"));
          jogButton.disabled = state.activeSource !== "browser";
          jogButtons.append(jogButton);
        });

        row.append(name, position, slider, numeric, jogButtons, setButton);
        rows.append(row);
      });
      group.append(summary, rows);
      host.append(group);
    });
    return;
  }

  host.querySelectorAll(".joint-live-value").forEach((node) => {
    const joint = currentByName.get(node.dataset.joint);
    if (!joint) return;
    const display = jointDisplayPosition(joint.position, joint.unit);
    node.textContent = display + (joint.unit === "m" ? " mm" : "°");
    if (state.activeSource !== "browser") {
      const row = node.closest(".joint-control-row");
      const slider = row && row.querySelector(".joint-target-slider");
      const numeric = row && row.querySelector(".joint-target-number");
      if (slider && numeric) {
        const target = clamp(Number(display), Number(slider.min), Number(slider.max));
        slider.value = String(target);
        numeric.value = String(target);
      }
    }
  });
}

function syncJointGroupLayout() {
  const groups = Array.from($("joint-controls-list").querySelectorAll(".joint-control-group"));
  if (displayLayout.isMobile()) {
    state.desktopJointGroups = new Map(groups.map((group) => [group.dataset.group, group.open]));
    const openGroup = groups.find((group) => group.open);
    groups.forEach((group) => { group.open = group === openGroup; });
  } else {
    groups.forEach((group) => { group.open = state.desktopJointGroups.get(group.dataset.group) ?? true; });
  }
}

function updateGripperLabels() {
  const profile = $("profile-select").value || (currentRos() && currentRos().follower_profile);
  const leftLabel = profile === "sh5" ? "Left · SH5 hand" : "Left · 2F gripper";
  const rightLabel = profile === "sg2" ? "Right · 2F gripper" : "Right · SH5 hand";
  const left = $("gripper-left-label");
  const right = $("gripper-right-label");
  if (left) left.textContent = leftLabel;
  if (right) right.textContent = rightLabel;
}

function updateControlUI(ros) {
  const owner = ros ? ros.control_owner : null;
  const sourceLabel = (source) => source === "browser" ? "Browser + Keyboard" : source === "gamepad" ? "Gamepad" : source;
  if (state.controlStopping) {
    setPill("control-owner-pill", "Stopping", "warn");
  } else if (!state.activeSource && owner) {
    setPill("control-owner-pill", "Active: " + sourceLabel(owner), "warn");
  } else if (state.activeSource) {
    setPill("control-owner-pill", "Enabled: " + sourceLabel(state.activeSource), "good");
  } else {
    setPill("control-owner-pill", "Disabled", "neutral");
  }
  const source = $("control-source").value;
  const browserSelected = source === "browser";
  $("mode-browser").classList.toggle("active", browserSelected);
  $("mode-browser").setAttribute("aria-pressed", String(browserSelected));
  $("mode-gamepad").classList.toggle("active", !browserSelected);
  $("mode-gamepad").setAttribute("aria-pressed", String(!browserSelected));
  $("browser-mode-panel").classList.toggle("hidden", !browserSelected);
  $("gamepad-mode-panel").classList.toggle("hidden", browserSelected);
  const ownsControl = state.activeSource === source;
  const followerRunning = Boolean(ros && ros.processes && ros.processes.follower && ros.processes.follower.running);
  const jointFeedbackReady = Boolean(ros && ros.joint_feedback && ros.joint_feedback.available);
  const vrRunning = Boolean(ros?.processes?.vr_controller?.running);
  $("enable-control").disabled = vrRunning || state.controlStarting || state.controlStopping || Boolean(state.activeSource || owner) ||
    !followerRunning || !jointFeedbackReady || Boolean(ros && ros.processes && ros.processes.leader && ros.processes.leader.running);
  $("enable-control").textContent = state.controlStarting ? "Enabling…" : ownsControl ? "Controls enabled" : "Enable controls";
  $("disable-control").disabled = state.controlStopping || !(state.activeSource || state.controlStarting);
  const browserEnabled = state.activeSource === "browser";
  $("joint-controls-list").querySelectorAll(".joint-target-slider, .joint-target-number, .joint-set-button, .joint-jog-button").forEach((control) => { control.disabled = !browserEnabled; });
  $("gripper-left").disabled = !browserEnabled;
  $("gripper-right").disabled = !browserEnabled;
  const hasJointFeedback = Boolean(ros && ros.joint_feedback && ros.joint_feedback.available);
  const hasAvailableJoints = Boolean(ros && Array.isArray(ros.joints) && ros.joints.some((joint) => joint.available));
  setActionDisabled("save-joint-preset", !hasJointFeedback || !hasAvailableJoints);
  const presetSelected = Boolean($("joint-preset-select").value);
  setActionDisabled("load-joint-preset", !browserEnabled || !presetSelected);
  setActionDisabled("delete-joint-preset", !presetSelected);
  const leaderRunning = Boolean(ros && ros.processes && ros.processes.leader && ros.processes.leader.running);
  const moveit = ros && ros.processes ? ros.processes.moveit : null;
  const moveitRunning = Boolean(moveit && moveit.running);
  const cartesianReady = Boolean(ros && ros.cartesian_ready);
  setPill("moveit-pill", cartesianReady ? "IK ready" : (moveitRunning ? "Starting" : "Stopped"), cartesianReady ? "good" : (moveitRunning ? "warn" : "neutral"));
  setActionDisabled("start-moveit", moveitRunning || !followerRunning || leaderRunning);
  setActionDisabled("stop-moveit", !moveitRunning || moveit.managed_by === "external");
  $("moveit-detail").textContent = moveitRunning
    ? (ros && ros.cartesian_status ? ros.cartesian_status : "MoveIt is starting.")
    : "Start MoveIt after follower bringup to enable end-effector control.";
  const message = leaderRunning
    ? "Stop the LG2 leader before enabling manual controls."
    : vrRunning ? "Stop VR teleop before enabling manual controls." : (state.activeSource === "browser"
      ? "Browser joint and gripper controls plus keyboard base motion are enabled. Controls stop if you leave this page, the browser loses focus, or the connection drops."
      : (state.activeSource === "gamepad"
        ? "Gamepad enabled: left stick drives linear XY, right stick turns and moves the lift, and the D-pad moves the head. LB/RB select an arm; LT/RT control grippers after you release the arm bumper."
        : (state.controlStatusMessage || (owner ? sourceLabel(owner) + " already holds motion control." : followerRunning && jointFeedbackReady
          ? "Enable Browser + Keyboard for browser joints and keyboard base control, or Gamepad for controller control."
          : "Start the follower and wait for fresh joint feedback before enabling motion controls."))));
  if ($("control-message").textContent !== message) $("control-message").textContent = message;
}

async function selectControlMode(source) {
  if ($("control-source").value === source) return;
  if (state.activeSource || state.controlStarting) await stopControl();
  $("control-source").value = source;
  state.controlStatusMessage = "";
  updateControlUI(currentRos());
}

const VR_HELP = {
  sg2: "Hold both grips and press X + A to engage; release a grip to pause. The thumbsticks move the head, lift and base even without the grips.",
  sh5: "Pinch with one hand and make a fist with the other for 3 seconds to engage or pause. The hands can open on their own while paused, so keep them empty.",
};
// What the chosen VR mode leaves unmoved on each follower profile.
const VR_LIMITS = {
  sg2: { sh5: "The grippers do not move in this mode." },
  sh5: { sg2: "The hands do not move in this mode." },
  sg2l_sh5r: { sg2: "The right hand does not move in this mode.", sh5: "The left gripper does not move in this mode." },
};

function updateVr(publisher, ros, followerRunning, leaderRunning, unknown) {
  const controller = ros?.processes?.vr_controller;
  const publisherRunning = Boolean(publisher?.running);
  const controllerRunning = Boolean(controller?.running);
  const running = publisherRunning && controllerRunning;
  const any = publisherRunning || controllerRunning;
  setPill("vr-pill", running ? "Running" : any ? "Partly running" : unknown ? "Status unavailable" : "Stopped",
    running ? "good" : any || unknown ? "warn" : "neutral");
  const profile = followerRunning ? ros?.processes?.follower?.profile : null;
  // Show the running mode; otherwise suggest one for the profile until the user picks.
  const select = $("vr-model");
  if (publisher?.model) select.value = publisher.model;
  else if (!state.vrModelChosen && profile) select.value = profile === "sg2" ? "sg2" : "sh5";
  select.disabled = any;
  $("vr-detail").textContent = any && !running
    ? `Only the ${publisherRunning ? "VR publisher" : "motion controller"} is running. Check the process logs, then stop VR and start it again.`
    : profile ? [VR_HELP[select.value], VR_LIMITS[profile]?.[select.value]].filter(Boolean).join(" ") : "Start the follower first.";
  $("vr-url").textContent = `https://${location.hostname}:8012?ws=wss://${location.hostname}:8012`;
  setActionDisabled("start-vr", any || !followerRunning || leaderRunning !== false || Boolean(ros?.control_owner));
  setActionDisabled("stop-vr", !any);
  return any;
}

function updateFoxglove(process) {
  const running = Boolean(process && process.running);
  const external = Boolean(process && process.managed_by === "external");
  setPill("foxglove-pill", state.foxgloveStarting ? "Checking / installing" : (external ? "Running elsewhere" : (running ? "Running" : "Stopped")), state.foxgloveStarting ? "warn" : (running ? "good" : "neutral"));
  $("start-foxglove").disabled = running || state.foxgloveStarting;
  setActionDisabled("stop-foxglove", !running || external);
  if (offlinePreview) return;
  const socketUrl = "ws://" + window.location.hostname + ":8765";
  $("foxglove-url").textContent = socketUrl;
  const deepLink = new URL("foxglove://open");
  deepLink.searchParams.set("ds", "foxglove-websocket");
  deepLink.searchParams.set("ds.url", socketUrl);
  $("open-foxglove").href = deepLink.toString();
  const launcherPath = "$HOME/projects/ai_worker/custom/pc/foxglove/scripts/connect_foxglove.sh";
  const fallbackPath = "$HOME/ai_worker/custom/pc/foxglove/scripts/connect_foxglove.sh";
  const quotedHost = "'" + window.location.hostname.replace(/'/g, "'\\''") + "'";
  $("foxglove-launch-command").textContent = `launcher="${launcherPath}"; [ -f "$launcher" ] || launcher="${fallbackPath}"; bash "$launcher" ${quotedHost}`;
}

function updateRecordingStatus(process) {
  const running = Boolean(process && process.running);
  const selected = new Set(running && Array.isArray(process.cameras) ? process.cameras : []);
  setPill("recording-pill", running ? "Recording" : "Ready", running ? "bad" : "neutral");
  $("mobile-recording-indicator").classList.toggle("hidden", !running);
  setActionDisabled("start-recording", running);
  setActionDisabled("stop-recording", !running);
  VIDEO_CAMERA_ORDER.forEach((camera) => {
    const tile = document.querySelector('.video-camera-tile[data-camera="' + camera + '"]');
    const indicator = $("camera-" + camera + "-rec");
    const recording = running && selected.has(camera);
    if (tile) tile.classList.toggle("is-recording", recording);
    if (indicator) indicator.classList.toggle("hidden", !recording);
  });
}

function showConnection(online, message, error = "") {
  setDot("connection-dot", online);
  if (online && offlinePreview) message = "Simulated data";
  if ($("connection-label").textContent !== message) $("connection-label").textContent = message;
  const statusError = $("status-error");
  statusError.textContent = error ? (state.status ? "Showing the last available robot status. " : "") + error : "";
  statusError.classList.toggle("hidden", !error);
}

function resetLogs() {
  state.logRequest?.abort();
  state.logRequest = null;
  state.logLoaded = false;
  state.logProcess = null;
  state.logSnapshot = [];
  state.logDisplayLines = [];
  $("log-output").textContent = "Loading process output…";
  $("log-error").classList.add("hidden");
  setPill("log-state-pill", "Loading", "neutral");
}

async function refreshLogs() {
  if (state.logRequest || !isVisibleView("system", "system", "logs")) return;
  const role = $("log-role").value;
  const request = new AbortController();
  state.logRequest = request;
  try {
    const result = await api("/api/logs?role=" + encodeURIComponent(role), { signal: request.signal });
    if (request.signal.aborted) return;
    const lines = Array.isArray(result.lines) ? result.lines : [];
    const command = Array.isArray(result.command) && result.command.length ? "$ " + formatCommand(result.command) : "";
    const process = result.started_at ?? result.managed_by ?? command;
    const newProcess = !state.logLoaded || state.logProcess !== process;
    if (newProcess) {
      state.logProcess = process;
      state.logSnapshot = lines.slice();
      state.logDisplayLines = [];
      if (command) state.logDisplayLines.push(command, "");
      else if (result.managed_by === "s6") state.logDisplayLines.push("[Cyclo Manager service: " + role + "]", "");
      state.logDisplayLines.push(...lines);
      state.logLoaded = true;
    } else {
      const overlap = commonLogOverlap(state.logSnapshot, lines);
      state.logDisplayLines.push(...lines.slice(overlap));
      state.logSnapshot = lines.slice();
    }
    if (state.logDisplayLines.length > 5000) state.logDisplayLines = state.logDisplayLines.slice(-5000);
    const output = $("log-output");
    const follow = $("log-follow").checked && (newProcess || output.scrollHeight - output.clientHeight - output.scrollTop < 12);
    const scrollTop = output.scrollTop;
    const text = state.logDisplayLines.length
      ? state.logDisplayLines.join("\n")
      : (result.running ? "Waiting for process output…" : "No process output captured.");
    if (output.textContent !== text) {
      output.textContent = text;
      output.scrollTop = follow ? output.scrollHeight : scrollTop;
    }
    $("log-error").classList.add("hidden");
    setPill("log-state-pill", result.running ? "Running" : (lines.length ? "Stopped" : "No process"), result.running ? "good" : (lines.length ? "neutral" : "warn"));
  } catch (error) {
    if (request.signal.aborted) return;
    $("log-error").textContent = error.message;
    $("log-error").classList.remove("hidden");
    setPill("log-state-pill", "Unavailable", "warn");
    if (!state.logLoaded) $("log-output").textContent = "Process output unavailable.";
  } finally {
    if (state.logRequest === request) state.logRequest = null;
  }
}

function formatCommand(argumentsList) {
  return argumentsList.map((argument) => {
    const value = String(argument);
    if (/^[A-Za-z0-9_./:=+,-]+$/.test(value)) return value;
    return "'" + value.replace(/'/g, "'\\''") + "'";
  }).join(" ");
}

function commonLogOverlap(previous, current) {
  const maximum = Math.min(previous.length, current.length);
  for (let size = maximum; size > 0; size -= 1) {
    let matches = true;
    for (let index = 0; index < size; index += 1) {
      if (previous[previous.length - size + index] !== current[index]) { matches = false; break; }
    }
    if (matches) return size;
  }
  return 0;
}

function syncSystemViews() {
  if (isVisibleView("system", "system", "logs")) {
    if (!state.logTimer) {
      refreshLogs();
      state.logTimer = setInterval(() => {
        if (state.status?.ai_worker?.running) refreshLogs();
      }, 700);
    }
  } else {
    clearInterval(state.logTimer);
    state.logTimer = null;
    state.logRequest?.abort();
    state.logRequest = null;
  }
  if (isVisibleView("system", "system", "model")) {
    window.robotViewer?.resize();
    loadRobotModel().catch((error) => setRobotModelMessage(error.message, true));
  }
}

async function post(path, body = {}) {
  const stopping = path === "/api/control/stop";
  const result = await api(path, {
    method: "POST",
    body,
    keepalive: stopping,
    signal: stopping ? AbortSignal.timeout?.(6500) : undefined,
  });
  return result.result;
}

function currentFollowerProfile() {
  return (currentRos() && currentRos().follower_profile) || $("profile-select").value || "sg2";
}

async function refreshJointPresets() {
  const result = await api("/api/joint-presets");
  state.jointPresets = Array.isArray(result) ? result : (Array.isArray(result.presets) ? result.presets : []);
  renderJointPresets();
}

function renderJointPresets() {
  const select = $("joint-preset-select");
  const previous = select.value;
  const profile = currentFollowerProfile();
  const available = state.jointPresets.filter((preset) => preset.profile === profile);
  const names = available.map((preset) => preset.name);
  const options = names.length ? names.map((name) => [name, name]) : [["No saved poses for " + profileLabel(profile), ""]];
  if (select.options.length !== options.length ||
      options.some(([label, value], index) => select.options[index].textContent !== label || select.options[index].value !== value)) {
    select.replaceChildren(...options.map(([label, value]) => new Option(label, value)));
    if (names.includes(previous)) select.value = previous;
  }
  $("joint-preset-status").textContent = available.length
    ? available.length + " saved pose" + (available.length === 1 ? "" : "s") + " for " + profileLabel(profile) + ". Stored on this manager."
    : "No saved poses for " + profileLabel(profile) + ". Saved poses are stored on this manager.";
  updateControlUI(currentRos());
}

async function saveJointPreset() {
  const name = $("joint-preset-name").value.trim();
  if (!name) throw new Error("Enter a name for the joint preset.");
  const ros = currentRos();
  const joints = ros && Array.isArray(ros.joints) ? ros.joints.filter((joint) => joint.available && Number.isFinite(joint.position)) : [];
  if (!joints.length) throw new Error("Current joint positions are not available.");
  const positions = Object.fromEntries(joints.map((joint) => [joint.name, joint.position]));
  await post("/api/joint-presets/save", { name, profile: currentFollowerProfile(), positions });
  await refreshJointPresets();
  $("joint-preset-select").value = name;
  $("joint-preset-name").value = "";
  updateControlUI(currentRos());
  toast("Saved pose “" + name + "”.");
}

async function loadJointPreset() {
  const name = $("joint-preset-select").value;
  const preset = state.jointPresets.find((item) => item.name === name && item.profile === currentFollowerProfile());
  if (!preset) throw new Error("Choose a saved pose for the active robot profile.");
  const available = new Set((currentRos() && currentRos().joints ? currentRos().joints : [])
    .filter((joint) => joint.available).map((joint) => joint.name));
  const positions = Object.fromEntries(Object.entries(preset.positions || {}).filter(([joint]) => available.has(joint)));
  if (!Object.keys(positions).length) throw new Error("None of the preset joints are available on the active robot.");
  const count = Object.keys(positions).length;
  if (!await confirmPoseLoad(name, count)) return;
  if (state.activeSource !== "browser") throw new Error("Browser + Keyboard controls were disabled before the pose could move.");
  const duration = motionDurationForTargets(positions);
  await post("/api/joints/command", { source: "browser", positions, duration });
  toast("Loading pose “" + name + "” over " + duration.toFixed(1) + " s.");
}

function confirmPoseLoad(name, count) {
  const dialog = $("pose-load-dialog");
  const cancel = $("pose-load-cancel");
  const confirm = $("pose-load-confirm");
  $("pose-load-message").textContent = `Move ${count} joints to “${name}”? Check that the robot's path is clear.`;
  return new Promise((resolve) => {
    const finish = (approved) => {
      cancel.removeEventListener("click", cancelLoad);
      confirm.removeEventListener("click", confirmLoad);
      dialog.removeEventListener("cancel", cancelLoad);
      dialog.close();
      resolve(approved);
    };
    const cancelLoad = (event) => {
      if (event) event.preventDefault();
      finish(false);
    };
    const confirmLoad = () => finish(true);
    cancel.addEventListener("click", cancelLoad);
    confirm.addEventListener("click", confirmLoad);
    dialog.addEventListener("cancel", cancelLoad);
    dialog.showModal();
  });
}

async function deleteJointPreset() {
  const name = $("joint-preset-select").value;
  if (!name) return;
  await post("/api/joint-presets/delete", { name, profile: currentFollowerProfile() });
  await refreshJointPresets();
  updateControlUI(currentRos());
  toast("Deleted pose “" + name + "”.");
}

async function setJointTarget(jointName, displayValue) {
  if (state.activeSource !== "browser") throw new Error("Enable Browser + Keyboard mode before commanding joints.");
  const joint = controlJoints().find((item) => item.name === jointName);
  const row = $("joint-controls-list").querySelector('.joint-control-row[data-joint="' + CSS.escape(jointName) + '"]');
  if (!joint || !row || !Number.isFinite(displayValue)) throw new Error("Enter a valid joint target.");
  const slider = row.querySelector(".joint-target-slider");
  const numberInput = row.querySelector(".joint-target-number");
  const targetDisplay = clamp(displayValue, Number(slider.min), Number(slider.max));
  const target = jointRosPosition(targetDisplay, joint.unit);
  const duration = motionDurationForTargets({ [jointName]: target });
  await post("/api/joints/command", { source: "browser", positions: { [jointName]: target }, duration });
  slider.value = String(targetDisplay);
  numberInput.value = String(targetDisplay);
  toast("Commanded " + jointShortLabel(joint) + " to " + targetDisplay.toFixed(1) + (joint.unit === "m" ? " mm over " : "° over ") + duration.toFixed(1) + " s.");
}

async function startControl() {
  if (state.controlStarting || state.controlStopping || state.activeSource || !isPage("control") || document.hidden || !document.hasFocus()) return;
  const source = $("control-source").value;
  if (source === "gamepad") {
    const pads = navigator.getGamepads ? Array.from(navigator.getGamepads()) : [];
    if (!pads.some((pad) => pad && pad.connected)) {
      throw new Error("Connect a gamepad before enabling gamepad controls.");
    }
  }
  const generation = ++state.controlGeneration;
  state.controlStarting = true;
  state.controlStatusMessage = "";
  updateControlUI(currentRos());
  try {
    const result = await post("/api/control/enable", { source });
    if (generation !== state.controlGeneration || document.hidden || !document.hasFocus()) {
      await post("/api/control/stop", { source: result.source });
      return;
    }
    state.activeSource = result.source;
    state.lastGamepadGrip = { left: null, right: null };
    $("gamepad-joint-status").textContent = "Lift uses the right stick vertically. Hold the D-pad to move the head.";
    sendHeartbeat();
    toast("Enabled " + (source === "browser" ? "Browser + Keyboard" : "Gamepad") + " controls.");
  } finally {
    state.controlStarting = false;
    updateControlUI(currentRos());
  }
}

async function stopControl(source = state.activeSource, reason = "") {
  cancelPanelInput();
  clearInterval(state.baseLoop);
  state.baseLoop = null;
  state.baseKeys.clear();
  const current = state.activeSource;
  state.controlGeneration += 1;
  state.activeSource = null;
  state.cartesianArm = null;
  state.cartesianSyncing = false;
  state.cartesianSyncFailedArm = null;
  state.cartesianCommandInFlight = false;
  stopGyroStream();
  if (current) {
    clearTimeout(state.toastTimer);
    $("toast").classList.remove("visible");
    state.controlStatusMessage = "Sending stop to the robot…";
  } else if (reason && !state.controlStopping) state.controlStatusMessage = reason;
  state.controlStopping = Boolean(current) || state.controlStopping;
  updateControlUI(currentRos());
  if (current) {
    try {
      const stopSource = source || current;
      const result = await post("/api/control/stop", { source: stopSource });
      if (!result.stopped) throw new Error("Control is held by " + result.owner + ".");
      const ros = currentRos();
      if (ros?.control_owner === stopSource) ros.control_owner = null;
      if (result.unheld_joints?.length) {
        state.controlStatusMessage = "Controls disabled. No hold command was sent for " + result.unheld_joints.join(", ") +
          ". Use the physical E-stop if the robot is still moving.";
        toast(state.controlStatusMessage, true);
      } else {
        state.controlStatusMessage = reason || "Stop sent. Manual controls disabled.";
      }
    } catch (error) {
      state.controlStatusMessage = "Controls disabled here. Stop not confirmed. Use the physical E-stop if the robot is still moving.";
      toast(state.controlStatusMessage + " " + error.message, true);
    } finally {
      state.controlStopping = false;
      refreshStatus(true).catch(() => {});
      updateControlUI(currentRos());
    }
  }
}

async function sendHeartbeat() {
  if (!state.activeSource || document.hidden || state.heartbeatGeneration === state.controlGeneration) return;
  const source = state.activeSource;
  const generation = state.controlGeneration;
  state.heartbeatGeneration = generation;
  try { await post("/api/control/heartbeat", { source }); }
  catch (error) {
    if (state.activeSource === source && state.controlGeneration === generation) {
      await stopControl(source, "Controls disabled because the manager heartbeat failed: " + error.message);
      toast("Motion controls lost their connection and were disabled.", true);
      console.warn(error);
    }
  } finally {
    if (state.heartbeatGeneration === generation) state.heartbeatGeneration = null;
  }
}

function selectedIncrement(jointName) {
  const joint = controlJoints().find((candidate) => candidate.name === jointName);
  const step = Number($("joint-step").value);
  if (!joint) return 0;
  const increment = joint.unit === "m" ? step / 1000 : step * Math.PI / 180;
  return increment * selectedMotionScale();
}

async function jogSelected(direction, source = "browser", jointName = null) {
  if (state.activeSource !== source) return;
  const joint = jointName;
  const increment = selectedIncrement(joint);
  if (!joint || !increment) return;
  try {
    await post("/api/joints/jog", { source, joint, direction, increment, duration: 0.18 });
  } catch (error) { toast(error.message, true); }
}

function beginJog(direction, jointName) {
  if (state.activeSource !== "browser") {
    toast("Enable Browser + Keyboard controls first.", true);
    return;
  }
  clearInterval(state.jogTimer);
  jogSelected(direction, "browser", jointName);
  state.jogTimer = setInterval(() => jogSelected(direction, "browser", jointName), 220);
}

function endJog() {
  clearInterval(state.jogTimer);
  state.jogTimer = null;
}

function currentBaseFromKeys() {
  const keys = state.baseKeys;
  let x = 0;
  let y = 0;
  let yaw = 0;
  if (keys.has("arrowup")) x += 0.3;
  if (keys.has("arrowdown")) x -= 0.3;
  if (keys.has("arrowleft")) y += 0.3;
  if (keys.has("arrowright")) y -= 0.3;
  if (keys.has("a")) yaw += 0.6;
  if (keys.has("d")) yaw -= 0.6;
  return { x, y, yaw };
}

async function sendBase(source, command) {
  if (state.activeSource !== source) return;
  try {
    await post("/api/base", {
      source,
      x: command.x,
      y: command.y,
      yaw: command.yaw,
      lift_axis: Number.isFinite(command.lift_axis) ? command.lift_axis : 0,
      head_pitch_axis: Number.isFinite(command.head_pitch_axis) ? command.head_pitch_axis : 0,
      head_yaw_axis: Number.isFinite(command.head_yaw_axis) ? command.head_yaw_axis : 0,
    });
  }
  catch (error) { toast(error.message, true); }
}

function sendKeyboardBase() {
  if (state.activeSource !== "browser") return;
  sendBase("browser", currentBaseFromKeys());
}

function handleKeyDown(event) {
  if (!isPage("control")) return;
  if (state.activeSource !== "browser") return;
  if (event.defaultPrevented || event.altKey || event.ctrlKey || event.metaKey || $("pose-load-dialog").open) return;
  const target = event.target;
  if (target instanceof Element && target.closest("input, select, textarea, [contenteditable='true']")) return;
  const key = event.key.toLowerCase();
  if (!["a", "d", "arrowup", "arrowdown", "arrowleft", "arrowright"].includes(key)) return;
  event.preventDefault();
  if (state.baseKeys.has(key)) return;
  state.baseKeys.add(key);
  sendKeyboardBase();
  if (!state.baseLoop) state.baseLoop = setInterval(sendKeyboardBase, 100);
}

function handleKeyUp(event) {
  if (state.activeSource !== "browser") return;
  const key = event.key.toLowerCase();
  if (!state.baseKeys.has(key)) return;
  state.baseKeys.delete(key);
  sendKeyboardBase();
  if (!state.baseKeys.size) {
    clearInterval(state.baseLoop);
    state.baseLoop = null;
  }
}

function adjustedAxis(value, deadzone = 0.16) {
  if (!Number.isFinite(value) || Math.abs(value) <= deadzone) return 0;
  return Math.sign(value) * (Math.abs(value) - deadzone) / (1 - deadzone);
}

function gamepadButtonPressed(pad, index) {
  const button = pad.buttons[index];
  return Boolean(button && (button.pressed || button.value > 0.5));
}

function gamepadDescription(pad) {
  if (!pad) return "No gamepad";
  return pad.id ? pad.id.slice(0, 36) + (pad.mapping === "standard" ? " · Standard" : " · Raw") : "Gamepad connected";
}

function gamepadButtonValue(pad, index) {
  const button = pad.buttons[index];
  return button ? clamp(Number(button.value) || 0, 0, 1) : 0;
}

function gamepadLayout(pad) {
  const selected = $("gamepad-layout-select") ? $("gamepad-layout-select").value : "auto";
  if (pad && pad.mapping === "standard" && selected === "auto") {
    return { leftX: 0, leftY: 1, rightX: 2, rightY: 3, leftTriggerAxis: null, rightTriggerAxis: null, leftBumper: 4, rightBumper: 5, dpadUp: 12, dpadDown: 13, dpadLeft: 14, dpadRight: 15, label: "Standard Xbox" };
  }
  if (selected === "sdl") {
    return { leftX: 0, leftY: 1, rightX: 2, rightY: 3, leftTriggerAxis: 4, rightTriggerAxis: 5, leftBumper: 4, rightBumper: 5, dpadUp: 11, dpadDown: 12, dpadLeft: 13, dpadRight: 14, label: "Raw SDL six-axis" };
  }
  if (selected === "ally-xinput") {
    return { leftX: 0, leftY: 1, rightX: 3, rightY: 4, leftTriggerAxis: 2, rightTriggerAxis: 5, leftBumper: 4, rightBumper: 5, dpadUp: 12, dpadDown: 13, dpadLeft: 14, dpadRight: 15, label: "ROG Ally raw six-axis" };
  }
  if (pad && pad.axes.length >= 6) {
    return { leftX: 0, leftY: 1, rightX: 3, rightY: 4, leftTriggerAxis: 2, rightTriggerAxis: 5, leftBumper: 4, rightBumper: 5, dpadUp: 12, dpadDown: 13, dpadLeft: 14, dpadRight: 15, label: "Raw six-axis Ally" };
  }
  return { leftX: 0, leftY: 1, rightX: 2, rightY: 3, leftTriggerAxis: null, rightTriggerAxis: null, leftBumper: 4, rightBumper: 5, dpadUp: 12, dpadDown: 13, dpadLeft: 14, dpadRight: 15, label: "Raw four-axis" };
}

function gamepadTriggerValue(pad, side) {
  const layout = gamepadLayout(pad);
  const axisIndex = side === "left" ? layout.leftTriggerAxis : layout.rightTriggerAxis;
  const triggerButton = side === "left" ? 6 : 7;
  if (axisIndex === null || !Number.isInteger(axisIndex) || axisIndex >= pad.axes.length) {
    return gamepadButtonValue(pad, triggerButton);
  }
  const raw = Number(pad.axes[axisIndex]);
  if (!Number.isFinite(raw)) return gamepadButtonValue(pad, triggerButton);
  // The raw Ally and SDL layouts report trigger axes from -1 (released) to +1 (pressed).
  // Normalize the full range; the old threshold-based conversion jumped near -0.25.
  const normalized = clamp((raw + 1) / 2, 0, 1);
  return normalized <= 0.05 ? 0 : (normalized - 0.05) / 0.95;
}

function shapedGamepadAxis(value, deadzone = 0.14) {
  const adjusted = adjustedAxis(value, deadzone);
  return Math.sign(adjusted) * Math.pow(Math.abs(adjusted), 1.45);
}

function shapedGamepadVector(xValue, yValue, deadzone = 0.14) {
  const x = Number.isFinite(xValue) ? xValue : 0;
  const y = Number.isFinite(yValue) ? yValue : 0;
  const magnitude = Math.hypot(x, y);
  if (magnitude <= deadzone) return { x: 0, y: 0 };
  const shapedMagnitude = Math.pow((Math.min(1, magnitude) - deadzone) / (1 - deadzone), 1.45);
  const scale = shapedMagnitude / magnitude;
  return { x: x * scale, y: y * scale };
}

function updateGyroSensorStatus(message = "") {
  const toggle = $("gyro-sensor-toggle");
  const status = $("gyro-stream-status");
  if (!toggle || !status) return;
  if (message) {
    status.textContent = message;
  } else if (!toggle.checked) {
    status.textContent = "Direct gyro input is off.";
  } else if (!state.cartesianArm) {
    status.textContent = "Hold LB or RB to select an arm and connect its gyro stream.";
  } else if (!state.gyroConnected) {
    status.textContent = "Waiting for the Ally IIO gyro bridge on UDP 26761.";
  } else if (Date.now() - state.gyroInputAt < 700) {
    status.textContent = `Direct gyro active · roll ${state.gyroRawDps[0].toFixed(1)}°/s · pitch ${state.gyroRawDps[1].toFixed(1)}°/s · yaw ${state.gyroRawDps[2].toFixed(1)}°/s.`;
  } else {
    status.textContent = `Direct gyro connected · roll ${state.gyroRawDps[0].toFixed(1)}°/s · pitch ${state.gyroRawDps[1].toFixed(1)}°/s · yaw ${state.gyroRawDps[2].toFixed(1)}°/s.`;
  }
}

function startGyroStream() {
  if (!$("gyro-sensor-toggle").checked || state.activeSource !== "gamepad" || !state.cartesianArm || state.gyroStream) return;
  state.gyroLastTimestampUs = null;
  state.gyroConnected = false;
  const stream = new EventSource("/api/gyro/stream");
  state.gyroStream = stream;
  updateGyroSensorStatus("Connecting to the Ally gyro stream…");
  stream.onmessage = (event) => {
    let sample;
    try { sample = JSON.parse(event.data); }
    catch { return; }
    if (!sample.connected || !Array.isArray(sample.gyro_dps) || sample.gyro_dps.length !== 3) {
      state.gyroConnected = false;
      state.gyroLastTimestampUs = null;
      updateGyroSensorStatus(sample.message || "Waiting for the Ally IIO gyro bridge on UDP 26761.");
      return;
    }

    const timestampUs = Number(sample.timestamp_us);
    // The latest robot test showed roll -> yaw, pitch -> roll, yaw -> pitch.
    // Rotate the Ally axes in the opposite direction so each physical axis
    // drives its matching robot tool axis.
    const allyAxes = [
      Number(sample.gyro_dps[0]),
      -Number(sample.gyro_dps[2]),
      Number(sample.gyro_dps[1]),
    ];
    const mappedDps = [allyAxes[2], allyAxes[0], allyAxes[1]];
    const rates = mappedDps.map((value) => value * Math.PI / 180);
    if (!Number.isFinite(timestampUs) || rates.some((value) => !Number.isFinite(value))) return;
    state.gyroRawDps = mappedDps;
    if (state.gyroLastTimestampUs !== null && timestampUs > state.gyroLastTimestampUs) {
      const dt = clamp((timestampUs - state.gyroLastTimestampUs) / 1000000, 0, 0.04);
      const sensitivity = 0.4;
      const addRate = (rate) => Math.abs(rate) < 0.02 ? 0 : rate * dt * sensitivity;
      state.gyroDelta.roll = clamp(state.gyroDelta.roll + addRate(rates[0]), -0.08, 0.08);
      state.gyroDelta.pitch = clamp(state.gyroDelta.pitch + addRate(rates[1]), -0.08, 0.08);
      state.gyroDelta.yaw = clamp(state.gyroDelta.yaw + addRate(rates[2]), -0.08, 0.08);
      if (rates.some((value) => Math.abs(value) >= 0.02)) state.gyroInputAt = Date.now();
    }
    state.gyroLastTimestampUs = timestampUs;
    state.gyroConnected = true;
    updateGyroSensorStatus();
  };
  stream.onerror = () => {
    state.gyroConnected = false;
    updateGyroSensorStatus("Gyro stream disconnected; reconnecting…");
  };
}

function stopGyroStream() {
  if (state.gyroStream) state.gyroStream.close();
  state.gyroStream = null;
  state.gyroConnected = false;
  state.gyroLastTimestampUs = null;
  state.gyroDelta = { roll: 0, pitch: 0, yaw: 0 };
  updateGyroSensorStatus();
}

function updateGamepadStatus(pad) {
  const status = $("gamepad-status");
  const detail = $("gamepad-input-detail");
  const armStatus = $("gamepad-arm-mode-status");
  status.textContent = pad ? gamepadDescription(pad) : "No gamepad";
  status.className = "pill " + (pad ? "good" : "neutral");
  status.title = pad ? pad.id : "No connected gamepad";
  if (!pad) {
    armStatus.textContent = "Arm selection idle";
    armStatus.className = "pill neutral";
    detail.textContent = "Connect the Ally controller to view its browser input mapping.";
    return;
  }
  const layout = gamepadLayout(pad);
  const leftArm = gamepadButtonPressed(pad, layout.leftBumper);
  const rightArm = gamepadButtonPressed(pad, layout.rightBumper);
  armStatus.textContent = leftArm && rightArm
    ? "Both held · arm paused"
    : (leftArm ? "Left arm selected" : (rightArm ? "Right arm selected" : "Arm selection idle"));
  armStatus.className = "pill " + (leftArm && rightArm ? "warn" : (leftArm || rightArm ? "good" : "neutral"));
  armStatus.title = `LB button ${layout.leftBumper}, RB button ${layout.rightBumper}`;
  const axes = pad.axes.map((axis, index) => index + ":" + Number(axis || 0).toFixed(2));
  const buttons = Array.from(pad.buttons, (button, index) => {
    const value = clamp(Number(button && button.value) || 0, 0, 1);
    return index + ":" + value.toFixed(1);
  });
  const dpad = [
    ["U", layout.dpadUp], ["D", layout.dpadDown],
    ["L", layout.dpadLeft], ["R", layout.dpadRight],
  ].map(([label, index]) => `${label}${index}:${gamepadButtonValue(pad, index).toFixed(1)}`);
  const leftTrigger = Math.round(gamepadTriggerValue(pad, "left") * 100);
  const rightTrigger = Math.round(gamepadTriggerValue(pad, "right") * 100);
  detail.textContent = layout.label +
    ` · LB button ${layout.leftBumper}:${gamepadButtonValue(pad, layout.leftBumper).toFixed(1)}` +
    ` · RB button ${layout.rightBumper}:${gamepadButtonValue(pad, layout.rightBumper).toFixed(1)}` +
    ` · LT ${leftTrigger}% · RT ${rightTrigger}%` +
    " · D-pad [" + dpad.join(" ") + "]" +
    " · axes [" + axes.join(" ") + "] · buttons [" + buttons.join(" ") + "]";
}

async function stopGamepadControls(message = "Gamepad disconnected or browser focus lost. Controls stopped.") {
  if (state.activeSource !== "gamepad") return;
  await stopControl("gamepad", message);
}

async function pollGamepad() {
  const pads = navigator.getGamepads ? Array.from(navigator.getGamepads()) : [];
  const pad = pads.find((candidate) => candidate && candidate.connected) || null;
  updateGamepadStatus(pad);
  if (state.activeSource !== "gamepad") return;
  if (!pad || document.hidden || !document.hasFocus()) {
    await stopGamepadControls();
    return;
  }
  const now = Date.now();
  const layout = gamepadLayout(pad);
  const leftArmButton = gamepadButtonPressed(pad, layout.leftBumper);
  const rightArmButton = gamepadButtonPressed(pad, layout.rightBumper);
  const arm = leftArmButton === rightArmButton ? null : (leftArmButton ? "arm_l" : "arm_r");
  if (state.gamepadPollInFlight) {
    return;
  }
  state.gamepadPollInFlight = true;
  try {

  const headPitchDirection = gamepadButtonPressed(pad, layout.dpadUp) === gamepadButtonPressed(pad, layout.dpadDown)
    ? 0
    : (gamepadButtonPressed(pad, layout.dpadUp) ? -1 : 1);
  const headYawDirection = gamepadButtonPressed(pad, layout.dpadLeft) === gamepadButtonPressed(pad, layout.dpadRight)
    ? 0
    : (gamepadButtonPressed(pad, layout.dpadLeft) ? 1 : -1);

  const armBumperHeld = leftArmButton || rightArmButton;
  const cartesianArmSelected = armBumperHeld || state.cartesianSyncing || Boolean(state.cartesianArm);
  const triggerPositions = {
    left: Math.round(gamepadTriggerValue(pad, "left") * 100),
    right: Math.round(gamepadTriggerValue(pad, "right") * 100),
  };
  if (cartesianArmSelected) {
    state.gamepadGripLocked = { left: true, right: true };
    state.lastGamepadGrip = { left: null, right: null };
  } else {
    const gripperCommands = [];
    for (const side of ["left", "right"]) {
      const percent = triggerPositions[side];
      if (state.gamepadGripLocked[side]) {
        if (percent < 3) {
          state.gamepadGripLocked[side] = false;
          state.lastGamepadGrip[side] = percent;
        }
        continue;
      }
      gripperCommands.push(sendGamepadGripper(side, percent));
    }
    await Promise.all(gripperCommands);
  }

  if (leftArmButton && rightArmButton) {
    await releaseCartesianArm();
    await sendBase("gamepad", { x: 0, y: 0, yaw: 0, lift_axis: 0 });
    $("cartesian-control-status").textContent = "Hold LB or RB to select one arm. Both held pauses arm control.";
    $("gamepad-joint-status").textContent = "Lift paused while an arm is selected; right stick Y moves end-effector Z.";
    return;
  }

  if (arm) {
    const ros = currentRos();
    const moveitRunning = Boolean(ros && ros.processes && ros.processes.moveit && ros.processes.moveit.running);
    const moveitReady = Boolean(ros && ros.cartesian_ready);
    if (!moveitReady) {
      await releaseCartesianArm();
      await sendBase("gamepad", { x: 0, y: 0, yaw: 0, lift_axis: 0 });
      $("gamepad-joint-status").textContent = "Lift paused while LB/RB selects an arm.";
      $("cartesian-control-status").textContent = moveitRunning
        ? "MoveIt is starting; wait until its IK services are ready."
        : "Start MoveIt before using LB/RB for arm movement.";
      return;
    }
    if (state.cartesianSyncFailedArm === arm) return;
    if (state.cartesianArm !== arm) {
      await releaseCartesianArm();
      if (state.activeSource !== "gamepad") return;
      state.cartesianArm = arm;
      state.cartesianSyncing = true;
      state.cartesianSyncFailedArm = null;
      state.gyroDelta = { roll: 0, pitch: 0, yaw: 0 };
      await sendBase("gamepad", { x: 0, y: 0, yaw: 0, lift_axis: 0 });
      try {
        await post("/api/cartesian/sync", { source: "gamepad", arm });
        startGyroStream();
        $("cartesian-control-status").textContent = "Synced " + (arm === "arm_l" ? "left" : "right") + " arm pose. Move the sticks to jog.";
      } catch (error) {
        state.cartesianArm = null;
        state.cartesianSyncFailedArm = arm;
        toast(error.message, true);
        $("cartesian-control-status").textContent = error.message;
      } finally {
        state.cartesianSyncing = false;
      }
      return;
    }

    if (state.cartesianSyncing || state.cartesianCommandInFlight || now - state.lastCartesianCommand < 40) return;
    const elapsed = clamp((now - state.lastCartesianCommand) / 1000, 0.02, 0.12);
    const armXY = shapedGamepadVector(pad.axes[layout.leftX] || 0, pad.axes[layout.leftY] || 0);
    const rightY = shapedGamepadAxis(pad.axes[layout.rightY] || 0);
    const gyro = $("gyro-sensor-toggle").checked && state.gyroConnected
      ? state.gyroDelta
      : { roll: 0, pitch: 0, yaw: 0 };
    const command = {
      source: "gamepad",
      arm,
      dx: -armXY.y * 0.02 * elapsed,
      dy: -armXY.x * 0.02 * elapsed,
      dz: -rightY * 0.02 * elapsed,
      droll: clamp(gyro.roll, -0.08, 0.08),
      dpitch: clamp(gyro.pitch, -0.08, 0.08),
      dyaw: clamp(gyro.yaw, -0.08, 0.08),
    };
    updateGyroSensorStatus();
    $("gamepad-joint-status").textContent = "Lift paused · right stick Y controls end-effector Z while LB/RB is held.";
    state.gyroDelta = { roll: 0, pitch: 0, yaw: 0 };
    if (Math.max(Math.abs(command.dx), Math.abs(command.dy), Math.abs(command.dz), Math.abs(command.droll), Math.abs(command.dpitch), Math.abs(command.dyaw)) < 0.00001) return;
    state.cartesianCommandInFlight = true;
    state.lastCartesianCommand = now;
    try {
      await post("/api/cartesian/jog", command);
    } catch (error) {
      toast(error.message, true);
      $("cartesian-control-status").textContent = error.message;
    } finally {
      state.cartesianCommandInFlight = false;
    }
    return;
  }

  await releaseCartesianArm();
  if (state.activeSource !== "gamepad") return;
  $("cartesian-control-status").textContent = "Base mode active. Hold LB for the left arm or RB for the right arm.";
  const liftAxis = -shapedGamepadAxis(pad.axes[layout.rightY] || 0);
  const baseXY = shapedGamepadVector(pad.axes[layout.leftX] || 0, pad.axes[layout.leftY] || 0);
  const headStatus = headPitchDirection || headYawDirection
    ? "Head D-pad input active."
    : "Head D-pad centered.";
  const liftStatus = liftAxis > 0.01
    ? "Lift up."
    : (liftAxis < -0.01 ? "Lift down." : "Lift centered.");
  $("gamepad-joint-status").textContent = headStatus + " " + liftStatus;
  const command = {
    x: -baseXY.y * 0.3,
    y: -baseXY.x * 0.3,
    yaw: -shapedGamepadAxis(pad.axes[layout.rightX] || 0) * 0.6,
    lift_axis: liftAxis,
    head_pitch_axis: headPitchDirection,
    head_yaw_axis: headYawDirection,
  };
  await sendBase("gamepad", command);
  } finally {
    state.gamepadPollInFlight = false;
  }
}

async function sendGamepadGripper(side, percent) {
  const previous = state.lastGamepadGrip[side];
  if (previous === null && percent < 3) return;
  if (previous !== null && Math.abs(percent - previous) < 3) return;
  state.lastGamepadGrip[side] = percent;
  try { await post("/api/gripper", { source: "gamepad", side, percent }); }
  catch (error) { toast(error.message, true); }
}

async function releaseCartesianArm() {
  const activeArm = state.cartesianArm;
  state.cartesianArm = null;
  state.cartesianSyncFailedArm = null;
  stopGyroStream();
  if (!activeArm) return;
  try { await post("/api/cartesian/release", { source: "gamepad" }); }
  catch (error) {
    console.warn(error);
    await stopControl("gamepad");
    toast("Could not release Cartesian control safely; Gamepad mode was stopped.", true);
  }
}

function setProfileDefaults() {
  const profile = $("profile-select").value;
  const defaults = {
    sg2: "ffw_sg2_follower_initial_positions.yaml",
    sh5: "ffw_sh5_follower_initial_positions.yaml",
    sg2l_sh5r: "ffw_sg2l_sh5r_follower_initial_positions.yaml",
  };
  $("init-file").value = defaults[profile] || "";
  updateGripperLabels();
}

async function startFollower() {
  state.robotModelEpoch += 1;
  state.robotModelLoaded = false;
  state.robotModelLastAttempt = 0;
  if (window.robotViewer) window.robotViewer.clear();
  setRobotModelMessage("Waiting for the follower to publish its robot description.");
  $("log-role").value = "follower";
  resetLogs();
  const result = await post("/api/robot/start", {
    profile: $("profile-select").value,
    cameras: $("camera-toggle").checked,
    lidar: $("lidar-toggle").checked,
    init_position: $("init-toggle").checked,
    init_position_file: $("init-file").value.trim(),
    start_rviz: $("rviz-toggle").checked,
  });
  state.logDisplayLines = result.command && result.command.length
    ? ["$ " + formatCommand(result.command), "", "Waiting for bringup output…"]
    : ["Starting follower. Waiting for logs…"];
  $("log-output").textContent = state.logDisplayLines.join("\n");
  setPill("log-state-pill", "Starting", "warn");
  if (isPage("system")) {
    if (displayLayout.isMobile()) displayLayout.setView("system", "logs");
    else $("log-panel").scrollIntoView({ block: "start" });
    syncSystemViews();
  }
  toast("Starting follower. Check process logs for progress.");
  await refreshStatus(true);
  return result;
}

async function stopFollower() {
  await stopControl();
  await post("/api/robot/stop");
  state.robotModelEpoch += 1;
  state.robotModelLoaded = false;
  state.robotModelLastAttempt = 0;
  if (window.robotViewer) window.robotViewer.clear();
  setRobotModelMessage("Start follower bringup to load the active URDF and mesh files.");
  toast("Follower and LG2 leader stopped.");
  state.logLoaded = false;
  await refreshStatus(true);
}

function setActionDisabled(id, disabled) {
  const button = $(id);
  button.dataset.unavailable = String(disabled);
  button.disabled = disabled || button.dataset.pending === "true";
}

async function actionButton(button, action) {
  if (button.disabled) return;
  button.dataset.pending = "true";
  button.disabled = true;
  try { await action(); }
  catch (error) { toast(error.message, true); }
  finally {
    delete button.dataset.pending;
    button.disabled = button.dataset.unavailable === "true";
  }
}

async function startRecording() {
  const cameras = Array.from(document.querySelectorAll(".camera-checks input[type=checkbox]:checked")).map((input) => input.value);
  const result = await post("/api/record/start", { name: $("recording-name").value.trim(), cameras });
  toast("Recording started: " + result.name);
  await refreshStatus(true);
}

async function stopRecording() {
  await post("/api/record/stop");
  toast("Video recording stopped and saved.");
  await refreshStatus(true);
  await refreshVideos();
}

function formatBytes(size) {
  if (size < 1024 * 1024) return Math.max(1, Math.round(size / 1024)) + " KB";
  return (size / (1024 * 1024)).toFixed(1) + " MB";
}

function formatDate(epoch) {
  try { return new Date(epoch * 1000).toLocaleString(); }
  catch { return ""; }
}

async function refreshVideos() {
  const videos = await api("/api/videos");
  const host = $("video-list");
  host.replaceChildren();
  if (!videos.length) {
    const message = document.createElement("p");
    message.className = "muted";
    message.textContent = "No recorded videos yet.";
    host.append(message);
    return;
  }
  const groups = new Map();
  videos.forEach((video) => {
    const recording = video.recording || "Unknown recording";
    if (!groups.has(recording)) groups.set(recording, { recording, videos: {}, size: 0, modified: 0 });
    const group = groups.get(recording);
    group.videos[video.camera] = video;
    group.size += Number(video.size) || 0;
    group.modified = Math.max(group.modified, Number(video.modified) || 0);
  });
  Array.from(groups.values()).sort((a, b) => b.modified - a.modified).forEach((group) => {
    const row = document.createElement("div");
    row.className = "video-row";
    const info = document.createElement("div");
    info.className = "video-row-info";
    const title = document.createElement("strong");
    title.textContent = group.recording;
    const meta = document.createElement("small");
    const cameras = VIDEO_CAMERA_ORDER.filter((camera) => group.videos[camera]).map((camera) => VIDEO_CAMERA_LABELS[camera]);
    meta.textContent = cameras.join(" · ") + " · " + formatBytes(group.size) + " · " + formatDate(group.modified);
    info.append(title, meta);
    const button = document.createElement("button");
    button.className = "button secondary small-button";
    button.textContent = "Play all views";
    button.addEventListener("click", () => playRecording(group));
    row.append(info, button);
    host.append(row);
  });
}

function formatVideoTime(seconds) {
  if (!Number.isFinite(seconds) || seconds < 0) seconds = 0;
  const minutes = Math.floor(seconds / 60);
  const wholeSeconds = Math.floor(seconds % 60);
  return minutes + ":" + String(wholeSeconds).padStart(2, "0");
}

function playbackMaster() {
  return state.playbackVideos.find((video) => video.dataset.camera === "head") || state.playbackVideos[0] || null;
}

function playbackDuration() {
  return Math.max(0, ...state.playbackVideos.map((video) => Number.isFinite(video.duration) ? video.duration : 0));
}

function updatePlaybackControls() {
  const master = playbackMaster();
  const duration = playbackDuration();
  const current = master && Number.isFinite(master.currentTime) ? master.currentTime : 0;
  const seek = $("video-playback-seek");
  seek.max = String(duration);
  seek.value = String(Math.min(current, duration));
  $("video-playback-time").textContent = formatVideoTime(current) + " / " + formatVideoTime(duration);
  $("video-play-pause").disabled = !state.playbackVideos.length;
  $("video-play-pause").textContent = state.playbackVideos.some((video) => !video.paused) ? "Pause all" : "Play all";
}

function seekPlayback(seconds) {
  state.playbackSyncing = true;
  state.playbackVideos.forEach((video) => {
    if (Number.isFinite(video.duration) && video.readyState >= 1) {
      video.currentTime = clamp(seconds, 0, video.duration);
    }
  });
  state.playbackSyncing = false;
  updatePlaybackControls();
}

function syncPlaybackFromMaster() {
  if (state.playbackSyncing) return;
  const master = playbackMaster();
  if (!master) return;
  state.playbackSyncing = true;
  state.playbackVideos.forEach((video) => {
    if (video === master || video.readyState < 1 || !Number.isFinite(video.duration)) return;
    const target = clamp(master.currentTime, 0, video.duration);
    if (Math.abs(video.currentTime - target) > 0.25) video.currentTime = target;
  });
  state.playbackSyncing = false;
  updatePlaybackControls();
}

function closePlayback() {
  state.playbackVideos.forEach((video) => {
    video.pause();
    video.removeAttribute("src");
    video.load();
  });
  state.playbackVideos = [];
  state.playbackCameraChoice = null;
  $("video-playback-grid").replaceChildren();
  $("video-playback-panel").classList.add("hidden");
  $("video-playback-seek").value = "0";
  $("video-playback-seek").max = "0";
  $("video-playback-time").textContent = "0:00 / 0:00";
  $("video-play-pause").disabled = true;
}

function playRecording(group) {
  closePlayback();
  $("video-title").textContent = group.recording;
  const host = $("video-playback-grid");
  VIDEO_CAMERA_ORDER.forEach((camera) => {
    const tile = document.createElement("article");
    tile.className = "video-camera-tile";
    tile.dataset.camera = camera;
    const heading = document.createElement("div");
    heading.className = "camera-tile-heading";
    const title = document.createElement("strong");
    title.textContent = VIDEO_CAMERA_LABELS[camera];
    heading.append(title);
    const view = document.createElement("div");
    view.className = "camera-view " + (camera === "head" ? "head-view" : "wrist-view");
    const videoFile = group.videos[camera];
    if (!videoFile) {
      const placeholder = document.createElement("span");
      placeholder.className = "camera-view-placeholder";
      placeholder.textContent = "No " + VIDEO_CAMERA_LABELS[camera].toLowerCase() + " video in this recording";
      view.append(placeholder);
    } else {
      const video = document.createElement("video");
      video.className = "video-playback-video";
      video.dataset.camera = camera;
      video.preload = "metadata";
      video.playsInline = true;
      video.muted = true;
      video.src = "/api/videos/file/" + videoFile.path.split("/").map(encodeURIComponent).join("/");
      video.addEventListener("loadedmetadata", () => {
        if (camera !== "head" && video.videoWidth > video.videoHeight) video.classList.add("rotate-for-portrait");
        updatePlaybackControls();
      });
      video.addEventListener("timeupdate", () => { if (video === playbackMaster()) syncPlaybackFromMaster(); });
      video.addEventListener("ended", () => {
        state.playbackVideos.forEach((item) => item.pause());
        updatePlaybackControls();
      });
      state.playbackVideos.push(video);
      view.append(video);
    }
    tile.append(heading, view);
    host.append(tile);
  });
  const cameraOptions = state.playbackVideos.map((video) => {
    const camera = video.dataset.camera;
    return new Option(VIDEO_CAMERA_LABELS[camera], camera);
  });
  if (cameraOptions.length > 1) cameraOptions.unshift(new Option("All cameras", "all"));
  $("playback-camera-select").replaceChildren(...cameraOptions);
  syncCameraChoices();
  $("video-playback-panel").classList.remove("hidden");
  $("video-playback-panel").scrollIntoView({ block: "start" });
  updatePlaybackControls();
}

async function togglePlayback() {
  if (!state.playbackVideos.length) return;
  if (state.playbackVideos.some((video) => !video.paused)) {
    state.playbackVideos.forEach((video) => video.pause());
    updatePlaybackControls();
    return;
  }
  const master = playbackMaster();
  if (master && master.ended) seekPlayback(0);
  const time = master ? master.currentTime : 0;
  seekPlayback(time);
  const results = await Promise.allSettled(state.playbackVideos.map((video) => video.play()));
  if (results.some((result) => result.status === "rejected")) {
    state.playbackVideos.forEach((video) => video.pause());
    toast("Could not start every camera video. Try Play all again.", true);
  }
  updatePlaybackControls();
}

function setCameraPreviewMessage(message, kind = "neutral") {
  $("camera-preview-pill").removeAttribute("title");
  setPill("camera-preview-pill", message, kind);
}

function syncCameraChoices() {
  const liveView = state.liveCameraChoice ?? (wideCameraView.matches ? "all" : "head");
  $("live-camera-select").value = liveView;
  $("camera-preview-grid").dataset.cameraView = liveView;

  if (!state.playbackVideos.length) return;
  const cameras = state.playbackVideos.map((video) => video.dataset.camera);
  const primary = cameras.includes("head") ? "head" : cameras[0];
  const defaultView = wideCameraView.matches && cameras.length > 1 ? "all" : primary;
  const playbackView = state.playbackCameraChoice ?? defaultView;
  $("playback-camera-select").value = playbackView;
  $("video-playback-grid").dataset.cameraView = playbackView;
}

function resetCameraPreview() {
  state.cameraPreviewCursor = { left: 0, head: 0, right: 0 };
  VIDEO_CAMERA_ORDER.forEach((camera) => {
    const image = $("camera-preview-" + camera);
    image.removeAttribute("src");
    image.classList.add("hidden");
    const placeholder = $("camera-" + camera + "-placeholder");
    placeholder.textContent = "Waiting for camera";
    placeholder.classList.remove("hidden");
    $("camera-" + camera + "-state").textContent = "Waiting";
  });
}

async function pollCameraPreview() {
  if (state.cameraPreviewRequest || !state.cameraPreviewActive || document.hidden) return;
  const request = new AbortController();
  state.cameraPreviewRequest = request;
  let delay = 400;
  try {
    const cameraView = displayLayout.isMobile() ? $("live-camera-select").value : "all";
    const cameras = cameraView === "all" ? VIDEO_CAMERA_ORDER : [cameraView];
    const query = new URLSearchParams({ live: "1", since: JSON.stringify(state.cameraPreviewCursor) });
    if (cameraView !== "all") query.set("camera", cameraView);
    const data = await api("/api/camera-preview?" + query, { signal: request.signal });
    if (request.signal.aborted) return;
    let freshCount = 0;
    cameras.forEach((camera) => {
      const frame = data.frames && data.frames[camera];
      if (!frame) return;
      const image = $("camera-preview-" + camera);
      const placeholder = $("camera-" + camera + "-placeholder");
      const fresh = Number.isFinite(frame.age_seconds) && frame.age_seconds < 2;
      if (fresh && frame.data) {
        image.src = "data:" + (frame.mime_type || "image/jpeg") + ";base64," + frame.data;
        state.cameraPreviewCursor[camera] = Number(frame.sequence);
        image.classList.remove("hidden");
        placeholder.classList.add("hidden");
      }
      if (fresh) {
        freshCount += 1;
        $("camera-" + camera + "-state").textContent = "Live";
      } else {
        image.removeAttribute("src");
        image.classList.add("hidden");
        placeholder.textContent = frame.updated_at ? "Feed interrupted" : "Waiting for camera";
        placeholder.classList.remove("hidden");
        $("camera-" + camera + "-state").textContent = frame.updated_at ? "Stale" : "Waiting";
      }
    });
    const label = cameraView === "all"
      ? (freshCount ? "Live · " + freshCount + "/3" : "Waiting for cameras")
      : (freshCount ? "Live" : "Waiting for " + VIDEO_CAMERA_LABELS[cameraView].toLowerCase());
    setCameraPreviewMessage(label, freshCount ? "good" : "warn");
  } catch (error) {
    if (request.signal.aborted) return;
    resetCameraPreview();
    setCameraPreviewMessage("Preview unavailable · retrying", "warn");
    $("camera-preview-pill").title = error.message;
    delay = 2000;
  } finally {
    if (state.cameraPreviewRequest === request) {
      state.cameraPreviewRequest = null;
      state.cameraPreviewTimer = setTimeout(pollCameraPreview, delay);
    }
  }
}

function startCameraPreview() {
  if (state.cameraPreviewActive || document.hidden) return;
  state.cameraPreviewActive = true;
  resetCameraPreview();
  setCameraPreviewMessage("Connecting…", "warn");
  pollCameraPreview();
}

function stopCameraPreview() {
  clearTimeout(state.cameraPreviewTimer);
  state.cameraPreviewTimer = null;
  state.cameraPreviewRequest?.abort();
  state.cameraPreviewRequest = null;
  if (!state.cameraPreviewActive) return;
  state.cameraPreviewActive = false;
  resetCameraPreview();
  setCameraPreviewMessage("Preview off", "neutral");
}

function syncVideoViews() {
  if (isVisibleView("recordings", "video", "live")) startCameraPreview();
  else stopCameraPreview();
  if (!isVisibleView("recordings", "video", "library") && state.playbackVideos.length) {
    state.playbackVideos.forEach((video) => video.pause());
    updatePlaybackControls();
  }
}

async function refreshTopics() {
  const topics = await api("/api/topics");
  state.topics = topics;
  renderTopics();
  $("topic-inspector-status").textContent = topics.length + " topics discovered · values are read-only";
}

function renderTopics() {
  const filter = $("topic-filter").value.trim().toLowerCase();
  const list = state.topics.filter((topic) => (topic.name + " " + topic.type).toLowerCase().includes(filter));
  const body = $("topic-rows");
  body.replaceChildren();
  if (!list.length) {
    const row = document.createElement("tr");
    const cell = document.createElement("td");
    cell.colSpan = 5;
    cell.className = "muted";
    cell.textContent = "No matching topics.";
    row.append(cell);
    body.append(row);
    return;
  }
  list.forEach((topic) => {
    const row = document.createElement("tr");
    row.dataset.topicRow = "";
    const columns = [[topic.name], [topic.type], [topic.publishers, " pub."], [topic.subscribers, " sub."]];
    for (const [value, label] of columns) {
      const cell = document.createElement("td");
      cell.textContent = String(value);
      if (label) {
        const hint = document.createElement("span");
        hint.className = "mobile-only";
        hint.setAttribute("aria-hidden", "true");
        hint.textContent = label;
        cell.append(hint);
      }
      row.append(cell);
    }
    const actionCell = document.createElement("td");
    const button = document.createElement("button");
    button.className = "button secondary small-button";
    button.textContent = "Inspect";
    button.disabled = ["sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/PointCloud2", "sensor_msgs/msg/LaserScan"].includes(topic.type);
    button.title = button.disabled ? "View image and point-cloud topics in Foxglove." : "Read the latest message";
    button.addEventListener("click", () => inspectTopic(topic));
    actionCell.append(button);
    row.append(actionCell);
    body.append(row);
  });
}

async function inspectTopic(topic) {
  if (state.topicSelecting) return;
  stopTopicPolling();
  state.topicSelecting = true;
  let selected = false;
  try {
    await post("/api/topics/select", { topic: topic.name });
    state.selectedTopic = topic;
    $("selected-topic-name").textContent = topic.name;
    $("selected-topic-type").textContent = topic.type;
    $("topic-value").textContent = "Waiting for a message…";
    selected = true;
  } catch (error) {
    toast(error.message, true);
  } finally {
    state.topicSelecting = false;
    if (selected && displayLayout.isMobile() && isPage("topics") && !document.hidden) {
      displayLayout.setView("topics", "message");
      window.scrollTo(0, 0);
      $("selected-topic-name").focus({ preventScroll: true });
    }
    syncTopicView();
  }
}

function startTopicPolling() {
  if (state.topicTimer || !state.selectedTopic) return;
  refreshTopicValue();
  state.topicTimer = setInterval(refreshTopicValue, 1000);
}

function stopTopicPolling() {
  clearInterval(state.topicTimer);
  state.topicTimer = null;
  state.topicRequest?.abort();
  state.topicRequest = null;
}

function syncTopicView() {
  if (isVisibleView("topics", "topics", "message")) startTopicPolling();
  else stopTopicPolling();
}

async function refreshTopicValue() {
  if (!state.selectedTopic || state.topicSelecting || state.topicRequest || document.hidden) return;
  const request = new AbortController();
  state.topicRequest = request;
  try {
    const result = await api("/api/topic-value", { signal: request.signal });
    if (request.signal.aborted) return;
    if (result.topic !== state.selectedTopic.name) {
      $("topic-value").textContent = "This shared topic subscription changed. Select Inspect to reconnect.";
      stopTopicPolling();
      return;
    }
    $("topic-value").textContent = result.value === null ? "No message received yet." : JSON.stringify(result.value, null, 2);
  } catch (error) {
    if (!request.signal.aborted) $("topic-value").textContent = error.message;
  } finally {
    if (state.topicRequest === request) state.topicRequest = null;
  }
}

function isPage(page) {
  return $("page-" + page).classList.contains("active-page");
}

function isVisibleView(page, group, view) {
  return !document.hidden && isPage(page) && displayLayout.isView(group, view);
}

function refreshVisibleLibrary() {
  if (isVisibleView("recordings", "video", "library")) refreshVideos().catch((error) => toast(error.message, true));
}

function cancelPanelInput() {
  endJog();
  Object.values(state.gripTimers).forEach((timer) => clearTimeout(timer));
}

function handleDisplayLayoutChange() {
  cancelPanelInput();
  syncJointGroupLayout();
  updateControlUI(currentRos());
  syncSystemViews();
  syncVideoViews();
  syncTopicView();
  refreshVisibleLibrary();
}

function handleMobileViewChange(group) {
  if (group === "system") syncSystemViews();
  if (group === "browser") cancelPanelInput();
  if (group === "video") {
    syncVideoViews();
    refreshVisibleLibrary();
  }
  if (group === "topics") syncTopicView();
}

function navigateFromHash(focus = false) {
  const hash = window.location.hash.slice(1);
  const page = Object.hasOwn(PAGE_TITLES, hash) ? hash : "dashboard";
  if ((state.activeSource || state.controlStarting) && page !== "control") {
    stopControl(state.activeSource, "Motion controls stopped because you left the Controls page.");
  }
  document.querySelectorAll(".page").forEach((section) => section.classList.remove("active-page"));
  document.querySelectorAll(".nav-item").forEach((link) => {
    const current = link.dataset.page === page;
    link.classList.toggle("active", current);
    if (current) link.setAttribute("aria-current", "page");
    else link.removeAttribute("aria-current");
  });
  $("page-" + page).classList.add("active-page");
  $("page-title").textContent = PAGE_TITLES[page];
  if (focus) {
    window.scrollTo(0, 0);
    $("page-title").focus({ preventScroll: true });
  }
  if (page === "system") resetLogs();
  syncSystemViews();
  syncVideoViews();
  syncTopicView();
  if (page === "dashboard") refreshDashboard().catch(() => {});
  refreshVisibleLibrary();
  if (page === "topics") {
    refreshTopics().catch((error) => { $("topic-inspector-status").textContent = error.message; });
  }
}

function wireEvents() {
  window.addEventListener("hashchange", () => navigateFromHash(true));
  $("refresh-button").addEventListener("click", () => {
    refreshStatus(true).catch(() => {});
    if (isPage("dashboard")) refreshDashboard().catch(() => {});
    if (isPage("system")) refreshLogs();
  });
  $("robot-view-reset").addEventListener("click", () => { if (window.robotViewer) window.robotViewer.resetView(); });
  $("robot-zoom-in").addEventListener("click", () => window.robotViewer?.changeZoom(1.15));
  $("robot-zoom-out").addEventListener("click", () => window.robotViewer?.changeZoom(1 / 1.15));
  $("robot-model-retry").addEventListener("click", () => {
    state.robotModelLoaded = false;
    loadRobotModel(true).catch((error) => setRobotModelMessage(error.message, true));
  });
  $("profile-select").addEventListener("change", () => { setProfileDefaults(); renderJointPresets(); });
  $("init-toggle").addEventListener("change", () => { $("init-file").disabled = !$("init-toggle").checked; });
  $("gamepad-layout-select").addEventListener("change", () => {
    try { localStorage.setItem("custom-manager-gamepad-layout", $("gamepad-layout-select").value); } catch { /* storage is optional */ }
  });
  $("start-robot").addEventListener("click", () => actionButton($("start-robot"), startFollower));
  $("stop-robot").addEventListener("click", () => actionButton($("stop-robot"), stopFollower));
  $("start-zenoh").addEventListener("click", () => actionButton($("start-zenoh"), async () => { await post("/api/zenoh/start"); toast("Zenoh daemon is running."); await refreshStatus(true); }));
  $("stop-zenoh").addEventListener("click", () => actionButton($("stop-zenoh"), async () => { await post("/api/zenoh/stop"); toast("Zenoh daemon stopped."); await refreshStatus(true); }));
  $("start-vr").addEventListener("click", () => actionButton($("start-vr"), async () => {
    await stopControl();
    await post("/api/vr/start", { model: $("vr-model").value });
    toast("VR started. Open the address in the Quest browser and press Enter VR.");
    await refreshStatus(true);
  }));
  $("vr-model").addEventListener("change", () => { state.vrModelChosen = true; refreshStatus(true); });
  $("stop-vr").addEventListener("click", () => actionButton($("stop-vr"), async () => { await post("/api/vr/stop"); toast("VR teleop stopped."); await refreshStatus(true); }));
  $("copy-vr").addEventListener("click", async () => {
    try { await navigator.clipboard.writeText($("vr-url").textContent); toast("Quest browser address copied."); }
    catch { toast("Could not copy. Type the address shown.", true); }
  });
  $("start-leader").addEventListener("click", () => actionButton($("start-leader"), async () => { await post("/api/leader/start"); toast("LG2 leader started."); await refreshStatus(true); }));
  $("stop-leader").addEventListener("click", () => actionButton($("stop-leader"), async () => { await post("/api/leader/stop"); toast("LG2 leader stopped."); await refreshStatus(true); }));
  $("refresh-logs").addEventListener("click", refreshLogs);
  $("log-follow").addEventListener("change", () => {
    if ($("log-follow").checked) $("log-output").scrollTop = $("log-output").scrollHeight;
  });
  $("log-role").addEventListener("change", () => {
    resetLogs();
    refreshLogs();
  });

  $("mode-browser").addEventListener("click", () => selectControlMode("browser"));
  $("mode-gamepad").addEventListener("click", () => selectControlMode("gamepad"));
  $("enable-control").addEventListener("click", () => startControl().catch((error) => toast(error.message, true)));
  $("disable-control").addEventListener("click", () => stopControl());
  $("joint-step").addEventListener("change", updateJointPrecision);
  $("joint-motion-speed").addEventListener("change", () => {
    try { localStorage.setItem("custom-manager-joint-motion-speed", $("joint-motion-speed").value); }
    catch { /* storage is optional */ }
  });
  $("joint-controls-list").addEventListener("input", (event) => {
    const input = event.target;
    if (!(input instanceof HTMLInputElement)) return;
    const row = input.closest(".joint-control-row");
    if (!row) return;
    const slider = row.querySelector(".joint-target-slider");
    const numeric = row.querySelector(".joint-target-number");
    if (input === slider) numeric.value = slider.value;
    else if (input === numeric && numeric.value.trim() && Number.isFinite(Number(numeric.value))) slider.value = numeric.value;
  });
  $("joint-controls-list").addEventListener("change", (event) => {
    const slider = event.target.closest(".joint-target-slider");
    if (slider) setJointTarget(slider.dataset.joint, Number(slider.value)).catch((error) => toast(error.message, true));
  });
  $("joint-controls-list").addEventListener("click", (event) => {
    const jogButton = event.target.closest(".joint-jog-button");
    if (jogButton) {
      if (event.detail === 0) jogSelected(Number(jogButton.dataset.direction), "browser", jogButton.dataset.joint);
      return;
    }
    const button = event.target.closest(".joint-set-button");
    if (!button) return;
    const row = button.closest(".joint-control-row");
    const input = row.querySelector(".joint-target-number");
    setJointTarget(button.dataset.joint, input.value.trim() ? Number(input.value) : NaN).catch((error) => toast(error.message, true));
  });
  $("joint-controls-list").addEventListener("pointerdown", (event) => {
    const button = event.target.closest(".joint-jog-button");
    if (!button || button.disabled || event.button > 0) return;
    event.preventDefault();
    try { button.setPointerCapture(event.pointerId); } catch { /* Pointer capture is optional. */ }
    beginJog(Number(button.dataset.direction), button.dataset.joint);
  });
  window.addEventListener("pointerup", endJog);
  window.addEventListener("pointercancel", endJog);
  $("joint-controls-list").addEventListener("lostpointercapture", endJog);
  $("joint-controls-list").addEventListener("toggle", (event) => {
    const group = event.target;
    if (!group.matches(".joint-control-group")) return;
    if (!group.open) endJog();
    if (displayLayout.isMobile() && group.open) {
      $("joint-controls-list").querySelectorAll(".joint-control-group[open]").forEach((other) => {
        if (other !== group) other.open = false;
      });
    }
  }, true);
  $("joint-controls-list").addEventListener("keydown", (event) => {
    if (event.key !== "Enter" || !event.target.matches(".joint-target-number")) return;
    event.preventDefault();
    const row = event.target.closest(".joint-control-row");
    setJointTarget(event.target.dataset.joint, event.target.value.trim() ? Number(event.target.value) : NaN).catch((error) => toast(error.message, true));
    row.querySelector(".joint-set-button").focus();
  });
  $("joint-preset-select").addEventListener("change", () => updateControlUI(currentRos()));
  $("save-joint-preset").addEventListener("click", () => actionButton($("save-joint-preset"), saveJointPreset));
  $("load-joint-preset").addEventListener("click", () => actionButton($("load-joint-preset"), loadJointPreset));
  $("delete-joint-preset").addEventListener("click", () => actionButton($("delete-joint-preset"), deleteJointPreset));
  $("start-moveit").addEventListener("click", () => actionButton($("start-moveit"), async () => { await post("/api/moveit/start"); toast("MoveIt started."); await refreshStatus(true); }));
  $("stop-moveit").addEventListener("click", () => actionButton($("stop-moveit"), async () => { await post("/api/moveit/stop"); toast("MoveIt stopped."); await refreshStatus(true); }));

  ["left", "right"].forEach((side) => {
    const slider = $("gripper-" + side);
    const output = $("gripper-" + side + "-value");
    slider.addEventListener("input", () => {
      output.textContent = slider.value + "%";
      clearTimeout(state.gripTimers[side]);
      state.gripTimers[side] = setTimeout(async () => {
        if (state.activeSource !== "browser") return;
        try { await post("/api/gripper", { source: "browser", side, percent: Number(slider.value) }); }
        catch (error) { toast(error.message, true); }
      }, 180);
    });
  });

  window.addEventListener("keydown", handleKeyDown);
  window.addEventListener("keyup", handleKeyUp);
  $("gyro-sensor-toggle").addEventListener("change", () => {
    if ($("gyro-sensor-toggle").checked) startGyroStream();
    else stopGyroStream();
    updateGyroSensorStatus();
  });
  window.addEventListener("blur", () => {
    if (state.activeSource || state.controlStarting) {
      stopControl(state.activeSource, "Motion controls stopped because the manager window lost focus. Re-enable controls when you return.");
    }
  });
  window.addEventListener("pagehide", () => {
    if (state.activeSource || state.controlStarting) stopControl(state.activeSource, "Motion controls stopped because the manager page closed.");
    stopCameraPreview();
  });
  document.addEventListener("visibilitychange", () => {
    if (document.hidden && (state.activeSource || state.controlStarting)) {
      stopControl(state.activeSource, "Motion controls stopped because the manager tab became hidden.");
    }
    syncSystemViews();
    syncVideoViews();
    syncTopicView();
    if (!document.hidden) {
      refreshStatus().catch(() => {});
      if (isPage("dashboard")) refreshDashboard().catch(() => {});
    }
  });

  $("start-foxglove").addEventListener("click", async () => {
    if (state.foxgloveStarting) return;
    state.foxgloveStarting = true;
    updateFoxglove(currentRos() && currentRos().processes ? currentRos().processes.foxglove : null);
    toast("Checking Foxglove bridge in ai_worker; installing it in this container if needed.");
    try {
      const result = await post("/api/foxglove/start");
      toast(offlinePreview ? "Simulated bridge started." : result.already_running
        ? "A Foxglove bridge is already listening on port 8765."
        : (result.installed_now
          ? "Foxglove bridge was installed in ai_worker and is listening on port 8765."
          : "Foxglove bridge is listening on port 8765."));
    } catch (error) {
      toast(error.message, true);
    } finally {
      state.foxgloveStarting = false;
      await refreshStatus(true).catch(() => {});
      updateFoxglove(currentRos() && currentRos().processes ? currentRos().processes.foxglove : null);
    }
  });
  $("stop-foxglove").addEventListener("click", () => actionButton($("stop-foxglove"), async () => { await post("/api/foxglove/stop"); toast("Foxglove bridge stopped."); await refreshStatus(true); }));
  $("copy-foxglove").addEventListener("click", async () => {
    try { await navigator.clipboard.writeText($("foxglove-url").textContent); toast("Connection address copied."); }
    catch { toast("Could not access the clipboard.", true); }
  });
  $("copy-foxglove-launch").addEventListener("click", async () => {
    try { await navigator.clipboard.writeText($("foxglove-launch-command").textContent); toast("PC setup and connection command copied."); }
    catch { toast("Could not access the clipboard.", true); }
  });
  $("start-recording").addEventListener("click", () => actionButton($("start-recording"), startRecording));
  $("stop-recording").addEventListener("click", () => actionButton($("stop-recording"), stopRecording));
  $("refresh-videos").addEventListener("click", () => refreshVideos().catch((error) => toast(error.message, true)));
  $("close-video").addEventListener("click", closePlayback);
  $("video-play-pause").addEventListener("click", () => togglePlayback().catch((error) => toast(error.message, true)));
  $("video-playback-seek").addEventListener("input", () => seekPlayback(Number($("video-playback-seek").value)));
  $("live-camera-select").addEventListener("change", () => {
    state.liveCameraChoice = $("live-camera-select").value;
    syncCameraChoices();
    if (state.cameraPreviewActive && !state.cameraPreviewRequest) {
      clearTimeout(state.cameraPreviewTimer);
      pollCameraPreview();
    }
  });
  $("playback-camera-select").addEventListener("change", () => {
    state.playbackCameraChoice = $("playback-camera-select").value;
    syncCameraChoices();
  });
  wideCameraView.addEventListener("change", syncCameraChoices);
  $("refresh-topics").addEventListener("click", () => refreshTopics().catch((error) => toast(error.message, true)));
  $("topic-filter").addEventListener("input", renderTopics);
}

async function bootstrap() {
  if (window.RobotModelViewer && $("robot-viewer-canvas")) {
    try {
      window.robotViewer = new window.RobotModelViewer($("robot-viewer-canvas"));
    } catch (error) {
      setRobotModelMessage(error instanceof Error ? error.message : "Could not initialize the robot model viewer.", true, false);
    }
  }
  displayLayout.bind(handleDisplayLayoutChange, handleMobileViewChange);
  syncCameraChoices();
  wireEvents();
  try {
    const savedLayout = localStorage.getItem("custom-manager-gamepad-layout");
    if (["auto", "ally-xinput", "sdl"].includes(savedLayout)) $("gamepad-layout-select").value = savedLayout;
    const savedMotionSpeed = localStorage.getItem("custom-manager-joint-motion-speed");
    if (["0.5", "1", "1.5"].includes(savedMotionSpeed)) $("joint-motion-speed").value = savedMotionSpeed;
  } catch { /* storage is optional */ }
  updateGripperLabels();
  updateControlUI(null);
  if (offlinePreview) {
    $("foxglove-help").textContent = "Start or stop the simulated bridge. Open the live console to connect Foxglove Desktop to a robot.";
    for (const id of ["foxglove-address", "open-foxglove", "foxglove-setup"]) $(id).classList.add("hidden");
  }
  updateFoxglove(null);
  updateRecordingStatus(null);
  navigateFromHash();
  showApp();
  window.addEventListener("beforeunload", () => {
    if (state.activeSource) {
      navigator.sendBeacon("/api/control/stop", new Blob([JSON.stringify({ source: state.activeSource })], { type: "application/json" }));
    }
  });
}

bootstrap();
