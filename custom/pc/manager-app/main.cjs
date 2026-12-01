"use strict";

const { app, BrowserWindow, dialog, ipcMain, Menu, net, protocol, session, shell, WebContentsView } = require("electron");
const { createHash, X509Certificate } = require("node:crypto");
const { mkdir, readFile, rename, writeFile } = require("node:fs/promises");
const { dirname, join } = require("node:path");
const { pathToFileURL } = require("node:url");
const {
  DEFAULT_SETTINGS, validateSettings, readService, changeService, readServiceLogs,
  hostnameForURL, readRobotCertificate, probeDashboard,
} = require("./robot.cjs");
const { PREVIEW_SCHEME, PREVIEW_URL, createPreviewHandler, isPreviewURL } = require("./preview.cjs");

const APP_SCHEME = "robot-manager-desktop";
const APP_URL = APP_SCHEME + "://local/index.html";
const TOOLBAR_HEIGHT = 58;
const LOCAL_FILES = new Map([
  ["/index.html", "ui/index.html"], ["/style.css", "ui/style.css"], ["/app.js", "ui/app.js"],
  ["/icon.svg", "assets/icon.svg"],
]);
protocol.registerSchemesAsPrivileged([
  { scheme: APP_SCHEME, privileges: { standard: true, secure: true } },
  { scheme: PREVIEW_SCHEME, privileges: { standard: true, secure: true, supportFetchAPI: true, corsEnabled: true, stream: true } },
]);
app.enableSandbox();

let win;
let dashboard;
let trustedTarget;
let preview;
let previewSession;
let returnFromPreview = "manager";
let settings = DEFAULT_SETTINGS;
let currentService;
let page = "manager";
let status = { phase: "checking", label: "Checking connection", detail: "" };
let busy = false;
let errorText = "";
let logsText = "";

function snapshot() {
  return {
    settings, page, status, busy, errorText, logsText,
    dashboardVisible: status.phase === "ready" && page === "manager" && Boolean(dashboard),
    previewVisible: page === "preview" && Boolean(preview?.ready),
    previewError: preview?.error || "",
    canStart: currentService?.load === "loaded" && ["inactive", "failed"].includes(currentService.active),
    canStop: currentService?.load === "loaded" && currentService.active === "active",
  };
}

function render() {
  if (!win || win.isDestroyed()) return;
  const state = snapshot();
  for (const [view, visible] of [[dashboard, state.dashboardVisible], [preview?.view, state.previewVisible]]) {
    if (!view) continue;
    if (!visible && view.getVisible()) win.webContents.focus();
    view.setVisible(visible);
  }
  win.webContents.send("desktop:changed", state);
}

function setStatus(phase, label, detail = "") {
  status = { phase, label, detail };
  render();
}

function leaveDashboard() {
  if (!dashboard) return;
  win.webContents.focus();
  const previous = dashboard;
  dashboard = null;
  trustedTarget = null;
  win.contentView.removeChildView(previous);
  if (!previous.webContents.isDestroyed()) previous.webContents.close();
}

function layoutViews() {
  const [width, height] = win.getContentSize();
  const bounds = { x: 0, y: TOOLBAR_HEIGHT, width, height: Math.max(1, height - TOOLBAR_HEIGHT) };
  dashboard?.setBounds(bounds);
  preview?.view?.setBounds(bounds);
}

function interceptExternalURL(url, origin) {
  let address;
  try { address = new URL(url); } catch { return; }
  const foxgloveSocket = "ws://" + new URL(origin).hostname + ":8765";
  const isFoxglove = address.protocol === "foxglove:" && address.hostname === "open" &&
    !address.username && !address.password && !address.port && !address.pathname && !address.hash &&
    address.searchParams.size === 2 && address.searchParams.get("ds") === "foxglove-websocket" &&
    address.searchParams.get("ds.url") === foxgloveSocket;
  if (isFoxglove || address.href === "https://foxglove.dev/download") {
    shell.openExternal(address.href).catch((error) => {
      if (!win.isDestroyed()) dialog.showMessageBox(win, { type: "error", message: "Could not open Foxglove", detail: error.message });
    });
  }
}

function originOf(value) {
  try { return new URL(value).origin; } catch { return ""; }
}

function dashboardSession(origin, hostname, fingerprint) {
  // A renewed robot certificate gets its own Chromium verifier cache.
  const id = createHash("sha256").update(origin + "\n" + fingerprint).digest("hex").slice(0, 32);
  const partition = session.fromPartition("persist:robot-manager-" + id);
  partition.setCertificateVerifyProc(({ hostname: requestHost, certificate }, callback) => {
    try {
      const matches = requestHost === hostname && new X509Certificate(certificate.data).fingerprint256 === fingerprint;
      callback(matches ? 0 : -2);
    } catch {
      callback(-2);
    }
  });
  partition.webRequest.onBeforeRequest(({ url }, callback) => {
    callback({ cancel: !url.startsWith("data:") && !url.startsWith("blob:") && originOf(url) !== origin });
  });
  const canCopy = (permission, from) => permission === "clipboard-sanitized-write" && originOf(from) === origin;
  partition.setPermissionCheckHandler((_contents, permission, requestingOrigin) => canCopy(permission, requestingOrigin));
  partition.setPermissionRequestHandler((_contents, permission, callback, details) =>
    callback(details.isMainFrame && canCopy(permission, details.requestingUrl)));
  return partition;
}

async function loadDashboard(target) {
  if (dashboard && trustedTarget?.url === target.url &&
      trustedTarget.certificate.fingerprint256 === target.certificate.fingerprint256) return;
  leaveDashboard();
  const dashboardURL = new URL(target.url);
  const origin = dashboardURL.origin;
  const partition = dashboardSession(origin, hostnameForURL(target.url), target.certificate.fingerprint256);
  const view = new WebContentsView({
    webPreferences: { session: partition, sandbox: true, contextIsolation: true, nodeIntegration: false },
  });
  view.setBackgroundColor("#101923");
  view.setVisible(false);
  const contents = view.webContents;
  contents.setWindowOpenHandler(({ url }) => {
    interceptExternalURL(url, origin);
    return { action: "deny" };
  });
  contents.on("will-navigate", (event, url) => {
    if (originOf(url) === origin) return;
    event.preventDefault();
    interceptExternalURL(url, origin);
  });
  contents.on("will-redirect", (event, url) => {
    if (originOf(url) !== origin) event.preventDefault();
  });
  contents.on("render-process-gone", () => {
    if (dashboard !== view || win.isDestroyed()) return;
    leaveDashboard();
    setStatus("error", "Dashboard closed unexpectedly", "Refresh the connection to reopen the dashboard.");
  });
  dashboard = view;
  trustedTarget = target;
  win.contentView.addChildView(view);
  layoutViews();
  try {
    dashboardURL.searchParams.set("desktop-app", "1");
    await contents.loadURL(dashboardURL.href);
  } catch (error) {
    leaveDashboard();
    throw error;
  }
}

function offlineSession() {
  if (previewSession) return previewSession;
  previewSession = session.fromPartition("persist:robot-manager-offline-preview");
  previewSession.webRequest.onBeforeRequest(({ url }, callback) => {
    callback({ cancel: !isPreviewURL(url) && !url.startsWith("data:") && !url.startsWith("blob:") });
  });
  previewSession.setPermissionCheckHandler(() => false);
  previewSession.setPermissionRequestHandler((_contents, _permission, reply) => reply(false));
  return previewSession;
}

function leavePreview() {
  if (!preview) return;
  const { view, partition } = preview;
  preview = undefined;
  if (view) {
    win.webContents.focus();
    win.contentView.removeChildView(view);
    if (!view.webContents.isDestroyed()) view.webContents.close();
  }
  partition?.protocol.unhandle(PREVIEW_SCHEME);
}

function previewFailed(active, message) {
  if (active !== preview || win.isDestroyed()) return;
  leavePreview();
  preview = { error: message };
  render();
}

async function openPreview() {
  if (win.isDestroyed() || (page === "preview" && !preview?.error)) return;
  if (page !== "preview") returnFromPreview = page;
  const active = { ready: false };
  preview = active;
  showPage("preview");
  try {
    const directory = app.isPackaged ? join(__dirname, "preview-static") : join(__dirname, "../../robot/manager/static");
    const handler = await createPreviewHandler(directory);
    if (active !== preview || win.isDestroyed()) return;
    const partition = offlineSession();
    partition.protocol.handle(PREVIEW_SCHEME, handler);
    active.partition = partition;
    const view = new WebContentsView({
      webPreferences: { session: partition, sandbox: true, contextIsolation: true, nodeIntegration: false },
    });
    active.view = view;
    view.setBackgroundColor("#101923");
    view.setVisible(false);
    const contents = view.webContents;
    contents.setWindowOpenHandler(() => ({ action: "deny" }));
    for (const eventName of ["will-navigate", "will-redirect"]) {
      contents.on(eventName, (event, url) => { if (!isPreviewURL(url)) event.preventDefault(); });
    }
    contents.on("render-process-gone", () => previewFailed(active, "The offline preview closed unexpectedly. Try opening it again."));
    win.contentView.addChildView(view);
    layoutViews();
    await contents.loadURL(PREVIEW_URL);
    if (active !== preview || win.isDestroyed()) return;
    active.ready = true;
    render();
    contents.focus();
  } catch (error) {
    previewFailed(active, "Could not load the offline preview. " + error.message);
  }
}

async function exitPreview() {
  if (page !== "preview") return;
  leavePreview();
  showPage(returnFromPreview);
  if (page === "manager" && !busy && status.phase === "checking") {
    await runTask(() => checkRobot({ focusDashboard: true }));
  }
}

async function checkRobot({ focusDashboard = false } = {}) {
  currentService = null;
  currentService = await readService(settings);
  if (currentService.load !== "loaded") {
    leaveDashboard();
    setStatus("error", "Console service unavailable",
      "Install the console service on the Robot PC for this SSH account, then refresh.");
    return;
  }
  switch (currentService.active) {
    case "active": {
      const certificate = readRobotCertificate(currentService.pem, hostnameForURL(settings.url));
      await probeDashboard(settings.url, certificate);
      await loadDashboard({ url: settings.url, certificate });
      setStatus("ready", "Console running", settings.url);
      if (focusDashboard && page === "manager") dashboard.webContents.focus();
      break;
    }
    case "activating":
    case "reloading":
      leaveDashboard();
      setStatus("pending", "Starting console", "Waiting for the Robot PC to finish starting.");
      break;
    case "deactivating":
      leaveDashboard();
      setStatus("pending", "Stopping console", "Waiting for shutdown on the Robot PC.");
      break;
    case "failed":
      leaveDashboard();
      setStatus("error", "Console service failed", "Open the service logs or try starting the console.");
      break;
    default:
      leaveDashboard();
      if (currentService.result && currentService.result !== "success") {
        setStatus("error", "Console stopped with an error", "Open the service logs to review the shutdown.");
      } else {
        setStatus("stopped", "Console stopped", "Robot PC is reachable.");
      }
  }
}

async function runTask(task, onError = (error) => {
  leaveDashboard();
  setStatus("error", currentService?.active === "active" ? "Dashboard unavailable" : "Connection unavailable", error.message);
}) {
  if (busy || win.isDestroyed()) return;
  busy = true;
  errorText = "";
  render();
  try { await task(); }
  catch (error) {
    if (!win.isDestroyed()) onError(error);
  } finally {
    busy = false;
    render();
  }
}

function performServiceAction(action) {
  return runTask(async () => {
    const state = snapshot();
    if (action === "start" ? !state.canStart : !state.canStop) return;
    if (action !== "start") {
      const label = action === "stop" ? "Stop console" : "Restart console";
      const answer = await dialog.showMessageBox(win, {
        type: "warning", buttons: ["Cancel", label], defaultId: 0, cancelId: 0,
        message: label + "?",
        detail: "This shuts down the ROS processes started by the console. Use the Controls page to stop manual motion.",
      });
      if (answer.response !== 1 || win.isDestroyed()) return;
    }
    page = "manager";
    leaveDashboard();
    const label = { start: "Starting console", stop: "Stopping console", restart: "Restarting console" }[action];
    setStatus("pending", label, "Waiting for the Robot PC.");
    try {
      await changeService(settings, action);
    } catch (error) {
      // Keep the failure details and refresh the available actions next.
      try { currentService = await readService(settings); } catch { currentService = null; }
      setStatus("error", label + " failed", error.message);
      return;
    }
    await checkRobot({ focusDashboard: action !== "stop" });
  });
}

function settingsFile() {
  return join(app.getPath("userData"), "connection.json");
}

async function loadSettings() {
  try { settings = validateSettings(JSON.parse(await readFile(settingsFile(), "utf8"))); }
  catch (error) {
    if (error.code === "ENOENT") return;
    page = "settings";
    errorText = "Could not read the saved connection. Check the connection settings and save them again.";
  }
}

async function saveSettings(fields) {
  return runTask(async () => {
    const next = validateSettings(fields);
    const file = settingsFile();
    await mkdir(dirname(file), { recursive: true });
    await writeFile(file + ".tmp", JSON.stringify(next, null, 2) + "\n", { mode: 0o600 });
    await rename(file + ".tmp", file);
    settings = next;
    leaveDashboard();
    page = "manager";
    setStatus("checking", "Checking connection");
    try { await checkRobot({ focusDashboard: true }); }
    catch (error) { setStatus("error", "Connection unavailable", error.message); }
  }, (error) => { errorText = error.message; });
}

function showPage(next) {
  page = next;
  errorText = "";
  render();
  if (next === "manager" && snapshot().dashboardVisible) dashboard.webContents.focus();
}

async function openLogs() {
  if (busy) return;
  logsText = "";
  showPage("logs");
  await runTask(async () => { logsText = await readServiceLogs(settings); },
    (error) => { errorText = error.message; });
}

function serviceMenu() {
  const state = snapshot();
  const menu = Menu.buildFromTemplate([
    { label: "Start console", enabled: !busy && state.canStart, click: () => performServiceAction("start") },
    { label: "Stop console", enabled: !busy && state.canStop, click: () => performServiceAction("stop") },
    { label: "Restart console", enabled: !busy && state.canStop, click: () => performServiceAction("restart") },
    { type: "separator" },
    { label: "View service logs", enabled: !busy, click: openLogs },
    { label: "Refresh status", enabled: !busy, click: () => runTask(() => checkRobot()) },
    { label: "Connection settings", enabled: !busy, click: () => showPage("settings") },
    { type: "separator" },
    { label: "Open offline preview", click: openPreview },
  ]);
  menu.popup({ window: win, x: Math.max(0, win.getContentSize()[0] - 206), y: TOOLBAR_HEIGHT - 4 });
}

function isShell(event) {
  return event.sender === win?.webContents && event.senderFrame?.url === APP_URL;
}

function registerShellIPC() {
  ipcMain.handle("desktop:state", (event) => isShell(event) ? snapshot() : null);
  ipcMain.handle("desktop:action", async (event, action, payload) => {
    if (!isShell(event)) return;
    if (action === "preview") return openPreview();
    if (action === "exit-preview") return exitPreview();
    if (page === "preview") return;
    if (action === "menu") { serviceMenu(); return; }
    if (busy) return;
    switch (action) {
      case "start": await performServiceAction("start"); break;
      case "refresh": await runTask(() => checkRobot({ focusDashboard: true })); break;
      case "settings": showPage("settings"); break;
      case "back": showPage("manager"); break;
      case "save": await saveSettings(payload); break;
      case "logs": await openLogs(); break;
    }
  });
}

function registerShellProtocol() {
  protocol.handle(APP_SCHEME, ({ url }) => {
    const address = new URL(url);
    const file = address.hostname === "local" && LOCAL_FILES.get(address.pathname);
    return file ? net.fetch(pathToFileURL(join(__dirname, file)).href) : new Response(null, { status: 404 });
  });
}

async function startApp() {
  await loadSettings();
  registerShellProtocol();
  registerShellIPC();
  win = new BrowserWindow({
    title: "AI Worker Console", width: 1360, height: 830, minWidth: 420, minHeight: 360,
    backgroundColor: "#101923", show: false, autoHideMenuBar: true,
    webPreferences: { preload: join(__dirname, "preload.cjs"), sandbox: true, contextIsolation: true, nodeIntegration: false },
  });
  win.removeMenu();
  win.webContents.setWindowOpenHandler(() => ({ action: "deny" }));
  win.webContents.on("will-navigate", (event) => event.preventDefault());
  win.on("resize", layoutViews);
  win.on("close", () => { leavePreview(); leaveDashboard(); });
  win.once("ready-to-show", () => win.show());
  await win.loadURL(APP_URL);
  if (page === "manager") await runTask(() => checkRobot({ focusDashboard: true }));
  const timer = setInterval(async () => {
    if (busy || win.isDestroyed() || page !== "manager") return;
    if (status.phase === "pending") {
      await runTask(() => checkRobot());
    } else if (status.phase === "ready" && trustedTarget) {
      const target = trustedTarget;
      try { await probeDashboard(target.url, target.certificate); }
      catch {
        if (trustedTarget === target && !win.isDestroyed()) await runTask(() => checkRobot());
      }
    }
  }, 6000);
  win.once("closed", () => clearInterval(timer));
}

if (app.requestSingleInstanceLock()) {
  app.on("second-instance", () => {
    if (!win || win.isDestroyed()) return;
    if (win.isMinimized()) win.restore();
    win.focus();
  });
  app.on("window-all-closed", () => app.quit());
  app.whenReady().then(startApp).catch((error) => {
    dialog.showErrorBox("AI Worker Console could not open", error.message);
    app.quit();
  });
} else {
  app.quit();
}
