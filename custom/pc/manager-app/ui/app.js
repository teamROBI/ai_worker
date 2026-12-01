"use strict";

const desktop = window.robotDesktop;
const byId = (id) => document.getElementById(id);
const form = byId("settings-form");
let lastPage;

function render(state) {
  if (!state) return;
  const { status, busy, page } = state;
  const isPreview = page === "preview";
  const toolbarStatus = byId("toolbar-status");
  toolbarStatus.textContent = isPreview ? "Offline preview" : status.label;
  toolbarStatus.dataset.phase = isPreview ? "preview" : status.phase;
  byId("service-menu").hidden = isPreview;
  byId("exit-preview").hidden = !isPreview;
  byId("overview").hidden = state.dashboardVisible || page !== "manager";
  byId("connection-settings").hidden = page !== "settings";
  byId("service-logs").hidden = page !== "logs";
  byId("preview-status").hidden = !isPreview || state.previewVisible;
  byId("preview-message").textContent = state.previewError || "Loading simulated data…";
  byId("preview-retry").hidden = !state.previewError;

  const overviewStatus = byId("overview-status");
  if (overviewStatus.textContent !== status.label) overviewStatus.textContent = status.label;
  overviewStatus.dataset.phase = status.phase;
  byId("overview-address").textContent = state.settings.url;
  if (byId("overview-detail").textContent !== status.detail) byId("overview-detail").textContent = status.detail;
  document.querySelector('[data-action="start"]').hidden = !state.canStart || status.phase === "pending";

  if (page === "settings" && lastPage !== page) {
    form.elements.sshHost.value = state.settings.sshHost;
    form.elements.url.value = state.settings.url;
    form.elements.sshHost.focus();
  }
  const error = page === "logs" ? byId("logs-error") : byId("settings-error");
  error.textContent = state.errorText;
  error.hidden = !state.errorText;
  byId("logs-content").textContent = state.logsText || (busy ? "Reading service logs…" : "No service log entries.");

  document.querySelectorAll("button, input").forEach((control) => {
    control.disabled = busy && !["preview", "exit-preview"].includes(control.dataset.action);
  });
  lastPage = page;
}

document.querySelectorAll("[data-action]").forEach((button) => {
  button.addEventListener("click", () => desktop.act(button.dataset.action));
});
form.addEventListener("submit", (event) => {
  event.preventDefault();
  desktop.act("save", Object.fromEntries(new FormData(form)));
});
desktop.onState(render);
desktop.getState().then(render);
