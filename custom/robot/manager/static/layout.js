"use strict";

window.managerLayout = (() => {
  const key = "custom-manager-display-layout";
  const options = ["auto", "mobile", "desktop"];
  const compactScreen = window.matchMedia(
    "(max-width: 760px), (max-width: 1100px) and (orientation: portrait), " +
    "(max-width: 1440px) and (max-height: 650px), (max-width: 1440px) and (any-pointer: coarse)",
  );
  const root = document.documentElement;
  if (new URLSearchParams(location.search).get("desktop-app") === "1") root.dataset.desktopApp = "true";
  const groups = new Map();
  let preference = "auto";
  let onLayoutChange;
  let onViewChange;
  try {
    const stored = localStorage.getItem(key);
    if (options.includes(stored)) preference = stored;
  } catch { /* The layout still works without storage. */ }

  function isMobile() {
    return root.dataset.layout === "mobile";
  }

  function updateDisclosures() {
    document.querySelectorAll(".layout-disclosure").forEach((detail) => { detail.open = !isMobile(); });
  }

  function applyLayout() {
    const next = preference === "auto" ? (compactScreen.matches ? "mobile" : "desktop") : preference;
    if (next === root.dataset.layout) return;
    root.dataset.layout = next;
    if (onLayoutChange) {
      updateDisclosures();
      onLayoutChange();
    }
  }

  function updateGroup(group) {
    group.buttons.forEach((button) => button.setAttribute("aria-pressed", String(button.dataset.view === group.view)));
    group.panels.forEach((panel) => panel.classList.toggle("mobile-panel-off", panel.dataset.mobilePanel !== group.key + ":" + group.view));
  }

  function setView(key, view) {
    const group = groups.get(key);
    if (!group || group.view === view || !group.buttons.some((button) => button.dataset.view === view)) return;
    group.view = view;
    updateGroup(group);
    onViewChange(key, view);
  }

  function isView(key, view) {
    return !isMobile() || groups.get(key)?.view === view;
  }

  function bind(layoutChanged, viewChanged) {
    onLayoutChange = layoutChanged;
    onViewChange = viewChanged;
    const picker = document.getElementById("display-layout");
    picker.value = preference;
    picker.addEventListener("change", () => {
      if (!options.includes(picker.value)) return;
      preference = picker.value;
      try { localStorage.setItem(key, preference); } catch { /* Storage is optional. */ }
      applyLayout();
    });
    compactScreen.addEventListener("change", applyLayout);

    document.querySelectorAll("[data-mobile-views]").forEach((element) => {
      const key = element.dataset.mobileViews;
      const buttons = Array.from(element.querySelectorAll("button[data-view]"));
      const panels = Array.from(document.querySelectorAll('[data-mobile-panel^="' + key + ':"]'));
      const group = { key, buttons, panels, view: buttons[0].dataset.view };
      groups.set(key, group);
      buttons.forEach((button) => button.addEventListener("click", () => setView(key, button.dataset.view)));
      updateGroup(group);
    });
    updateDisclosures();
  }

  applyLayout();
  return { isMobile, isView, setView, bind };
})();
