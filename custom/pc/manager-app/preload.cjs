"use strict";

const { contextBridge, ipcRenderer } = require("electron");

contextBridge.exposeInMainWorld("robotDesktop", {
  getState: () => ipcRenderer.invoke("desktop:state"),
  act: (action, payload) => ipcRenderer.invoke("desktop:action", action, payload),
  onState: (callback) => ipcRenderer.on("desktop:changed", (_event, state) => callback(state)),
});
