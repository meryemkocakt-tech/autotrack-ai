// Arayuze sadece zararsiz bilgileri ve "Araca Bağlan" islemlerini acar (Node erisimi yok).
const { contextBridge, ipcRenderer } = require("electron");

contextBridge.exposeInMainWorld("ds", {
  platform: process.platform,
  isElectron: true,
  versions: { electron: process.versions.electron, chrome: process.versions.chrome },
  jetson: {
    hasPassword: () => ipcRenderer.invoke("jetson:hasPassword"),
    forget: () => ipcRenderer.invoke("jetson:forget"),
    find: (savedHost) => ipcRenderer.invoke("jetson:find", savedHost),
    prepare: (args) => ipcRenderer.invoke("jetson:prepare", args),
    shutdown: (args) => ipcRenderer.invoke("jetson:shutdown", args),
    onStep: (fn) => { const h = (_e, d) => fn(d); ipcRenderer.on("jetson:step", h); return () => ipcRenderer.off("jetson:step", h); },
    onLog: (fn) => { const h = (_e, d) => fn(d); ipcRenderer.on("jetson:log", h); return () => ipcRenderer.off("jetson:log", h); },
  },
});
