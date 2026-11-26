// Arayuze sadece zararsiz bilgileri ve "Araca Bağlan" islemlerini acar (Node erisimi yok).
const { contextBridge, ipcRenderer } = require("electron");

contextBridge.exposeInMainWorld("ds", {
  platform: process.platform,
  isElectron: true,
  versions: { electron: process.versions.electron, chrome: process.versions.chrome },
  // "Buradayim" sinyali ana surecten gider (heartbeat.js); arayuz sadece hedefi ve canli oldugunu soyler
  hb: {
    target: (host, port) => ipcRenderer.send("hb:target", host ? { host, port } : null),
    alive: () => ipcRenderer.send("hb:alive"),
    onSlow: (fn) => { const h = (_e, ms, fails) => fn(ms, fails); ipcRenderer.on("hb:slow", h); return () => ipcRenderer.off("hb:slow", h); },
    onRtt: (fn) => { const h = (_e, ms) => fn(ms); ipcRenderer.on("hb:rtt", h); return () => ipcRenderer.off("hb:rtt", h); },
  },
  lastCrash: () => ipcRenderer.invoke("app:lastCrash"),
  version: () => ipcRenderer.invoke("app:version"),
  // Kayıtları Jetson'dan bilgisayara indirme (downloads.js)
  rec: {
    download: (host) => ipcRenderer.invoke("rec:download", { host }),
    cancel: () => ipcRenderer.send("rec:cancel"),
    car: (enabled) => ipcRenderer.send("rec:car", { enabled }),
    open: (dir) => ipcRenderer.invoke("rec:open", dir),
    onState: (fn) => { const h = (_e, d) => fn(d); ipcRenderer.on("rec:state", h); return () => ipcRenderer.off("rec:state", h); },
  },
  jetson: {
    hasPassword: () => ipcRenderer.invoke("jetson:hasPassword"),
    forget: () => ipcRenderer.invoke("jetson:forget"),
    setPassword: (pw) => ipcRenderer.invoke("jetson:setPassword", pw),
    find: (savedHost, quiet = false) => ipcRenderer.invoke("jetson:find", { savedHost, quiet }),
    prepare: (args) => ipcRenderer.invoke("jetson:prepare", args),
    shutdown: (args) => ipcRenderer.invoke("jetson:shutdown", args),
    onStep: (fn) => { const h = (_e, d) => fn(d); ipcRenderer.on("jetson:step", h); return () => ipcRenderer.off("jetson:step", h); },
    onLog: (fn) => { const h = (_e, d) => fn(d); ipcRenderer.on("jetson:log", h); return () => ipcRenderer.off("jetson:log", h); },
  },
});
