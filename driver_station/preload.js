// Arayuze sadece zararsiz bilgileri acar (Node erisimi yok).
const { contextBridge } = require("electron");

contextBridge.exposeInMainWorld("ds", {
  platform: process.platform,
  isElectron: true,
  versions: { electron: process.versions.electron, chrome: process.versions.chrome }
});
