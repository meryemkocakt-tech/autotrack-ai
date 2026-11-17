// AutoTrack Driver Station - Electron ana sureci
// Sorumlu: Meryem Nur Kocak (WP7)
// Pencereyi acar; butun is renderer/ icindeki arayuzde (tarayicida da acilabilir).
const { app, BrowserWindow, Menu, powerSaveBlocker, shell } = require("electron");
const path = require("path");

let win = null;
let blockerId = null;

function createWindow() {
  win = new BrowserWindow({
    width: 1440,
    height: 900,
    minWidth: 1100,
    minHeight: 700,
    backgroundColor: "#0c0e11",
    title: "AutoTrack Driver Station",
    titleBarStyle: process.platform === "darwin" ? "hiddenInset" : "default",
    autoHideMenuBar: true,
    webPreferences: {
      preload: path.join(__dirname, "preload.js"),
      contextIsolation: true,
      nodeIntegration: false,
      backgroundThrottling: false   // pencere arkadayken de heartbeat aksamasin
    }
  });
  win.loadFile(path.join(__dirname, "renderer", "index.html"));
  // Dis baglantilar tarayicida acilsin
  win.webContents.setWindowOpenHandler(({ url }) => {
    shell.openExternal(url);
    return { action: "deny" };
  });
}

app.whenReady().then(() => {
  // Sahada ekran kararmasin
  blockerId = powerSaveBlocker.start("prevent-display-sleep");
  if (process.platform !== "darwin") Menu.setApplicationMenu(null);
  createWindow();
  app.on("activate", () => {
    if (BrowserWindow.getAllWindows().length === 0) createWindow();
  });
});

app.on("window-all-closed", () => {
  if (blockerId !== null) powerSaveBlocker.stop(blockerId);
  app.quit();
});
