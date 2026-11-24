// AutoTrack Driver Station - Electron ana sureci
// Sorumlu: Meryem Nur Kocak (WP7)
// Pencereyi acar; butun is renderer/ icindeki arayuzde (tarayicida da acilabilir).
const { app, BrowserWindow, Menu, powerSaveBlocker, shell, ipcMain, safeStorage } = require("electron");
const path = require("path");
const fs = require("fs");
const jetson = require("./jetson");

let win = null;
let blockerId = null;

// Pencere arkada kalınca "buradayım" sinyali yavaşlamasın (24 Kasım, Windows: pencere başka
// pencerelerin altında kalınca Driver Station bağlantısı koptu, pencereye tıklayınca geri geldi).
// backgroundThrottling tek başına yetmiyor: Windows'ta Chromium örtülen pencereyi "gizli" sayıp
// zamanlayıcıları yavaşlatıyor. Bu üç ayar onu kapatır.
app.commandLine.appendSwitch("disable-features", "CalculateNativeWinOcclusion");
app.commandLine.appendSwitch("disable-background-timer-throttling");
app.commandLine.appendSwitch("disable-renderer-backgrounding");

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

// ---------------------------------------------------------------- "Araca Bağlan"
// Jetson şifresi işletim sisteminin anahtarlığıyla şifrelenip sadece bu bilgisayarda saklanır.
const credFile = () => path.join(app.getPath("userData"), "jetson-sifre.bin");

function loadPassword() {
  try {
    if (!safeStorage.isEncryptionAvailable() || !fs.existsSync(credFile())) return null;
    return safeStorage.decryptString(fs.readFileSync(credFile()));
  } catch { return null; }
}
function savePassword(pw) {
  try {
    if (safeStorage.isEncryptionAvailable()) fs.writeFileSync(credFile(), safeStorage.encryptString(pw));
  } catch { /* saklanamazsa her seferinde sorulur */ }
}
function forgetPassword() { try { fs.unlinkSync(credFile()); } catch { /* yok */ } }

ipcMain.handle("jetson:hasPassword", () => !!loadPassword());
ipcMain.handle("jetson:forget", () => { forgetPassword(); return true; });
ipcMain.handle("jetson:find", (e, savedHost) =>
  jetson.findJetson({ savedHost, log: (m) => e.sender.send("jetson:log", m) }));
ipcMain.handle("jetson:prepare", async (e, { hosts, password, remember }) => {
  const pw = password || loadPassword();
  if (!pw) return { ok: false, reason: "nopw" };
  const r = await jetson.prepare({
    hosts, password: pw,
    step: (id, state, text) => e.sender.send("jetson:step", { id, state, text }),
  });
  if (r.reason === "auth") forgetPassword();
  else if (password && remember) savePassword(password);
  return r;
});
ipcMain.handle("jetson:shutdown", async (e, { host, mode }) => {
  const pw = loadPassword();
  if (!pw) return { ok: false, message: "Önce bir kez 'Araca Bağlan' ile şifre girin" };
  try { return await jetson.shutdown({ host, password: pw, mode }); }
  catch (err) { return { ok: false, message: String(err.message || err) }; }
});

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
