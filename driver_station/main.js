// AutoTrack Driver Station - Electron ana sureci
// Sorumlu: Meryem Nur Kocak (WP7)
// Pencereyi acar; butun is renderer/ icindeki arayuzde (tarayicida da acilabilir).
const { app, BrowserWindow, Menu, powerSaveBlocker, shell, ipcMain, safeStorage } = require("electron");
const path = require("path");
const fs = require("fs");
const jetson = require("./jetson");
const { createHeartbeat } = require("./heartbeat");
const { createDownloader } = require("./downloads");

let win = null;
let blockerId = null;

// Pencere arkada kalınca "buradayım" sinyali yavaşlamasın (24 Kasım, Windows: pencere başka
// pencerelerin altında kalınca Driver Station bağlantısı koptu, pencereye tıklayınca geri geldi).
// backgroundThrottling tek başına yetmiyor: Windows'ta Chromium örtülen pencereyi "gizli" sayıp
// zamanlayıcıları yavaşlatıyor. Bu üç ayar onu kapatır.
app.commandLine.appendSwitch("disable-features", "CalculateNativeWinOcclusion");
app.commandLine.appendSwitch("disable-background-timer-throttling");
app.commandLine.appendSwitch("disable-renderer-backgrounding");

// Ekran karti kapali (25 Kasim): Windows'ta uygulama iki kez hata yazmadan siyah ekrana dustu.
// Arayuz basit, ekran kartina ihtiyaci yok; bu tur cokmelerin en sik sebebi GPU sureci.
app.disableHardwareAcceleration();

// ---------------------------------------------------------------- cokme kaydi
const crashLog = () => path.join(app.getPath("userData"), "cokme-kaydi.txt");
let lastCrash = null;          // yeniden yuklenen arayuze "neden" gostermek icin
function logCrash(what) {
  if (uiMemMb != null) what += `, son bellek ${uiMemMb} MB`;
  lastCrash = { what, at: new Date().toLocaleTimeString("tr-TR") };
  try { fs.appendFileSync(crashLog(), `${new Date().toISOString()}  ${what}\n`); } catch { /* yok */ }
}

// "Buradayim" sinyali ana surecten (heartbeat.js)
const toUi = (ch, ...a) => { if (win && !win.isDestroyed()) win.webContents.send(ch, ...a); };
const hb = createHeartbeat({
  onRtt: (ms) => toUi("hb:rtt", ms),
  onSlow: (gapMs, fails) => { toUi("hb:slow", gapMs, fails); if (dl) dl.slow(); },
});

// Bellek takibi: cokme olursa kayda o anki arayuz bellegi de yazilsin (sizinti mi, degil mi)
let uiMemMb = null;
setInterval(() => {
  try {
    const m = app.getAppMetrics().find((p) => p.type === "Tab" || p.type === "Renderer");
    if (m) uiMemMb = Math.round(m.memory.workingSetSize / 1024);
  } catch { /* yok */ }
}, 30000);
ipcMain.on("hb:target", (e, t) => hb.setTarget(t));
ipcMain.on("hb:alive", () => hb.uiAlive());
ipcMain.handle("app:lastCrash", () => { const c = lastCrash; lastCrash = null; return c; });
ipcMain.handle("app:version", () => app.getVersion());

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

  // Arayuz cokerse ya da donarsa: kaydet ve kendini yeniden yukle. Bu arada sinyal kesildigi
  // icin arac zaten Disable olur; yeniden yuklenince tekrar Enable'a basmak gerekir.
  win.webContents.on("render-process-gone", (e, details) => {
    logCrash(`arayuz coktu (${details.reason}, kod ${details.exitCode})`);
    setTimeout(() => { if (win && !win.isDestroyed()) win.reload(); }, 500);
  });
  let hangTimer = null;
  win.on("unresponsive", () => {
    clearTimeout(hangTimer);
    hangTimer = setTimeout(() => {
      logCrash("arayuz 4 sn cevap vermedi");
      if (win && !win.isDestroyed()) win.webContents.forcefullyCrashRenderer();
    }, 4000);
  });
  win.on("responsive", () => clearTimeout(hangTimer));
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
// Ayarlar'dan şifre girilebilsin (önce Araca Bağlan'a gerek kalmasın)
ipcMain.handle("jetson:setPassword", (e, pw) => {
  if (!pw) return false;
  if (!safeStorage.isEncryptionAvailable()) return false;
  savePassword(pw);
  return true;
});
ipcMain.handle("jetson:forget", () => { forgetPassword(); return true; });
ipcMain.handle("jetson:find", (e, { savedHost, quiet }) =>
  jetson.findJetson({ savedHost, quiet, log: quiet ? () => {} : (m) => e.sender.send("jetson:log", m) }));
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

// ---------------------------------------------------------------- kayıtları indir
// Belgeler/AutoTrack Kayitlari/<gün>/ altına (bags/..., autotrack_logs/...)
let dl = null;
const recDir = () => path.join(app.getPath("documents"), "AutoTrack Kayitlari");
ipcMain.handle("rec:download", async (e, { host }) => {
  const pw = loadPassword();
  if (!pw) return { ok: false, message: "Önce bir kez 'Araca Bağlan' ile ya da Ayarlar'dan Jetson şifresini girin" };
  if (!host) return { ok: false, message: "Araç adresi yok" };
  return dl.run({ host, password: pw });
});
ipcMain.on("rec:cancel", () => dl && dl.cancel());
ipcMain.on("rec:car", (e, car) => dl && dl.setCar(car));
ipcMain.handle("rec:open", async (e, dir) => {
  const d = dir || recDir();
  fs.mkdirSync(d, { recursive: true });
  return shell.openPath(d);
});

app.whenReady().then(() => {
  dl = createDownloader({ baseDir: recDir(), onState: (st) => toUi("rec:state", st) });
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
