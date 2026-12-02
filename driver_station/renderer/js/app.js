// AutoTrack Driver Station - arayuzun giris noktasi
// Sorumlu: Meryem Nur Kocak (WP7)
//
// Katmanlar:
//   store.js       tek durum kaynagi (gorunumler sadece okur)
//   connection.js  Jetson koprusuyle konusma (SSE, heartbeat, komutlar)
//   views/*.js     ekranin her bolumu, store'dan cizer
//   app.js         kullanici girdileri (butonlar, klavye, ayarlar) -> komutlar
import { store, subscribe, notify, addEvent, isConnected, isEnabled } from "./store.js";
import { loadSettings, saveSettings } from "./settings.js";
import { connect, command, record, disableOnExit } from "./connection.js";
import { sounds, setSound } from "./sound.js";
import { mountStatus, renderStatus } from "./views/status.js";
import { renderControl } from "./views/control.js";
import { renderBattery } from "./views/battery.js";
import { mountCamera, renderCamera, setOverlay } from "./views/camera.js";
import { renderTelemetry } from "./views/telemetry.js";
import { mountLog, renderLog } from "./views/log.js";
import { setHealthVisible } from "./views/health.js";
import { mountConnect, renderConnect, MAC_PERMISSION_MSG } from "./views/connect.js";

const $ = (id) => document.getElementById(id);
let settings = loadSettings();

// ---------------------------------------------------------------- komutlar
function flash(msg) {
  store.ui.message = msg;
  notify();
  clearTimeout(flash.t);
  flash.t = setTimeout(() => { store.ui.message = ""; notify(); }, 3500);
}

async function doEnable() {
  if (!isConnected() || isEnabled()) return;
  const r = await command("enable");
  if (r.ok) sounds.enable();
  else flash(r.message || "Enable reddedildi");
}

async function doDisable() {
  // Disable her zaman gonderilir, durum ne olursa olsun
  const wasEnabled = isEnabled();
  const r = await command("disable");
  if (wasEnabled) sounds.disable();
  if (!r.ok) flash(r.message || "Disable gonderilemedi!");
}

async function doMode(mode) {
  if (isEnabled()) { flash("Mod değiştirmek için önce Disable"); return; }
  const r = await command("mode", { mode });
  if (!r.ok) flash(r.message);
}

// Basla/Durdur cevabi gelene kadar (record.sh birkac sn suruyor) dugme kilitli: iki kez
// basilinca iki kayit ya da iki "durduruldu" olayi cikiyordu (26 Kasim).
let recPending = false;
async function toggleRecord() {
  if (recPending) return;
  recPending = true;
  notify();
  const rec = store.robot?.recording;
  const stopping = !!rec?.active;
  try {
    const r = stopping ? await record("stop") : await record("start", $("recName").value.trim());
    flash(r.message || "");
    // Durdurunca kayitlar bilgisayara insin (arac Enable olursa indirme bekler)
    if (stopping && r.ok) downloadRecords(true);
  } finally {
    recPending = false;
    notify();
  }
}

// ---------------------------------------------------------------- kayitlari indir
const recApi = window.ds?.rec || null;
let lastDlDir = null;
async function downloadRecords(auto = false) {
  if (!recApi) return;
  if (!isConnected() && !auto) { flash("Önce araca bağlanın"); return; }
  addEvent("info", auto ? "Kayıtlar bilgisayara indiriliyor (araç Enable olunca bekler)" : "Kayıtlar indiriliyor");
  const r = await recApi.download(settings.host);
  if (r.dir) lastDlDir = r.dir;
  addEvent(r.ok ? (r.nfiles ? "ok" : "info") : "warn", r.ok && r.nfiles ? `${r.message}: ${r.dir}` : r.message);
}

function renderDownload(st) {
  if (!recApi) return;
  const d = st.ui.download;
  $("dlBtn").hidden = false;
  $("dlBtn").textContent = d?.active ? "Durdur" : "İndir";
  $("dlBtn").disabled = !d?.active && st.conn.status !== "connected";
  $("dlOpen").hidden = false;
  const el = $("dlStatus");
  el.classList.toggle("paused", !!d?.paused);
  if (!d?.active) { el.textContent = ""; return; }
  if (!d.total) { el.textContent = "Jetson'daki kayıtlar listeleniyor…"; return; }
  const pct = Math.floor(d.done / d.total * 100);
  el.textContent = `⤓ %${pct} · ${d.files}/${d.nfiles} dosya · ${(d.done / 1e6).toFixed(0)}/${(d.total / 1e6).toFixed(0)} MB`
    + (d.paused ? ` · bekliyor: ${d.paused}` : "");
}

// ---------------------------------------------------------------- klavye
// FRC'deki gibi: Space ya da Enter = Disable (her zaman), [ ] \ ayni anda = Enable
const held = new Set();
window.addEventListener("keydown", (e) => {
  const typing = e.target.matches("input, textarea");
  // Enter her yerde Disable; Space sadece yazi yazilmiyorsa (kayit adina bosluk yazilabilsin)
  if (e.code === "Enter" || e.code === "NumpadEnter" || (e.code === "Space" && !typing)) {
    e.preventDefault();
    doDisable();
    return;
  }
  if (typing) return;
  held.add(e.code);
  if (held.has("BracketLeft") && held.has("BracketRight") && held.has("Backslash")) {
    held.clear();
    doEnable();
  }
});
window.addEventListener("keyup", (e) => held.delete(e.code));
window.addEventListener("blur", () => held.clear());

// ---------------------------------------------------------------- ayarlar
function openSettings() {
  $("setHost").value = settings.host;
  $("setPort").value = settings.port;
  $("setSound").checked = settings.sound;
  $("setOverlay").checked = settings.overlay;
  $("setPw").value = "";
  if (window.ds?.jetson) {
    $("pwSet").hidden = false;
    window.ds.jetson.hasPassword().then((has) => { $("pwState").textContent = has ? "(kayıtlı)" : "(kayıtlı değil)"; });
  }
  $("settingsModal").hidden = false;
  $("setHost").focus();
}

function applySettings(reconnect) {
  setSound(settings.sound);
  setOverlay(settings.overlay);
  $("targetAddr").textContent = `${settings.host}:${settings.port}`;
  if (reconnect) {
    store.robot = null;
    connect(settings);
  }
  notify();
}

function saveFromModal() {
  const host = $("setHost").value.trim() || settings.host;
  const port = Number($("setPort").value) || 5805;
  const changed = host !== settings.host || port !== settings.port;
  if (changed && isEnabled()) {
    flash("Adres değiştirmeden önce Disable");
    return;
  }
  const pw = $("setPw").value;
  if (pw && window.ds?.jetson) {
    window.ds.jetson.setPassword(pw).then((ok) => addEvent(ok ? "info" : "warn",
      ok ? "Jetson şifresi bu bilgisayara kaydedildi" : "Şifre kaydedilemedi (anahtarlık kullanılamıyor)"));
  }
  settings = { ...settings, host, port, sound: $("setSound").checked, overlay: $("setOverlay").checked };
  saveSettings(settings);
  $("settingsModal").hidden = true;
  applySettings(changed);
}

// ---------------------------------------------------------------- kayit paneli
function renderRecord(st) {
  const rec = st.conn.status === "connected" ? st.robot?.recording : null;
  const btn = $("recBtn");
  btn.disabled = st.conn.status !== "connected" || recPending;
  btn.classList.toggle("on", !!rec?.active);
  $("recLabel").textContent = recPending ? "Bekleyin…" : rec?.active ? "Durdur" : "Başlat";
  $("recName").disabled = !!rec?.active;
  if (rec?.active) {
    const t = rec.for || 0;
    $("recStatus").textContent = `● ${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, "0")}`;
  } else {
    $("recStatus").textContent = "";
  }
}

// Arac Enable iken indirme durur (Wi-Fi sadece surus icin kalsin)
let lastCarEnabled = null;
function carToDownloader() {
  if (!recApi) return;
  const en = isEnabled();
  if (en !== lastCarEnabled) { lastCarEnabled = en; recApi.car(en); }
}

// ---------------------------------------------------------------- adres degistiyse yeniden bul
// Hotspot/Wi-Fi'da Jetson'in adresi degisebiliyor. Eskiden uygulama kayitli eski adrese
// sonsuza kadar "araniyor" diyordu, Araca Baglan'a elle basmak gerekiyordu (26 Kasim).
// Simdi 8 sn baglanti yoksa kopru agda sessizce aranir, bulunursa yeni adres kaydedilir.
// Sadece kopru aranir (SSH yok, hicbir sey baslatilmaz), arac Enable edilmez.
let lostSince = null, finding = false, lastFind = 0;
async function rediscover(st) {
  const api = window.ds?.jetson;
  if (!api || finding) return;
  if (st.conn.status === "connected") { lostSince = null; return; }
  const now = Date.now();
  if (lostSince == null) { lostSince = now; return; }
  if (now - lostSince < 8000 || now - lastFind < 15000) return;
  if (!$("connectModal").hidden) return;              // Araca Baglan zaten calisiyor
  finding = true;
  lastFind = now;
  try {
    const r = await api.find(settings.host, true);
    if (r.bridge && store.conn.status !== "connected") {
      if (r.bridge !== settings.host) {
        addEvent("info", `Araç yeni adreste bulundu: ${r.bridge} (eski: ${settings.host})`);
        settings = { ...settings, host: r.bridge, port: 5805 };
        saveSettings(settings);
        applySettings(true);
      }
    } else if (r.reason === "mac-permission" && !rediscover.warned) {
      rediscover.warned = true;
      addEvent("error", MAC_PERMISSION_MSG);
    }
  } catch { /* bir dahaki sefere */ } finally {
    finding = false;
  }
}

// ---------------------------------------------------------------- baslat
function init() {
  document.documentElement.dataset.platform = window.ds?.platform || "web";

  mountStatus();
  mountCamera();
  mountLog();
  mountConnect({
    settings: () => settings,
    connected: (host) => {
      // Bulunan adresi kaydet ki bir dahaki sefere ilk o denensin
      const changed = host !== settings.host || settings.port !== 5805;
      settings = { ...settings, host, port: 5805 };
      saveSettings(settings);
      applySettings(changed || store.conn.status !== "connected");
    },
  });

  // Arayuz coktuyse ve kendini yeniden yuklediyse sebebini goster (main.js logCrash)
  window.ds?.lastCrash?.().then((c) => {
    if (c) addEvent("error", `Uygulama kendini yeniden yükledi: ${c.what} (${c.at}). Araç Disable oldu, tekrar Enable'a basın.`);
  });

  $("enableBtn").addEventListener("click", doEnable);
  $("disableBtn").addEventListener("click", doDisable);
  for (const b of document.querySelectorAll(".mode-btn")) {
    b.addEventListener("click", () => doMode(b.dataset.mode));
  }
  $("recBtn").addEventListener("click", toggleRecord);
  if (recApi) {
    recApi.onState((d) => { store.ui.download = d; notify(); });
    $("dlBtn").addEventListener("click", () => (store.ui.download?.active ? recApi.cancel() : downloadRecords()));
    $("dlOpen").addEventListener("click", () => recApi.open(lastDlDir));
  }
  window.ds?.version?.().then((v) => { $("appVersion").textContent = `Sürüm ${v}`; });

  $("settingsBtn").addEventListener("click", openSettings);
  $("target").addEventListener("click", openSettings);
  $("settingsClose").addEventListener("click", () => { $("settingsModal").hidden = true; });
  $("settingsSave").addEventListener("click", saveFromModal);
  for (const p of document.querySelectorAll("[data-preset]")) {
    p.addEventListener("click", () => { $("setHost").value = p.dataset.preset; $("setPort").value = 5805; });
  }

  for (const t of document.querySelectorAll(".tab")) {
    t.addEventListener("click", () => {
      document.querySelectorAll(".tab").forEach((x) => x.classList.toggle("active", x === t));
      document.querySelectorAll(".tab-body").forEach((x) =>
        x.classList.toggle("active", x.id === `tab-${t.dataset.tab}`));
      setHealthVisible(t.dataset.tab === "health");
    });
  }

  subscribe((st) => {
    renderStatus(st);
    renderControl(st);
    renderBattery(st);
    renderCamera(st);
    renderTelemetry(st);
    renderRecord(st);
    renderDownload(st);
    carToDownloader(st);
    rediscover(st);
    renderLog(st);
    renderConnect(st);
  });

  window.addEventListener("beforeunload", disableOnExit);
  // Saat ve sayaclar veri gelmese de ilerlesin
  setInterval(notify, 250);

  addEvent("info", `Driver Station açıldı (${window.ds?.isElectron ? "masaüstü" : "tarayıcı"})`);
  applySettings(true);
}

init();
