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
import { mountConnect, renderConnect } from "./views/connect.js";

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

async function toggleRecord() {
  const rec = store.robot?.recording;
  const r = rec?.active ? await record("stop") : await record("start", $("recName").value.trim());
  flash(r.message || "");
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
  settings = { ...settings, host, port, sound: $("setSound").checked, overlay: $("setOverlay").checked };
  saveSettings(settings);
  $("settingsModal").hidden = true;
  applySettings(changed);
}

// ---------------------------------------------------------------- kayit paneli
function renderRecord(st) {
  const rec = st.conn.status === "connected" ? st.robot?.recording : null;
  const btn = $("recBtn");
  btn.disabled = st.conn.status !== "connected";
  btn.classList.toggle("on", !!rec?.active);
  $("recLabel").textContent = rec?.active ? "Durdur" : "Başlat";
  $("recName").disabled = !!rec?.active;
  if (rec?.active) {
    const t = rec.for || 0;
    $("recStatus").textContent = `● ${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, "0")}`;
  } else {
    $("recStatus").textContent = "";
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
