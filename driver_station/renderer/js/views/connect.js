// "Araca Bağlan": tek tıkla Jetson'ı bulur, sistemi açar, arayüzü bağlar.
// Sadece masaüstü uygulamasında var (tarayıcıdan SSH yapılamaz). Asıl iş: driver_station/jetson.js
import { store, addEvent, isConnected, isEnabled } from "../store.js";

const $ = (id) => document.getElementById(id);
const api = window.ds?.jetson;
let busy = false;
let onConnected = () => {};
let getSettings = () => ({});

export const connectAvailable = () => !!api;

function setStep(id, state, text = "") {
  const li = document.querySelector(`#connectSteps li[data-step="${id}"]`);
  if (!li) { if (state === "fail") msg(text); return; }
  li.dataset.s = state;
  li.querySelector(".st-text").textContent = text;
}

function resetSteps() {
  for (const li of document.querySelectorAll("#connectSteps li")) {
    li.dataset.s = "";
    li.querySelector(".st-text").textContent = "";
  }
  msg("");
}

function msg(text, ok = false) {
  const m = $("connectMsg");
  m.textContent = text;
  m.classList.toggle("ok", ok);
}

export function mountConnect({ settings, connected }) {
  getSettings = settings;
  onConnected = connected;
  if (!api) return;
  $("connectBtn").hidden = false;
  $("carCtl").hidden = false;
  api.onStep(({ id, state, text }) => setStep(id, state, text));
  api.onLog((m) => setStep("find", "run", m));

  $("connectBtn").addEventListener("click", open);
  $("connectClose").addEventListener("click", () => { if (!busy) $("connectModal").hidden = true; });
  $("connectGo").addEventListener("click", () => { if ($("pwRow").hidden && !foundHosts) resetSteps(); run(); });
  $("pwInput").addEventListener("keydown", (e) => { if (e.key === "Enter") { e.stopPropagation(); run(); } });

  $("rebootJetson").addEventListener("click", () => carOff("reboot"));
  $("powerOff").addEventListener("click", () => carOff("off"));
  $("forgetPw").addEventListener("click", async () => { await api.forget(); addEvent("info", "Jetson şifresi bu bilgisayardan silindi"); });
}

let foundHosts = null;   // son aramada SSH'ı açık bulunan adresler (şifre beklerken tekrar aranmasın)

async function open() {
  $("connectModal").hidden = false;
  if (busy) return;
  resetSteps();
  $("pwRow").hidden = true;
  foundHosts = null;
  run();                              // tek tık: önce aramaya başla, şifre ancak gerekirse sorulur
}

async function run() {
  if (busy) return;
  const password = $("pwRow").hidden ? null : $("pwInput").value;
  if (!$("pwRow").hidden && !password) { msg("Şifreyi girin"); $("pwInput").focus(); return; }
  busy = true;
  $("connectGo").disabled = true;
  $("connectBtn").classList.add("busy");
  $("connectLabel").textContent = "BAĞLANIYOR…";
  try {
    if (!foundHosts) {
      resetSteps();
      setStep("find", "run", "Aranıyor…");
      const found = await api.find(getSettings().host);
      if (found.bridge) {
        // Her şey zaten açık: SSH'a ve şifreye gerek yok
        setStep("find", "ok", found.bridge);
        for (const s2 of ["ssh", "clock", "bringup", "autotrack"]) setStep(s2, "skip", "gerek yok");
        setStep("bridge", "ok", `${found.bridge}:5805`);
        finish(found.bridge);
        return;
      }
      if (!found.ssh.length) {
        setStep("find", "fail", "Bulunamadı");
        msg("Jetson açık mı ve laptopla aynı Wi-Fi'da mı? Hotspot'ta ise Jetson'ın bağlandığını kontrol edin.");
        return;
      }
      setStep("find", "ok", found.ssh.join(", "));
      foundHosts = found.ssh;
    }
    if (!password && !(await api.hasPassword())) {
      $("pwRow").hidden = false;
      $("pwInput").focus();
      msg("Jetson bulundu. Bir kereliğine şifreyi girip Bağlan'a basın.");
      return;
    }
    for (const s2 of ["ssh", "clock", "bringup", "autotrack", "bridge"]) setStep(s2, "", "");
    msg("");
    const r = await api.prepare({ hosts: foundHosts, password, remember: $("pwRemember").checked });
    if (r.ok) { foundHosts = null; $("pwRow").hidden = true; $("pwInput").value = ""; finish(r.host); return; }
    if (r.reason === "auth" || r.reason === "nopw") {
      $("pwRow").hidden = false;
      $("pwInput").value = "";
      $("pwInput").focus();
      msg("Şifre yanlış ya da kayıtlı değil. Tekrar girin.");
    } else {
      foundHosts = null;
      msg("Bir adım başarısız oldu. Yukarıdaki satıra bakın, sonra tekrar Bağlan'a basın.");
    }
  } catch (e) {
    foundHosts = null;
    msg(String(e.message || e));
  } finally {
    busy = false;
    $("connectGo").disabled = false;
    $("connectBtn").classList.remove("busy");
    renderConnect(store);
  }
}

function finish(host) {
  msg("Hazır. Araç Disable'da bekliyor.", true);
  addEvent("ok", `Araca Bağlan: sistem hazır (${host})`);
  onConnected(host);
  setTimeout(() => { if (!busy) $("connectModal").hidden = true; }, 1200);
}

// AutoTrack'i durdurup yeniden açmak düğümleri birbirinden koparıyor (Esma, 23 Kasım).
// Bu yüzden "durdur" yok: sorun çıkınca Jetson yeniden başlatılır, sonra tekrar Araca Bağlan.
async function carOff(mode) {
  if (!isConnected() && !getSettings().host) return;
  if (isEnabled()) { addEvent("warn", "Önce Disable"); return; }
  const what = mode === "off" ? "Jetson kapatılsın mı? (Önce düğümler durdurulur)"
                              : "Jetson yeniden başlatılsın mı? Yaklaşık 2 dakika sonra tekrar Araca Bağlan'a basın.";
  if (!window.confirm(what)) return;
  const r = await api.shutdown({ host: getSettings().host, mode });
  addEvent(r.ok ? "info" : "error", r.ok ? (mode === "off" ? "Jetson kapatılıyor. Fan durunca 3S ve 4S'i çıkarın."
                                                         : "Jetson yeniden başlıyor. 2 dakika sonra Araca Bağlan.")
                                         : `Yapılamadı: ${r.message}`);
}

export function renderConnect(st) {
  if (!api || busy) return;
  const on = st.conn.status === "connected";
  $("connectBtn").classList.toggle("on", on);
  $("connectLabel").textContent = on ? "BAĞLI" : "ARACA BAĞLAN";
}
