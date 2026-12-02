// Jetson'daki kopruyle (src/bridge/ds_bridge_node.py) konusan katman.
//   - /api/events  : Server-Sent Events, saniyede 10 durum mesaji
//   - /api/heartbeat: saniyede 10 kez "buradayim"; kesilirse kopru araci Disable eder
//   - /api/command : enable / disable / mode
// POST govdeleri "text/plain" gider: tarayici her istekte ekstra CORS sorusu (OPTIONS) sormasin.
import { store, notify, addEvent } from "./store.js";
import { baseUrl } from "./settings.js";
import { sounds } from "./sound.js";

const HEARTBEAT_MS = 100;
// Masaustu uygulamasinda sinyal ana surecten gider (driver_station/heartbeat.js); burada sadece
// "arayuz canli" denir. Tarayicidan acilinca eskisi gibi buradan gider.
const nativeHb = window.ds?.hb || null;
if (nativeHb) {
  nativeHb.onRtt((ms) => { store.conn.rtt = ms; });
  // Kopma olursa sebebi gorunsun: uygulama canliyken sinyal Jetson'a gecikerek ulastiysa sebep Wi-Fi
  nativeHb.onSlow((ms, fails) => addEvent(ms >= 1000 ? "error" : "warn",
    `Wi-Fi gecikmesi: sinyal ${(ms / 1000).toFixed(1)} sn Jetson'a ulaşamadı` + (fails ? ` (${fails} deneme başarısız)` : "")
    + (ms >= 1000 ? ". Araç bu yüzden durdu." : "")));
}
const STALE_MS = 1000;         // bu kadar veri gelmezse baglanti yok say

let settings = null;
let es = null;
let hbTimer = null;
let watchTimer = null;
let hbFails = 0;

export function connect(s) {
  disconnect();
  settings = s;
  setStatus("connecting");
  openEvents();
  if (nativeHb) {
    nativeHb.target(s.host, s.port);
    nativeHb.alive();
    hbTimer = setInterval(() => nativeHb.alive(), 200);
  } else {
    hbTimer = setInterval(heartbeat, HEARTBEAT_MS);
  }
  watchTimer = setInterval(checkStale, 250);
}

export function disconnect() {
  if (es) { es.close(); es = null; }
  clearInterval(hbTimer);
  clearInterval(watchTimer);
  if (nativeHb) nativeHb.target(null);
  setStatus("disconnected", true);
}

export const url = (path) => baseUrl(settings) + path;

function openEvents() {
  es = new EventSource(url("/api/events"));
  es.onmessage = (ev) => {
    let data;
    try { data = JSON.parse(ev.data); } catch { return; }
    store.robot = { ...store.robot, ...data, recording: data.recording ?? store.robot?.recording };
    store.conn.lastData = performance.now();
    // Olay saatleri Jetson'un saatiyle geliyor; Jetson'da saat pili yok, saat kayabiliyor ve
    // olaylar laptopun kendi olaylarıyla karışık sırada görünüyordu (26 Kasım). Laptop saatine çevrilir.
    const skew = data.server_time ? Date.now() / 1000 - data.server_time : 0;
    for (const e of data.events || []) addEvent(e.level, e.text, e.wall + skew, `${data.boot || ""}:${e.id}`);
    if (store.conn.status !== "connected") setStatus("connected");
    notify();
  };
  es.onerror = () => {
    // EventSource kendisi yeniden dener; biz sadece durumu gosteriyoruz
    if (store.conn.status === "connected" && performance.now() - store.conn.lastData > STALE_MS) {
      setStatus("connecting");
    }
  };
}

function checkStale() {
  const age = performance.now() - store.conn.lastData;
  if (store.conn.status === "connected" && age > STALE_MS) setStatus("connecting");
  // EventSource bazen sessizce takilir: 3 sn veri yoksa yeniden ac
  if (es && age > 3000 && es.readyState !== EventSource.CONNECTING) {
    es.close();
    openEvents();
  }
}

async function heartbeat() {
  const t0 = performance.now();
  const ctrl = new AbortController();
  const to = setTimeout(() => ctrl.abort(), 400);
  try {
    const r = await fetch(url("/api/heartbeat"), { method: "POST", body: "{}", signal: ctrl.signal,
      headers: { "Content-Type": "text/plain" } });
    if (r.ok) {
      const rtt = performance.now() - t0;
      store.conn.rtt = store.conn.rtt == null ? rtt : store.conn.rtt * 0.8 + rtt * 0.2;
      hbFails = 0;
    }
  } catch {
    hbFails += 1;
    if (hbFails === 5) store.conn.rtt = null;
  } finally {
    clearTimeout(to);
  }
}

function setStatus(status, silent = false) {
  const prev = store.conn.status;
  if (prev === status) return;
  const wasEnabled = !!store.robot?.control?.enabled;
  store.conn.status = status;
  if (status === "connected") {
    store.conn.since = Date.now();
    addEvent("ok", `Araca bağlandı (${settings.host}:${settings.port})`);
    sounds.connect();
  } else if (prev === "connected" && !silent) {
    addEvent("error", wasEnabled ? "BAĞLANTI KOPTU: araç kendini Disable eder (1 sn içinde)"
                                 : "Bağlantı koptu");
    if (wasEnabled) sounds.lost();
    store.conn.since = null;
  }
  notify();
}

export async function command(cmd, extra = {}) {
  try {
    const r = await fetch(url("/api/command"), {
      method: "POST", headers: { "Content-Type": "text/plain" },
      body: JSON.stringify({ cmd, ...extra }),
    });
    const body = await r.json();
    if (body.control && store.robot) { store.robot.control = body.control; notify(); }
    return body;
  } catch (e) {
    return { ok: false, message: "Araca ulaşılamadı" };
  }
}

export async function record(action, name) {
  try {
    const r = await fetch(url("/api/record"), {
      method: "POST", headers: { "Content-Type": "text/plain" },
      body: JSON.stringify({ action, name }),
    });
    return await r.json();
  } catch {
    return { ok: false, message: "Araca ulaşılamadı" };
  }
}

export async function health() {
  try {
    const r = await fetch(url("/api/health"));
    return (await r.json()).checks;
  } catch {
    return null;
  }
}

// Pencere kapanirken son bir Disable gonder (kopru zaten 0,5 sn sonra kendisi de yapar)
export function disableOnExit() {
  try {
    navigator.sendBeacon(url("/api/command"), JSON.stringify({ cmd: "disable" }));
  } catch { /* yok say */ }
}
