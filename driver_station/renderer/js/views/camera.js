// Orta panel: canli kamera (MJPEG), uzerinde mod rozeti, sebepler, tespit kutulari, serit cetveli.
import { store } from "../store.js";
import { url } from "../connection.js";
import { NOTE_TR } from "./telemetry.js";

const $ = (id) => document.getElementById(id);
let streamOn = false;
let retryTimer = null;
let overlayOn = true;

const STATE_TR = {
  DRIVE: "SÜRÜŞ", SLOW_DOWN: "YAVAŞLA", STOP: "DUR", MANUAL_OVERRIDE: "MANUEL",
  AVOID_OBSTACLE: "KAÇIŞ", TURN: "DÖNÜŞ", PARK: "PARK", ROAD_WORK: "YOL ÇALIŞMASI",
};

export function setOverlay(on) { overlayOn = on; }

export function mountCamera() {
  new ResizeObserver(() => drawOverlay(store)).observe($("camera"));
}

// Kamera akisi (MJPEG) elle okunup canvas'a cizilir (25 Kasim). Eskiden <img src=stream.mjpg>
// idi: Chromium bu uzun akislarda cozdugu kareleri her zaman serbest birakmiyor, uygulama
// 25 dk - 1 saat sonra siyah ekrana dustu. Simdi her kare createImageBitmap ile cozuluyor,
// cizilip hemen close() ile birakiliyor; cizim surerken gelen kareler atlaniyor (birikme yok).
let streamCtrl = null;
let pending = null;         // cizilmeyi bekleyen en son kare (eskiler atlanir)
let drawing = false;

function startStream() {
  stopStream(true);
  streamOn = true;
  const ctrl = new AbortController();
  streamCtrl = ctrl;
  readStream(ctrl).finally(() => {
    if (streamCtrl !== ctrl) return;                   // yerine yenisi acildi
    // streamOn true kalir: renderCamera beklemeden tekrar acmaya calismasin, 1,5 sn sonra denenir
    if (store.conn.status === "connected") {
      showEmpty("Kamera akışı yok, yeniden deneniyor…");
      clearTimeout(retryTimer);
      retryTimer = setTimeout(() => { if (store.conn.status === "connected") startStream(); else streamOn = false; }, 1500);
    } else {
      streamOn = false;
    }
  });
}

async function readStream(ctrl) {
  let buf = new Uint8Array(0);
  try {
    const res = await fetch(url("/stream.mjpg") + "?t=" + Date.now(), { signal: ctrl.signal, cache: "no-store" });
    const rd = res.body.getReader();
    for (;;) {
      const { value, done } = await rd.read();
      if (done || ctrl.signal.aborted) return;
      const next = new Uint8Array(buf.length + value.length);
      next.set(buf); next.set(value, buf.length); buf = next;
      // JPEG: FF D8 ile baslar, FF D9 ile biter (veri icinde FF D9 olamaz)
      for (;;) {
        const s = find(buf, 0xd8, 0);
        if (s < 0) { buf = new Uint8Array(0); break; }
        const e = find(buf, 0xd9, s + 2);
        if (e < 0) { if (s > 0) buf = buf.slice(s); break; }
        pending = buf.slice(s, e + 2);
        buf = buf.slice(e + 2);
      }
      if (buf.length > 4e6) buf = new Uint8Array(0);   // bozuk akis: sifirla
      if (pending && !drawing) drawFrame();
    }
  } catch { /* baglanti koptu ya da durduruldu */ }
}

function find(b, second, from) {
  for (let i = from; i < b.length - 1; i++) if (b[i] === 0xff && b[i + 1] === second) return i;
  return -1;
}

async function drawFrame() {
  drawing = true;
  try {
    while (pending) {
      const jpeg = pending; pending = null;
      if (document.hidden) continue;                   // pencere gorunmuyorsa cozme
      let bmp;
      try { bmp = await createImageBitmap(new Blob([jpeg], { type: "image/jpeg" })); }
      catch { continue; }                              // bozuk kare: atla
      const cv = $("camImg");
      if (cv.width !== bmp.width || cv.height !== bmp.height) { cv.width = bmp.width; cv.height = bmp.height; }
      cv.getContext("2d").drawImage(bmp, 0, 0);
      bmp.close();                                     // bellegi hemen birak
      // Ilk karede "Kamera bekleniyor" yazisini kaldir. Eskiden sadece canvas gizliyse
      // kaldiriliyordu; canvas baslangicta gizli olmadigi icin yazi goruntunun ustunde kaliyordu (26 Kasim).
      if (cv.hidden || !$("camEmpty").hidden) { cv.hidden = false; $("camEmpty").hidden = true; }
    }
  } finally {
    drawing = false;
  }
}

function showEmpty(text) {
  $("camImg").hidden = true;
  $("camEmpty").hidden = false;
  $("camEmptyText").textContent = text;
}

export function stopStream(quiet = false) {
  clearTimeout(retryTimer);
  if (streamCtrl) { const c = streamCtrl; streamCtrl = null; c.abort(); }
  pending = null;
  streamOn = false;
  if (!quiet) showEmpty("Kamera bekleniyor");
}

export function renderCamera(st) {
  const connected = st.conn.status === "connected";
  if (connected && !streamOn) startStream();
  if (!connected && streamOn) stopStream();

  const r = st.robot;
  const state = connected ? r?.robot?.state : null;
  const badge = $("camBadge");
  badge.dataset.s = state || "";
  badge.textContent = state ? (STATE_TR[state] || state) : "—";

  const cam = r?.channels?.camera;
  $("camMeta").textContent = connected && cam
    ? `${cam.alive ? cam.hz.toFixed(0) : 0} Hz · ${r.camera.width || "—"}×${r.camera.height || "—"}`
    : "— Hz";

  const reasons = connected ? (r?.robot?.reasons || []) : [];
  $("camReasons").innerHTML = reasons.slice(0, 4).map((x) => `<span>${escapeHtml(x)}</span>`).join("");

  // Serit cetveli: x artı = serit ortasi aracin SAGINDA (interfaces.md)
  const lat = connected ? r?.lane?.lateral : null;
  const ruler = $("laneRuler");
  ruler.dataset.off = String(lat == null || !(r?.lane?.lines > 0));
  if (lat != null) {
    const pct = 50 + Math.max(-1, Math.min(1, lat / 0.3)) * 50;
    $("laneMarker").style.left = `${pct}%`;
  }

  const banner = $("banner");
  if (!connected) {
    banner.innerHTML = `BAĞLANTI YOK<small>${st.conn.status === "connecting" ? "Araç aranıyor… " : ""}`
      + "Kablo, IP adresi ve Jetson'daki köprü düğümünü kontrol edin</small>";
    banner.classList.add("show");
  } else if (connected && !r?.robot?.alive) {
    banner.innerHTML = "ROBOT KODU ÇALIŞMIYOR<small>Jetson'da start_autotrack.sh açık mı?</small>";
    banner.classList.add("show");
  } else {
    banner.classList.remove("show");
  }
  drawOverlay(st);
}

// Taniyicinin kutulari: koordinatlar kameranin kendi cozunurlugunde (896×512)
function drawOverlay(st) {
  const cv = $("camOverlay");
  const box = $("camera").getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(box.width * dpr)) {
    cv.width = Math.round(box.width * dpr);
    cv.height = Math.round(box.height * dpr);
  }
  const g = cv.getContext("2d");
  g.clearRect(0, 0, cv.width, cv.height);
  const r = st.robot;
  if (!overlayOn || st.conn.status !== "connected" || !r?.detections?.length) return;
  const sw = r.camera.src_width || r.camera.width, sh = r.camera.src_height || r.camera.height;
  if (!sw || !sh) return;
  // object-fit: contain hesabi
  const scale = Math.min(box.width / sw, box.height / sh);
  const ox = (box.width - sw * scale) / 2, oy = (box.height - sh * scale) / 2;
  g.save();
  g.scale(dpr, dpr);
  g.font = "600 12px ui-monospace, Menlo, Consolas, monospace";
  for (const d of r.detections) {
    const x = ox + (d.cx - d.w / 2) * scale, y = oy + (d.cy - d.h / 2) * scale;
    const w = d.w * scale, h = d.h * scale;
    const color = /red|stop/.test(d.cls) ? "#ff5a4f" : /green/.test(d.cls) ? "#22c55e"
                : /yellow|pedestrian/.test(d.cls) ? "#f5a524" : "#3b9eff";
    g.strokeStyle = color; g.lineWidth = 2; g.strokeRect(x, y, w, h);
    // Karar motorunun bu tespite ne yaptigi: ayni sinif, yakin konum
    const n = (r.det_notes || []).find((x) => x.cls === d.cls && Math.abs(x.cx - d.cx) < 40);
    const label = `${d.cls} ${(d.score * 100).toFixed(0)}% · ${Math.round(d.h)}` +
      (n?.need_h ? `/${n.need_h}px` : "px") + (n ? ` · ${NOTE_TR[n.status] || n.status}` : "");
    const tw = g.measureText(label).width + 10;
    g.fillStyle = color; g.fillRect(x, y - 18, tw, 18);
    g.fillStyle = "#000"; g.fillText(label, x + 5, y - 5);
  }
  g.restore();
}

function escapeHtml(s) {
  return String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
}
