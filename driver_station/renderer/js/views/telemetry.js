// Sag panel: hiz, direksiyon, serit, engel, tespitler, joystick.
import { addEvent } from "../store.js";

const $ = (id) => document.getElementById(id);

// Karar motorunun her tespite ne yaptigi (/autotrack/det_notes, 24 Kasim)
export const NOTE_TR = { react: "TEPKİ", far: "uzak", low: "düşük güven", ignored: "yok sayıldı", unknown: "kullanılmıyor" };
const NOTE_CLS = { react: "red", far: "", low: "", ignored: "amber", unknown: "" };
const NOTE_LEVEL = { react: "ok", far: "info", low: "info", ignored: "warn", unknown: "info" };
const lastNote = new Map();   // sinif -> { status, seen }

function esc(s) { return String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c])); }

// Durum degisince (ilk goruldu / uzak -> tepki / tepki -> yok sayildi) Olaylar'a bir satir yaz.
// Boylece sonradan "levha goruldu ama neden durmadi" listeden okunur.
function logNoteChanges(notes) {
  const now = Date.now();
  for (const n of notes) {
    const prev = lastNote.get(n.cls);
    if (!prev || prev.status !== n.status) {
      const msg = `${n.cls} %${Math.round(n.score * 100)}: ${n.text}`;
      queueMicrotask(() => addEvent(NOTE_LEVEL[n.status] || "info", msg));
    }
    lastNote.set(n.cls, { status: n.status, seen: now });
  }
  for (const [k, v] of lastNote) if (now - v.seen > 3000) lastNote.delete(k);   // 3 sn gorulmediyse unut
}
const MAX_STEER = 0.34;          // rad (configs/autotrack.yaml pid.max_steering)

const fmt = (v, d = 2, unit = "") => (v == null || Number.isNaN(v) ? "—" : `${v.toFixed(d)}${unit}`);

export function renderTelemetry(st) {
  const on = st.conn.status === "connected";
  const r = on ? st.robot : null;
  const rb = r?.robot || {};

  $("speedCmd").textContent = fmt(rb.speed_cmd, 2, " m/s");
  $("speedOut").textContent = fmt(rb.speed_out, 2, " m/s");
  $("speedOdom").textContent = fmt(rb.odom_speed, 2, " m/s");
  const j = r?.joy || {};
  // RB otonom izni: basili tutulmazsa OpenZeka'nin oncelik secicisi /drive'i araca gecirmez (hardware.md)
  const rbWarn = on && j.rb === false && r?.control?.enabled && r?.control?.mode === "auto";
  $("joyState").innerHTML = `<b class="${j.lb ? "on" : ""}">LB</b>` +
    `<b class="${j.rb ? "on" : rbWarn ? "warn" : ""}" title="Otonom sürüşte basılı tutulmalı">RB</b>` +
    `<b class="${j.start ? "on" : ""}">START</b>`;
  $("rbHint").hidden = !rbWarn;

  // Direksiyon: artı = SOLA (Esma'nin sozlesmesi). Gostergede sol solda.
  const s = rb.speed_cmd ? rb.steering_cmd : (rb.steering_cmd ?? null);
  const frac = s == null ? 0 : Math.max(-1, Math.min(1, s / MAX_STEER));
  $("steerNeedle").style.transform = `rotate(${-frac * 80}deg)`;
  const arcLen = 251;              // yarim cember uzunlugu (r=80)
  const arc = $("steerArc");
  const seg = Math.abs(frac) * arcLen / 2;
  arc.style.strokeDasharray = `${seg} 999`;
  arc.style.strokeDashoffset = frac > 0 ? `${-(arcLen / 2 - seg)}` : `${-arcLen / 2}`;
  $("steerVal").textContent = s == null ? "—" :
    `${Math.abs(s * 180 / Math.PI).toFixed(1)}° ${s > 0.005 ? "sol" : s < -0.005 ? "sağ" : ""}`;

  const lane = r?.lane || {};
  $("laneLat").textContent = lane.lateral == null ? "—" :
    `${(lane.lateral * 100).toFixed(1)} cm`;
  $("laneHead").textContent = lane.heading == null ? "—" :
    `${(lane.heading * 180 / Math.PI).toFixed(1)}°`;
  $("laneLines").textContent = lane.lines == null ? "—" : String(lane.lines);

  const ob = r?.obstacle || {};
  const d = ob.distance;
  const box = $("obstVal").closest(".obst");
  if (d == null || !on) {
    $("obstVal").textContent = "—";
    $("obstFill").style.width = "0";
    box.dataset.z = "";
  } else {
    $("obstVal").textContent = d >= 9.9 ? "boş" : d.toFixed(2);
    $("obstFill").style.width = `${Math.min(1, d / 2) * 100}%`;
    box.dataset.z = d < 0.5 ? "stop" : d < 1.0 ? "slow" : "";
  }

  const notes = r?.det_notes || [];
  if (notes.length) {
    logNoteChanges(notes);
    $("detChips").innerHTML = notes.map((n) =>
      `<div class="det-note ${NOTE_CLS[n.status] || ""}"><b>${esc(n.cls)} %${Math.round(n.score * 100)}` +
      `${n.need_h ? ` · ${n.h}/${n.need_h} px` : ""}</b><span>${NOTE_TR[n.status] || n.status}: ${esc(n.text)}</span></div>`
    ).join("");
    return;
  }
  const dets = r?.detections || [];
  $("detChips").innerHTML = dets.length
    ? dets.map((x) => {
        const c = /red|stop/.test(x.cls) ? "red" : /green/.test(x.cls) ? "green"
                : /yellow|pedestrian|crossing/.test(x.cls) ? "amber" : "";
        return `<span class="chip ${c}">${x.cls} ${(x.score * 100).toFixed(0)}%</span>`;
      }).join("")
    : `<span class="muted">${on ? "tespit yok" : "—"}</span>`;
}
