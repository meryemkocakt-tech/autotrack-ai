// Alt panel: olay kaydi (aracin mod degisimleri + baglanti + uyarilar).
import { store, clearEvents } from "../store.js";

const $ = (id) => document.getElementById(id);
const LEVEL_TR = { ok: "OK", info: "BİLGİ", warn: "UYARI", error: "HATA", state: "MOD" };
let drawn = 0;

export function mountLog() {
  $("logClear").addEventListener("click", () => { clearEvents(); $("log").innerHTML = ""; drawn = 0; });
  $("logSave").addEventListener("click", saveLog);
}

export function renderLog() {
  const box = $("log");
  const ev = store.events;
  if (ev.length < drawn) { box.innerHTML = ""; drawn = 0; }
  if (ev.length === drawn) return;
  const stick = box.parentElement.scrollTop + box.parentElement.clientHeight >= box.parentElement.scrollHeight - 20;
  const frag = document.createDocumentFragment();
  for (const e of ev.slice(drawn)) {
    const row = document.createElement("div");
    row.className = "log-row";
    row.dataset.l = e.level;
    row.innerHTML = `<span class="log-t">${time(e.wall)}</span><span class="log-l">${LEVEL_TR[e.level] || e.level}</span><span class="log-m"></span>`;
    row.querySelector(".log-m").textContent = e.text;
    frag.appendChild(row);
  }
  box.appendChild(frag);
  while (box.children.length > 500) box.firstChild.remove();
  drawn = ev.length;
  if (stick) box.parentElement.scrollTop = box.parentElement.scrollHeight;
}

const time = (wall) => new Date(wall * 1000).toLocaleTimeString("tr-TR", { hour12: false });

function saveLog() {
  const lines = store.events.map((e) => `${time(e.wall)}\t${LEVEL_TR[e.level] || e.level}\t${e.text}`);
  const blob = new Blob([lines.join("\n") + "\n"], { type: "text/plain" });
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = `autotrack_olaylar_${new Date().toISOString().slice(0, 16).replace(/[:T]/g, "-")}.txt`;
  a.click();
  URL.revokeObjectURL(a.href);
}
