// Surus aküsü (3S) gostergesi: voltaj, yuzde, hucre basi, son 2 dakikanin cizgisi.
import { addEvent } from "../store.js";
import { sounds } from "../sound.js";

const $ = (id) => document.getElementById(id);
const history = [];
let lastLevel = null;

export function renderBattery(st) {
  const b = st.conn.status === "connected" ? st.robot?.battery : null;
  const panel = $("batteryPanel");
  if (!b) {
    panel.dataset.level = "none";
    $("batVolt").textContent = "—";
    $("batPct").textContent = "—";
    $("batFill").style.width = "0";
    $("batCell").textContent = "— V/hücre";
    $("batNote").textContent = st.conn.status === "connected" ? "VESC verisi yok" : "bağlantı yok";
    return;
  }
  panel.dataset.level = b.level;
  $("batCells").textContent = `${b.cells}S`;
  $("batVolt").textContent = b.voltage.toFixed(2);
  $("batPct").textContent = `%${b.percent}`;
  $("batFill").style.width = `${b.percent}%`;
  $("batCell").textContent = `${b.per_cell.toFixed(2)} V/hücre`;
  $("batNote").textContent = { ok: "iyi", warn: "azalıyor: şarja hazırlan",
                               critical: "KRİTİK: sürüşü bitir" }[b.level];

  if (b.level !== lastLevel) {
    if (b.level === "warn" && lastLevel === "ok") addEvent("warn", `Akü azalıyor: ${b.voltage.toFixed(2)} V`);
    if (b.level === "critical") { addEvent("error", `Akü kritik: ${b.voltage.toFixed(2)} V. 3,5 V/hücrenin altına inme!`); sounds.battery(); }
    lastLevel = b.level;
  }

  const now = Date.now();
  if (!history.length || now - history[history.length - 1].t > 1000) {
    history.push({ t: now, v: b.voltage });
    while (history.length && now - history[0].t > 120000) history.shift();
    drawSpark();
  }
}

function drawSpark() {
  const svg = $("batSpark");
  if (history.length < 2) { svg.innerHTML = ""; return; }
  const vs = history.map((h) => h.v);
  const lo = Math.min(...vs) - 0.05, hi = Math.max(...vs) + 0.05;
  const t0 = history[0].t, span = Math.max(1, history[history.length - 1].t - t0);
  const pts = history.map((h) =>
    `${((h.t - t0) / span * 200).toFixed(1)},${(36 - (h.v - lo) / (hi - lo) * 34 - 1).toFixed(1)}`).join(" ");
  svg.innerHTML = `<polyline points="${pts}"/>`;
}
