// Alt panel: pist gunu on kontrol listesi (kopru /api/health).
import { store } from "../store.js";
import { health } from "../connection.js";

const $ = (id) => document.getElementById(id);
const ICON = { ok: "✓", warn: "!", fail: "✕" };
let visible = false;
let timer = null;

export function setHealthVisible(on) {
  visible = on;
  clearInterval(timer);
  if (on) { refresh(); timer = setInterval(refresh, 2000); }
}

async function refresh() {
  const box = $("health");
  if (store.conn.status !== "connected") {
    box.innerHTML = `<div class="hc" data-s="fail"><span class="hc-ico">✕</span><span class="hc-name">Bağlantı yok</span><span class="hc-detail">Önce araca bağlanın.</span></div>`;
    return;
  }
  const checks = await health();
  if (!visible || !checks) return;
  box.innerHTML = "";
  for (const c of checks) {
    const d = document.createElement("div");
    d.className = "hc";
    d.dataset.s = c.status;
    d.innerHTML = `<span class="hc-ico">${ICON[c.status] || "?"}</span><span class="hc-name"></span><span class="hc-detail"></span>`;
    d.querySelector(".hc-name").textContent = c.name;
    d.querySelector(".hc-detail").textContent = c.detail;
    box.appendChild(d);
  }
}
