// Ust bar: baglanti, robot kodu ve kanal gostergeleri, ping, saat.
import { store } from "../store.js";

const CHANNELS = [
  // [anahtar, ad, birincil mi, kanal yoksa ne kadar ciddi]
  ["comms", "Bağlantı", true],
  ["code", "Robot Kodu", true],
  ["joy", "Joystick", true],
  ["camera", "Kamera"],
  ["lidar", "LiDAR"],
  ["lane", "Şerit"],
  ["obstacle", "Engel"],
  ["detections", "Tanıyıcı"],
];

const els = {};

export function mountStatus() {
  const box = document.getElementById("indicators");
  for (const [key, name, primary] of CHANNELS) {
    const d = document.createElement("div");
    d.className = "ind" + (primary ? " primary" : "");
    d.innerHTML = `<span class="ind-dot"></span><span class="ind-name">${name}</span><span class="ind-val"></span>`;
    box.appendChild(d);
    els[key] = { root: d, val: d.querySelector(".ind-val") };
  }
  setInterval(() => {
    document.getElementById("clock").textContent =
      new Date().toLocaleTimeString("tr-TR", { hour12: false });
  }, 500);
}

function set(key, s, text = "") {
  const e = els[key];
  e.root.dataset.s = s;
  e.val.textContent = text;
}

export function renderStatus(st) {
  const connected = st.conn.status === "connected";
  const ch = st.robot?.channels || {};
  set("comms", connected ? "ok" : (st.conn.status === "connecting" ? "warn" : "fail"),
      connected ? "" : (st.conn.status === "connecting" ? "aranıyor" : "yok"));
  if (!connected) {
    for (const [key] of CHANNELS.slice(1)) set(key, "off", "");
  } else {
    const alive = st.robot?.robot?.alive;
    set("code", alive ? "ok" : "fail", alive ? "" : "No Robot Code");
    for (const [key] of CHANNELS.slice(2)) {
      const c = ch[key];
      if (!c) { set(key, "off", ""); continue; }
      set(key, c.alive ? "ok" : (key === "joy" || key === "camera" ? "fail" : "warn"),
          c.alive ? `${c.hz.toFixed(0)} Hz` : "yok");
    }
  }
  const rtt = st.conn.rtt;
  document.getElementById("ping").textContent = connected && rtt != null ? `${rtt.toFixed(0)} ms` : "—";
}
