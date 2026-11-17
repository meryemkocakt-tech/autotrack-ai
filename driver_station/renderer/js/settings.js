// Ayarlar tarayicinin localStorage'inda saklanir (her bilgisayarda kendi ayari).
const KEY = "autotrack-ds-settings";
const DEFAULTS = {
  host: "192.168.137.48",   // Jetson, Ethernet + Windows ICS (docs/hardware.md)
  port: 5805,
  sound: true,
  overlay: true,
};

export function loadSettings() {
  let s = {};
  try { s = JSON.parse(localStorage.getItem(KEY) || "{}"); } catch { s = {}; }
  // Arayuz kopru tarafindan sunuluyorsa (tarayicidan acildiysa) o adresi kullan
  if (!s.host && location.protocol.startsWith("http")) {
    s.host = location.hostname;
    s.port = Number(location.port) || DEFAULTS.port;
  }
  return { ...DEFAULTS, ...s };
}

export function saveSettings(s) {
  try { localStorage.setItem(KEY, JSON.stringify(s)); } catch { /* gizli modda olabilir */ }
}

export const baseUrl = (s) => `http://${s.host}:${s.port}`;
