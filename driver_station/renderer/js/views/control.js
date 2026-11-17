// Sol panel: mod secimi, robot durumu, Enable/Disable.
import { store, isConnected, isEnabled, control } from "../store.js";

const $ = (id) => document.getElementById(id);

const MODE_HINT = {
  auto: "Araç şeridi kendisi takip eder. LB'ye basınca joystick devralır.",
  teleop: "Otonom kapalı. Araç joystick ile sürülür (LB basılı).",
};

export function renderControl(st) {
  const connected = isConnected();
  const ctl = control();
  const enabled = isEnabled();
  const mode = ctl?.mode || "auto";

  document.body.dataset.conn = st.conn.status;
  document.body.dataset.enabled = String(enabled);
  document.body.dataset.mode = mode;

  for (const b of document.querySelectorAll(".mode-btn")) {
    b.classList.toggle("active", b.dataset.mode === mode);
    b.disabled = !connected || enabled;   // FRC gibi: mod sadece Disable'dayken degisir
  }
  $("modeHint").textContent = MODE_HINT[mode];

  let label = "BAĞLANTI YOK";
  if (connected && !st.robot?.robot?.alive) label = "ROBOT KODU YOK";
  else if (connected) label = enabled ? "ENABLED" : "DISABLED";
  $("rsValue").textContent = label;

  const en = $("enableBtn");
  en.disabled = !connected || !st.robot?.robot?.alive || enabled;
  en.classList.toggle("on", enabled);

  const t = enabled ? ctl.enabled_for || 0 : 0;
  const m = Math.floor(t / 60), s = (t % 60).toFixed(1).padStart(4, "0");
  $("enabledTimer").textContent = `${String(m).padStart(2, "0")}:${s}`;
  $("controlMsg").textContent = st.ui.message;
}
