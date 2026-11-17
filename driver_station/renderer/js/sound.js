// Kisa uyari sesleri (dosya gerektirmez). Sahada gozun kamerada oldugu anlar icin.
let ctx = null;
let enabled = true;

export function setSound(on) { enabled = on; }

function beep(freq, ms, when = 0, type = "square", gain = 0.06) {
  if (!enabled) return;
  try {
    ctx = ctx || new AudioContext();
    const t = ctx.currentTime + when;
    const o = ctx.createOscillator();
    const g = ctx.createGain();
    o.type = type;
    o.frequency.value = freq;
    g.gain.setValueAtTime(gain, t);
    g.gain.exponentialRampToValueAtTime(0.0001, t + ms / 1000);
    o.connect(g).connect(ctx.destination);
    o.start(t);
    o.stop(t + ms / 1000);
  } catch { /* ses yoksa sessiz devam */ }
}

export const sounds = {
  enable: () => { beep(660, 90); beep(990, 140, 0.1); },
  disable: () => { beep(440, 220, 0, "sawtooth", 0.05); },
  lost: () => { beep(880, 160); beep(660, 160, 0.2); beep(440, 260, 0.4); },
  battery: () => { beep(1200, 80); beep(1200, 80, 0.16); },
  connect: () => { beep(520, 60, 0, "sine", 0.08); beep(780, 90, 0.07, "sine", 0.08); },
};
