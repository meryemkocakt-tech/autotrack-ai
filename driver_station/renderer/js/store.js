// Uygulamanin tek durum kaynagi. Gorunumler subscribe() ile dinler, sadece okur.
// Durumu degistiren tek yer: connection.js (aractan gelen) ve app.js (kullanici).

const listeners = new Set();

export const store = {
  conn: {
    status: "disconnected",   // "disconnected" | "connecting" | "connected"
    rtt: null,                // heartbeat gidip donme suresi (ms)
    lastData: 0,              // son durum mesajinin geldigi an (performance.now)
    since: null,              // baglanti ne zamandan beri var
  },
  robot: null,                // kopruden gelen son durum (ds_bridge_core.Hub.status)
  events: [],                 // olay kaydi (kopru + yerel)
  ui: {
    message: "",              // kontrol paneli altindaki kisa uyari
    pendingMode: null,
    download: null,           // kayit indirme durumu (downloads.js)
  },
};

export function subscribe(fn) {
  listeners.add(fn);
  return () => listeners.delete(fn);
}

let scheduled = false;
export function notify() {
  // Ayni karede gelen birden fazla degisikligi tek cizime topla
  if (scheduled) return;
  scheduled = true;
  requestAnimationFrame(() => {
    scheduled = false;
    for (const fn of listeners) {
      try { fn(store); } catch (e) { console.error(e); }
    }
  });
}

const seenEventIds = new Set();
export function addEvent(level, text, wall = Date.now() / 1000, id = null) {
  if (id !== null) {
    if (seenEventIds.has(id)) return;
    seenEventIds.add(id);
  }
  store.events.push({ wall, level, text });
  if (store.events.length > 500) store.events.splice(0, store.events.length - 500);
  notify();
}

export function clearEvents() {
  store.events.length = 0;
  notify();
}

// Kisa kolayliklar
export const isConnected = () => store.conn.status === "connected";
export const control = () => store.robot?.control ?? null;
export const isEnabled = () => isConnected() && !!control()?.enabled;
