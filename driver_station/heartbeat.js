// AutoTrack Driver Station - "buradayim" sinyali (Electron ana sureci)
// Sorumlu: Meryem Nur Kocak (WP7)
//
// Neden ana surecte (25 Kasim): Sinyal eskiden arayuzden (renderer) gidiyordu. Arayuz kamera
// akisi ve durum akisiyla ayni baglanti havuzunu paylasiyor; hotspot'ta gecikme olunca sinyaller
// siraya girip 0,5 sn'yi asiyordu ve arac kendini Disable ediyordu. Ana surec kendi baglantisini
// kullanir, kamerayla yarismaz, ekran takilsa da aksamaz.
//
// Guvenlik ayni: Arayuz her 200 ms'de "canliyim" der. Arayuz 1 sn ses vermezse (dondu ya da
// coktu) ana surec sinyali keser, Jetson araci Disable eder.
const http = require("http");

const PERIOD_MS = 100;        // saniyede 10 sinyal
const REQ_TIMEOUT_MS = 800;   // tek istek en fazla bu kadar bekler
const UI_ALIVE_MS = 1000;     // arayuz bu kadar ses vermezse sinyal kesilir

const SLOW_MS = 600;          // iki basarili sinyal arasi bundan uzunsa "Wi-Fi gecikti" diye bildir

function createHeartbeat({ onRtt = () => {}, onSlow = () => {} } = {}) {
  const agent = new http.Agent({ keepAlive: true, maxSockets: 2 });
  let target = null;          // { host, port }
  let uiAliveAt = 0;
  let inflight = false;
  let rtt = null;
  let fails = 0;
  let lastOk = 0;             // son basarili sinyalin zamani

  function tick() {
    if (!target || inflight) return;                       // istekler ust uste yigilmasin
    if (Date.now() - uiAliveAt > UI_ALIVE_MS) return;      // arayuz donduysa sinyal yok
    inflight = true;
    const t0 = process.hrtime.bigint();
    const req = http.request({
      host: target.host, port: target.port, path: "/api/heartbeat", method: "POST", agent,
      headers: { "Content-Type": "text/plain", "Content-Length": 2 }, timeout: REQ_TIMEOUT_MS,
    }, (res) => {
      res.resume();
      res.on("end", () => {
        inflight = false;
        if (res.statusCode === 200) {
          const now = Date.now();
          // Arayuz canliyken iki basarili sinyal arasi uzadiysa sebep ag (Wi-Fi/hotspot).
          // Kopma olursa uygulamanin mi aginmi sucu oldugu Olaylar'dan okunur.
          if (lastOk && now - lastOk > SLOW_MS && now - uiAliveAt < UI_ALIVE_MS) onSlow(now - lastOk, fails);
          lastOk = now;
          const ms = Number(process.hrtime.bigint() - t0) / 1e6;
          rtt = rtt == null ? ms : rtt * 0.8 + ms * 0.2;
          fails = 0;
          onRtt(rtt);
        }
      });
    });
    const fail = () => {
      inflight = false;
      fails += 1;
      if (fails === 5) { rtt = null; onRtt(null); }
    };
    req.on("timeout", () => req.destroy());
    req.on("error", fail);
    req.end("{}");
  }

  const timer = setInterval(tick, PERIOD_MS);
  return {
    setTarget(t) { target = t && t.host ? { host: t.host, port: Number(t.port) || 5805 } : null;
                   rtt = null; fails = 0; lastOk = 0; },
    uiAlive() { uiAliveAt = Date.now(); },
    stop() { clearInterval(timer); agent.destroy(); },
  };
}

module.exports = { createHeartbeat, UI_ALIVE_MS };
