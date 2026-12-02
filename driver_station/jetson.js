// AutoTrack Driver Station - "Araca Bağlan" düğmesinin arka planı (Electron ana süreci)
// Sorumlu: Meryem Nur Kocak (WP7)
//
// Tek tıkla:
//   1. Jetson'ı ağda bulur (Wi-Fi/hotspot'ta IP değişebilir): kayıtlı adres -> ubuntu.local -> ağ taraması
//   2. SSH ile bağlanır (şifre bir kez girilir, işletim sisteminin anahtarlığıyla şifreli saklanır)
//   3. Jetson'ın saatini laptopun saatine eşitler (Jetson'da saat pili yok)
//   4. OpenZeka sistemini açar (kamera, LiDAR, joystick, motor): ros2 launch f1tenth_stack bringup_launch.py
//      (Esma'nın 23 Kasım açılış sırası), sonra /scan ve /sensors/core'dan veri geliyor mu bakar
//   5. AutoTrack düğümlerini ve Driver Station köprüsünü açar: ./scripts/start_autotrack.sh
//   6. Köprü cevap verince arayüz bağlanır
// Zaten açık olan adımları atlar. AutoTrack'i hiçbir zaman yeniden başlatmaz (Esma: stop/start
// düğümleri birbirinden koparıyor; sorun çıkarsa reboot). Aracı hiçbir zaman Enable etmez.
const net = require("net");
const os = require("os");
const dns = require("dns").promises;
const { Client } = require("ssh2");

const BRIDGE_PORT = 5805;
const DEFAULTS = {
  user: "nvidia",
  hostname: "ubuntu.local",            // Jetson'ın adı (nvidia@ubuntu)
  marcDir: "~/marc-ros2-updated",
  repoDir: "~/autotrack-ai",
  depsDir: "~/autotrack_deps",
};

// ---------------------------------------------------------------- ağda arama
// stats: { tried, instantUnreach } - macOS "Yerel Ağ" izni yoksa bağlantı denemesi
// bir milisaniye bile beklemeden EHOSTUNREACH ile reddedilir. Gerçekte olmayan bir adres
// ise birkaç yüz ms sonra zaman aşımına düşer. Fark buradan anlaşılır.
function probe(host, port, ms = 400, stats = null) {
  return new Promise((resolve) => {
    const t0 = Date.now();
    const s = net.connect({ host, port });
    const done = (ok) => { clearTimeout(t); s.destroy(); resolve(ok); };
    const t = setTimeout(() => done(false), ms);
    if (stats) stats.tried += 1;
    s.once("connect", () => done(true));
    s.once("error", (e) => {
      if (stats && (e.code === "EHOSTUNREACH" || e.code === "EPERM") && Date.now() - t0 < 50) stats.instantUnreach += 1;
      done(false);
    });
  });
}

function ipToInt(ip) { return ip.split(".").reduce((a, b) => (a << 8) + Number(b), 0) >>> 0; }
function intToIp(n) { return [n >>> 24, (n >>> 16) & 255, (n >>> 8) & 255, n & 255].join("."); }

// Laptopun bağlı olduğu ağlardaki olası adresler (en fazla /24 = 254 adres)
function localCandidates() {
  const out = [];
  for (const list of Object.values(os.networkInterfaces())) {
    for (const a of list || []) {
      if (a.family !== "IPv4" && a.family !== 4) continue;
      if (a.internal || a.address.startsWith("169.254.")) continue;
      const ip = ipToInt(a.address);
      let mask = ipToInt(a.netmask);
      if (mask < ipToInt("255.255.255.0")) mask = ipToInt("255.255.255.0");
      const netw = (ip & mask) >>> 0, size = (~mask >>> 0) + 1;
      for (let i = 1; i < size - 1; i++) {
        const cand = (netw + i) >>> 0;
        if (cand !== ip) out.push(intToIp(cand));
      }
    }
  }
  return [...new Set(out)];
}

async function scan(hosts, ports, onFound, batch = 64, stats = null) {
  const found = [];
  for (let i = 0; i < hosts.length; i += batch) {
    const part = hosts.slice(i, i + batch);
    const res = await Promise.all(part.map(async (h) => {
      const open = [];
      for (const p of ports) if (await probe(h, p, 400, stats)) open.push(p);
      return { host: h, open };
    }));
    for (const r of res) if (r.open.length) { found.push(r); onFound && onFound(r); }
    // Köprü bulunduysa daha fazla aramaya gerek yok
    if (found.some((r) => r.open.includes(BRIDGE_PORT))) break;
  }
  return found;
}

// Jetson'ı bul. Dönüş: { bridge: "ip" | null, ssh: ["ip", ...], reason?: "nonet" | "mac-permission" }
async function findJetson({ savedHost, hostname = DEFAULTS.hostname, log = () => {}, quiet = false } = {}) {
  const tried = new Set();
  const direct = [];
  const stats = { tried: 0, instantUnreach: 0 };
  if (savedHost) direct.push(savedHost);
  try {
    const r = await dns.lookup(hostname, { family: 4 });
    log(`${hostname} → ${r.address}`);
    direct.push(r.address);
  } catch { log(`${hostname} bulunamadı`); }

  const ssh = [];
  for (const h of direct) {
    if (tried.has(h)) continue;
    tried.add(h);
    if (await probe(h, BRIDGE_PORT, 600, stats)) return { bridge: h, ssh: [h] };
    if (await probe(h, 22, 600, stats)) ssh.push(h);
  }
  if (ssh.length) return { bridge: null, ssh };

  const hosts = localCandidates().filter((h) => !tried.has(h));
  if (!hosts.length && !direct.length) return { bridge: null, ssh: [], reason: "nonet" };
  // Arka planda (otomatik yeniden arama) sadece köprü portu denenir, ağ yorulmasın
  const ports = quiet ? [BRIDGE_PORT] : [BRIDGE_PORT, 22];
  log(`${hosts.length} adres taranıyor…`);
  const found = await scan(hosts, ports, null, 64, stats);
  const b = found.find((r) => r.open.includes(BRIDGE_PORT));
  if (b) return { bridge: b.host, ssh: [b.host] };
  const out = { bridge: null, ssh: found.filter((r) => r.open.includes(22)).map((r) => r.host) };
  if (!out.ssh.length) {
    if (!hosts.length) out.reason = "nonet";
    else if (process.platform === "darwin" && stats.tried > 20 && stats.instantUnreach / stats.tried > 0.8) out.reason = "mac-permission";
  }
  return out;
}

// ---------------------------------------------------------------- SSH
function sshConnect(host, user, password, port = 22) {
  return new Promise((resolve, reject) => {
    const c = new Client();
    c.once("ready", () => resolve(c));
    c.once("error", reject);
    c.connect({ host, port, username: user, password, readyTimeout: 6000, keepaliveInterval: 5000 });
  });
}

// Bir bash betiğini stdin'den çalıştırır (tırnak derdi yok). { code, out }
function runScript(conn, script, timeoutMs = 60000) {
  return new Promise((resolve, reject) => {
    conn.exec("bash -s", (err, stream) => {
      if (err) return reject(err);
      let out = "";
      const t = setTimeout(() => { stream.close(); reject(new Error("zaman aşımı")); }, timeoutMs);
      stream.on("data", (d) => { out += d; });
      stream.stderr.on("data", (d) => { out += d; });
      stream.on("close", (code) => { clearTimeout(t); resolve({ code: code ?? 0, out: out.trim() }); });
      stream.end(script);
    });
  });
}

const q = (s) => "'" + String(s).replace(/'/g, "'\\''") + "'";
const sudo = (pw, cmd) => `printf '%s\\n' ${q(pw)} | sudo -S -p '' ${cmd}`;

function envPrefix(o) {
  return [
    "source /opt/ros/foxy/setup.bash 2>/dev/null",
    `[ -f ${o.marcDir}/install/setup.bash ] && source ${o.marcDir}/install/setup.bash`,
    `[ -f ${o.depsDir}/install/setup.bash ] && source ${o.depsDir}/install/setup.bash`,
    `export AUTOTRACK_WS=${o.marcDir}`,
    "mkdir -p ~/autotrack_logs",
  ].join("\n") + "\n";
}

// Hangi kanallar yayında? (ros2 topic list biraz yavaş, birkaç sn sürebilir)
async function topics(conn, o) {
  const r = await runScript(conn, envPrefix(o) + "timeout 8 ros2 topic list 2>/dev/null", 15000);
  return r.out.split("\n").map((s) => s.trim()).filter(Boolean);
}

// ROS kanallarını tazeler, sonra /scan ve /sensors/core'dan gerçekten veri geliyor mu bakar.
// (Esma, 23 Kasım: "Node not found" / "topic yok" çıkarsa önce ros2 daemon yeniden başlatılır.)
async function sensorHealth(conn, o) {
  const r = await runScript(conn, envPrefix(o) + [
    "ros2 daemon stop >/dev/null 2>&1; ros2 daemon start >/dev/null 2>&1; sleep 5",
    // PYTHONUNBUFFERED: ros2 çıktısı boruya (|) gidince Python onu tamponda tutuyor; timeout süreci
    // öldürünce "average rate" satırı hiç yazılmıyordu ve sensörler çalışırken "veri yok" deniyordu (24 Kasım).
    "export PYTHONUNBUFFERED=1",
    "timeout 8 ros2 topic hz /scan 2>/dev/null | grep -q 'average rate' && echo SCAN_OK",
    "timeout 8 ros2 topic hz /sensors/core 2>/dev/null | grep -q 'average rate' && echo CORE_OK",
    "timeout 6 ros2 topic hz /odom 2>/dev/null | grep -q 'average rate' && echo ODOM_OK",
    "true",
  ].join("\n"), 40000);
  const scan = /SCAN_OK/.test(r.out), core = /CORE_OK/.test(r.out), odom = /ODOM_OK/.test(r.out);
  const missing = [!scan && "LiDAR", !core && "motor sürücüsü (VESC)"].filter(Boolean).join(" ve ");
  // LiDAR yoksa durulur (engel görülemez). Motor sürücüsü yoksa sadece uyarılır: araç zaten
  // hareket edemez, uygulama ve sensörler motorsuz da denenebilir (24 Kasım).
  const fix = !scan
    ? "LiDAR veri yok: USB kablosunu çıkarın, 10 sn sonra takın, sonra tekrar Bağlan'a basın" +
      (core ? "" : ". Motor sürücüsü de veri göndermiyor: 4S'in sarı soketini sonuna kadar itin")
    : (!core ? "Motor sürücüsü veri yok, araç hareket edemez (motor bataryası takılı ve dolu mu, 4S soketi sonuna kadar itildi mi?). Uygulama ve sensörler yine denenebilir" : "");
  // Odometri yoksa sadece not düşülür: karar motoru onu kullanmıyor (USE_ODOM false),
  // ama Driver Station'daki "ölçülen hız" ve kayıtlar boş kalır.
  const note = scan && core && !odom ? "/odom gelmiyor (ölçülen hız boş kalır, sürüşü etkilemez)" : "";
  return { ok: scan && core, scan, core, odom, missing, fix, note };
}

// ---------------------------------------------------------------- tek tıkla hazırla
// step(id, state, text): state = "run" | "ok" | "skip" | "warn" | "fail"
async function prepare({ hosts, password, user = DEFAULTS.user, step, opts = {} }) {
  const o = { ...DEFAULTS, ...opts };
  let conn = null, host = null;

  step("ssh", "run", "SSH ile bağlanılıyor…");
  let lastErr = null;
  for (const h of hosts) {
    try { conn = await sshConnect(h, user, password, o.sshPort || 22); host = h; break; }
    catch (e) { lastErr = e; }
  }
  if (!conn) {
    const auth = lastErr && /authentication/i.test(String(lastErr.message));
    step("ssh", "fail", auth ? "Şifre yanlış" : `Bağlanılamadı: ${lastErr ? lastErr.message : "Jetson yok"}`);
    return { ok: false, reason: auth ? "auth" : "ssh" };
  }
  step("ssh", "ok", `${user}@${host}`);

  try {
    // Saat
    step("clock", "run", "Saat kontrol ediliyor…");
    const now = Math.floor(Date.now() / 1000);
    const jt = Number((await runScript(conn, "date +%s")).out);
    if (Math.abs(jt - now) > 60) {
      const r = await runScript(conn,
        `printf '%s\\n' ${q(password)} | sudo -S -p '' date -s @${Math.floor(Date.now() / 1000)} >/dev/null && date '+%d.%m.%Y %H:%M'`);
      if (r.code !== 0) step("clock", "warn", "Saat ayarlanamadı (sudo). Sürüşü etkilemez, git pull'u etkiler");
      else step("clock", "ok", `Eşitlendi: ${r.out.split("\n").pop()}`);
    } else {
      step("clock", "skip", "Zaten doğru");
    }

    // Wi-Fi güç tasarrufu: Jetson'ın Wi-Fi kartı uyuyunca Driver Station mesajları gecikip
    // bağlantı saniyede bir kopuyordu (23 Kasım, hotspot). Her bağlanışta hemen kapatılır,
    // o an bağlı olunan ağın ayarında da kalıcı kapatılır (Jetson yeniden açılınca da kapalı kalsın).
    await runScript(conn, [
      "for d in $(iw dev 2>/dev/null | awk '/Interface/{print $2}'); do",
      "  " + sudo(password, "iw dev $d set power_save off") + " 2>/dev/null",
      "done",
      "u=$(nmcli -t -f UUID,TYPE,ACTIVE connection show 2>/dev/null | awk -F: '$2==\"802-11-wireless\" && $3==\"yes\"{print $1}')",
      "[ -n \"$u\" ] && " + sudo(password, "nmcli connection modify $u 802-11-wireless.powersave 2") + " 2>/dev/null",
      "true",
    ].join("\n"), 15000).catch(() => {});

    // OpenZeka sistemi (Esma'nın 23 Kasım açılış sırası: bringup bir kere, sonra /scan ve /sensors/core kontrolü)
    step("bringup", "run", "OpenZeka sistemi kontrol ediliyor…");
    const running = await runScript(conn,
      "pgrep -f '[b]ringup_launch.py' >/dev/null && echo proc; true");   // [b]: pgrep kendini bulmasin
    let health = null;
    if (/proc/.test(running.out)) {
      step("bringup", "run", "Açık, sensörler kontrol ediliyor…");
      health = await sensorHealth(conn, o);
      if (health.ok) step("bringup", "skip", "Zaten açık, LiDAR ve motor sürücüsü veri gönderiyor" + (health.note ? `. ${health.note}` : ""));
      else if (health.scan) step("bringup", "warn", health.fix);   // sadece motor yok: yeniden açmak düzeltmez
      else step("bringup", "run", `Açık ama ${health.missing} veri göndermiyor, yeniden açılıyor…`);
    }
    if (!health || !health.scan) {
      step("bringup", "run", "Açılıyor (kamera, LiDAR, joystick, motor)…");
      const r = await runScript(conn, envPrefix(o) + [
        "tmux kill-session -t bringup 2>/dev/null",
        "pkill -INT -f '[b]ringup_launch.py' 2>/dev/null; sleep 2",
        "command -v tmux >/dev/null || { echo 'tmux yok'; exit 3; }",
        // Esma'nın elle yazdığı komutun aynısı (hardware.md): üç ortam + bringup_launch.py
        `tmux new-session -d -s bringup "source /opt/ros/foxy/setup.bash; source ${o.marcDir}/install/setup.bash; ` +
          `source ${o.depsDir}/install/setup.bash; ros2 launch f1tenth_stack bringup_launch.py 2>&1 | tee ~/autotrack_logs/bringup_latest.log" ` +
          "< /dev/null > /dev/null 2>&1",
        "echo basladi",
      ].join("\n"));
      if (r.code !== 0) { step("bringup", "fail", r.out || "başlatılamadı"); return { ok: false, host, reason: "bringup" }; }
      // Esma: 30 sn bekle
      for (let i = 30; i > 0; i -= 5) {
        step("bringup", "run", `Sensörlerin açılması bekleniyor (${i} sn)…`);
        await new Promise((r2) => setTimeout(r2, 5000));
      }
      for (let i = 0; i < 3; i++) {
        step("bringup", "run", "LiDAR ve motor sürücüsü kontrol ediliyor…");
        health = await sensorHealth(conn, o);
        if (health.ok) break;
      }
      if (!health.scan) {
        // Bozuk bringup açık kalmasın: bir dahaki "Bağlan" temiz başlasın
        await runScript(conn, "tmux kill-session -t bringup 2>/dev/null; pkill -INT -f '[b]ringup_launch.py' 2>/dev/null; true");
        step("bringup", "fail", health.fix);
        return { ok: false, host, reason: "sensors" };
      }
      if (health.ok) step("bringup", "ok", "LiDAR ve motor sürücüsü veri gönderiyor" + (health.note ? `. ${health.note}` : ""));
      else step("bringup", "warn", health.fix);
    }

    // AutoTrack düğümleri + köprü
    step("autotrack", "run", "AutoTrack düğümleri kontrol ediliyor…");
    const pid = await runScript(conn,
      "f=~/autotrack_logs/autotrack.pid; [ -f $f ] && kill -0 $(cat $f) 2>/dev/null && echo calisiyor; true");
    if (/calisiyor/.test(pid.out)) {
      step("autotrack", "skip", "Zaten açık");
    } else {
      // Çıktı dosyaya: arka plana atılan bir program SSH kanalını açık tutmasın
      const r = await runScript(conn, envPrefix(o) + [
        `cd ${o.repoDir} || exit 3`,
        "./scripts/start_autotrack.sh > ~/autotrack_logs/start_out.log 2>&1 < /dev/null; c=$?",
        "cat ~/autotrack_logs/start_out.log; exit $c",
      ].join("\n"));
      if (r.code !== 0) { step("autotrack", "fail", r.out.split("\n").slice(-2).join(" ") || "başlatılamadı"); return { ok: false, host, reason: "autotrack" }; }
      step("autotrack", "ok", "Karar, şerit, engel, tanıyıcı, telemetri, köprü");
    }

    // Köprü
    step("bridge", "run", "Driver Station köprüsü bekleniyor…");
    for (let i = 0; i < 30; i++) {
      if (await probe(host, o.bridgePort || BRIDGE_PORT, 500)) { step("bridge", "ok", `${host}:${o.bridgePort || BRIDGE_PORT}`); return { ok: true, host }; }
      await new Promise((r2) => setTimeout(r2, 1000));
    }
    step("bridge", "fail", "Köprü açılmadı. Kayıt: ~/autotrack_logs/launch_latest.log");
    return { ok: false, host, reason: "bridge" };
  } catch (e) {
    step("error", "fail", String(e.message || e));
    return { ok: false, host, reason: "error" };
  } finally {
    conn.end();
  }
}

// ---------------------------------------------------------------- kapatma
// mode: "reboot" (Esma: sorun çıkınca en temiz çözüm) | "off" (Jetson'ı kapat)
async function shutdown({ host, password, user = DEFAULTS.user, mode = "reboot", opts = {} }) {
  const o = { ...DEFAULTS, ...opts };
  const conn = await sshConnect(host, user, password, o.sshPort || 22);
  try {
    const lines = [
      `cd ${o.repoDir} 2>/dev/null && ./scripts/stop_autotrack.sh > ~/autotrack_logs/stop_out.log 2>&1 < /dev/null; tail -1 ~/autotrack_logs/stop_out.log`,
      "tmux kill-session -t bringup 2>/dev/null; pkill -INT -f '[b]ringup_launch.py' 2>/dev/null; pkill -INT -f '[s]tart_teleop.sh' 2>/dev/null",
      "echo durduruldu",
    ];
    const cmd = mode === "off" ? "shutdown -h now" : "reboot";
    lines.push(`printf '%s\\n' ${q(password)} | sudo -S -p '' ${cmd} >/dev/null 2>&1 &`);
    const r = await runScript(conn, lines.join("\n"), 30000);
    return { ok: true, out: r.out };
  } finally {
    conn.end();
  }
}

module.exports = { findJetson, prepare, shutdown, localCandidates, BRIDGE_PORT };
