// AutoTrack Driver Station - kayıtları Jetson'dan bilgisayara indirme (Electron ana süreci)
// Sorumlu: Meryem Nur Kocak (WP7)
//
// Neden (26 Kasım): Kayıtlar (ros2 bag, telemetri CSV, launch log) Jetson'da kalıyordu, pist
// sonunda terminalden scp ile tek tek çekiliyordu. Artık Kayıt > Durdur'dan sonra kendiliğinden,
// ya da "İndir" düğmesiyle iniyor.
//
// Sürüşü bozmasın diye:
//   - Araç Enable iken indirme durur, Disable olunca kaldığı yerden devam eder.
//   - Wi-Fi gecikmesi görülürse (heartbeat yavaşladı) 10 sn bekler.
//   - Hız sınırlı (varsayılan 2 MB/sn), heartbeat ve kamera için yer kalsın.
//   - Aynı boyutta dosya zaten indirildiyse tekrar indirilmez; yarım kalan dosya .part olarak kalır.
const fs = require("fs");
const path = require("path");
const { Client } = require("ssh2");

const RATE_BPS = 2 * 1024 * 1024;
const CHUNK = 64 * 1024;
const RECENT_MIN = 12 * 60;          // son 12 saatin telemetri ve launch kayıtları

function connect(host, user, password) {
  return new Promise((resolve, reject) => {
    const c = new Client();
    c.once("ready", () => resolve(c));
    c.once("error", reject);
    c.connect({ host, port: 22, username: user, password, readyTimeout: 8000, keepaliveInterval: 5000 });
  });
}

function exec(conn, cmd) {
  return new Promise((resolve, reject) => {
    conn.exec(cmd, (err, stream) => {
      if (err) return reject(err);
      let out = "";
      stream.on("data", (d) => { out += d; });
      stream.stderr.on("data", () => {});
      stream.on("close", () => resolve(out));
    });
  });
}

const sftpOf = (conn) => new Promise((res, rej) => conn.sftp((e, s) => (e ? rej(e) : res(s))));
const p = (fn) => new Promise((res, rej) => fn((e, v) => (e ? rej(e) : res(v))));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

// Jetson'da indirilecek dosyalar: en son bag klasörü + son 12 saatin CSV ve launch log'ları.
// Dönüş: [{ remote: "/home/nvidia/bags/x/y.db3", rel: "bags/x/y.db3", size }]
async function listFiles(conn) {
  // Kayıt yeni durduysa ros2 bag dosyayı kapatsın (metadata.yaml en son yazılır)
  for (let i = 0; i < 10; i++) {
    if (!/calisiyor/.test(await exec(conn, "pgrep -f 'ros2 bag record' >/dev/null && echo calisiyor; true"))) break;
    await sleep(1000);
  }
  const out = await exec(conn, [
    "cd ~ || exit 0",
    "b=$(ls -1dt bags/*/ 2>/dev/null | head -1)",
    "[ -n \"$b\" ] && find \"$b\" -type f -printf '%p\\t%s\\n'",
    `find autotrack_logs -maxdepth 1 -type f \\( -name 'run_*.csv' -o -name 'launch_*.log' -o -name 'bringup_latest.log' \\) -mmin -${RECENT_MIN} -printf '%p\\t%s\\n' 2>/dev/null`,
    "echo HOME=$HOME",
  ].join("\n"));
  const home = (out.match(/^HOME=(.*)$/m) || [])[1] || "/home/nvidia";
  return out.split("\n").filter((l) => l.includes("\t")).map((l) => {
    const [rel, size] = l.split("\t");
    return { remote: `${home}/${rel}`, rel: rel.replace(/\/+$/, ""), size: Number(size) };
  });
}

// Tek dosyayı parça parça, hız sınırıyla indirir. canGo(): false iken bekler.
async function getFile(sftp, f, dest, { canGo, onBytes, cancelled }) {
  const tmp = dest + ".part";
  fs.mkdirSync(path.dirname(dest), { recursive: true });
  let have = 0;
  try { have = fs.statSync(tmp).size; } catch { have = 0; }
  if (have > f.size) { fs.unlinkSync(tmp); have = 0; }
  onBytes(have);
  const handle = await p((cb) => sftp.open(f.remote, "r", cb));
  const fd = fs.openSync(tmp, have ? "a" : "w");
  const buf = Buffer.alloc(CHUNK);
  try {
    let pos = have;
    let windowStart = Date.now(), windowBytes = 0;
    while (pos < f.size) {
      if (cancelled()) throw new Error("iptal");
      while (!canGo()) { if (cancelled()) throw new Error("iptal"); await sleep(500); windowStart = Date.now(); windowBytes = 0; }
      const n = await new Promise((res, rej) =>
        sftp.read(handle, buf, 0, Math.min(CHUNK, f.size - pos), pos, (e, bytes) => (e ? rej(e) : res(bytes))));
      if (!n) break;
      fs.writeSync(fd, buf, 0, n);
      pos += n;
      onBytes(n);
      windowBytes += n;
      const ahead = windowBytes / RATE_BPS * 1000 - (Date.now() - windowStart);
      if (ahead > 0) await sleep(ahead);
      if (Date.now() - windowStart > 2000) { windowStart = Date.now(); windowBytes = 0; }
    }
  } finally {
    fs.closeSync(fd);
    await p((cb) => sftp.close(handle, cb)).catch(() => {});
  }
  fs.renameSync(tmp, dest);
}

// Tek seferde bir indirme. state(): ilerlemeyi arayüze bildirmek için.
function createDownloader({ baseDir, onState }) {
  let job = null;
  let paused = { enabled: false, slowUntil: 0 };

  const canGo = () => !paused.enabled && Date.now() > paused.slowUntil;
  const why = () => (paused.enabled ? "araç Enable" : Date.now() <= paused.slowUntil ? "Wi-Fi gecikmesi" : null);

  async function run({ host, user = "nvidia", password }) {
    if (job) return { ok: false, message: "İndirme zaten sürüyor" };
    const day = new Date().toISOString().slice(0, 10);
    const dir = path.join(baseDir, day);
    job = { cancel: false, done: 0, total: 0, files: 0, nfiles: 0, dir };
    const st = (extra = {}) => onState({ active: true, done: job.done, total: job.total, files: job.files,
      nfiles: job.nfiles, paused: why(), dir, ...extra });
    let conn = null;
    const tick = setInterval(() => st(), 500);
    try {
      st({ phase: "list" });
      conn = await connect(host, user, password);
      const all = await listFiles(conn);
      // Aynı boyutta zaten varsa atla
      const todo = all.filter((f) => {
        try { return fs.statSync(path.join(dir, f.rel)).size !== f.size; } catch { return true; }
      });
      job.total = todo.reduce((a, f) => a + f.size, 0);
      job.nfiles = todo.length;
      if (!todo.length) {
        return { ok: true, dir, message: all.length ? "Kayıtlar zaten indirilmiş" : "Jetson'da indirilecek kayıt yok", nfiles: 0 };
      }
      const sftp = await sftpOf(conn);
      for (const f of todo) {
        await getFile(sftp, f, path.join(dir, f.rel), {
          canGo, cancelled: () => job.cancel, onBytes: (n) => { job.done += n; },
        });
        job.files += 1;
      }
      const mb = (job.total / 1e6).toFixed(1);
      return { ok: true, dir, message: `${job.nfiles} dosya indirildi (${mb} MB)`, nfiles: job.nfiles };
    } catch (e) {
      const m = String(e.message || e);
      return { ok: false, dir, message: m === "iptal" ? "İndirme durduruldu (yarım dosyalar sonra kaldığı yerden devam eder)"
                                                     : /authentication/i.test(m) ? "Jetson şifresi yanlış" : `İndirilemedi: ${m}` };
    } finally {
      clearInterval(tick);
      if (conn) conn.end();
      job = null;
      onState({ active: false });
    }
  }

  return {
    run,
    cancel() { if (job) job.cancel = true; },
    setCar({ enabled }) { paused.enabled = !!enabled; },
    slow() { paused.slowUntil = Date.now() + 10000; },
    busy: () => !!job,
  };
}

module.exports = { createDownloader, RATE_BPS };
