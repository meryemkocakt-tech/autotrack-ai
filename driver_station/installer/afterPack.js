// Mac: uygulamanın ana dosyasına kendine ait bir kimlik (LC_UUID) verir, sonra yeniden imzalar.
// Sorumlu: Meryem Nur Kocak (WP7)
//
// Neden (26 Kasım): macOS'un "Yerel Ağ" izni uygulamayı ana dosyasının UUID'sinden tanıyor.
// Electron'un hazır ana dosyası aynı sürümü kullanan bütün Electron uygulamalarında aynı UUID'ye
// sahip; Apple'a göre bu durumda izin "tuhaf davranabilir" (TN3179). Bizde izin açık göründüğü
// hâlde uygulama Jetson'a bağlanamadı, Terminal'den açınca bağlandı. UUID uygulamaya özel
// yapılınca izin uygulamanın kendisine bağlanır.
const fs = require("fs");
const path = require("path");
const crypto = require("crypto");
const { execFileSync } = require("child_process");

const LC_UUID = 0x1b;
const MH_MAGIC_64 = 0xfeedfacf;
const FAT_MAGIC = 0xcafebabe;

// Tek mimarili (thin) bir Mach-O içinde LC_UUID'yi bulup değiştirir. Dönüş: değişti mi
function patchThin(buf, off, uuid) {
  if (buf.readUInt32LE(off) !== MH_MAGIC_64) return false;
  const ncmds = buf.readUInt32LE(off + 16);
  let p = off + 32;                          // mach_header_64 = 32 bayt
  for (let i = 0; i < ncmds; i++) {
    const cmd = buf.readUInt32LE(p), size = buf.readUInt32LE(p + 4);
    if (cmd === LC_UUID) { uuid.copy(buf, p + 8); return true; }
    p += size;
  }
  return false;
}

function patchUuid(file, seed) {
  const buf = fs.readFileSync(file);
  let n = 0;
  const uuidFor = (i) => {
    const u = crypto.createHash("sha256").update(`${seed}:${i}`).digest().subarray(0, 16);
    u[6] = (u[6] & 0x0f) | 0x40; u[8] = (u[8] & 0x3f) | 0x80;   // geçerli UUID biçimi
    return u;
  };
  if (buf.readUInt32BE(0) === FAT_MAGIC) {
    const count = buf.readUInt32BE(4);
    for (let i = 0; i < count; i++) if (patchThin(buf, buf.readUInt32BE(8 + i * 20 + 8), uuidFor(i))) n++;
  } else if (patchThin(buf, 0, uuidFor(0))) n++;
  if (n) fs.writeFileSync(file, buf);
  return n;
}

exports.default = async function afterPack(ctx) {
  if (ctx.electronPlatformName !== "darwin") return;
  const name = ctx.packager.appInfo.productFilename;
  const app = path.join(ctx.appOutDir, `${name}.app`);
  const exe = path.join(app, "Contents", "MacOS", name);
  const id = ctx.packager.appInfo.id;
  const n = patchUuid(exe, `${id}:${ctx.packager.appInfo.version}:${ctx.arch}`);
  console.log(`  • afterPack: ${n} LC_UUID değiştirildi (${path.basename(exe)})`);
  // Dosya değişince eski imza bozulur; Apple Silicon imzasız dosyayı çalıştırmaz. Geçici (ad-hoc) imza.
  if (process.platform === "darwin") {
    execFileSync("codesign", ["--force", "--deep", "--sign", "-", app], { stdio: "inherit" });
  }
};

exports.patchUuid = patchUuid;
