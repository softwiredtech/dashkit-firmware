const BUCKET = "https://firebasestorage.googleapis.com/v0/b/dashkit-connect.firebasestorage.app/o";
const MANIFEST_TOKEN = "68bcc03a-3951-454d-8f35-f5ab06c0ed0a";

export const BOOTLOADER_OFFSET = 0x0;
export const PARTITION_TABLE_OFFSET = 0x8000;
export const APP_OFFSET = 0x20000;

export function manifestUrl(localBase) {
  if (localBase) return new URL(`${localBase}/dashkit/manifest.json`, location.href).href;
  return `${BUCKET}/dashkit%2Fmanifest.json?alt=media&token=${MANIFEST_TOKEN}`;
}

export async function fetchManifest(url) {
  const res = await fetch(url, { cache: "no-store" });
  if (!res.ok) throw new Error(`Manifest request failed (HTTP ${res.status})`);
  const m = await res.json();
  if (!m.version || !m.url || !m.sha256) throw new Error("Manifest is missing version, url or sha256");
  return { version: m.version, url: new URL(m.url, url).href, sha256: m.sha256.toLowerCase() };
}

export async function fetchBytes(url) {
  const res = await fetch(url, { cache: "no-store" });
  if (!res.ok) throw new Error(`Download failed (HTTP ${res.status}): ${url}`);
  return new Uint8Array(await res.arrayBuffer());
}

export async function sha256Hex(bytes) {
  const digest = await crypto.subtle.digest("SHA-256", bytes);
  return Array.from(new Uint8Array(digest), (b) => b.toString(16).padStart(2, "0")).join("");
}

const MD5_S = [7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21];
const MD5_K = Array.from({ length: 64 }, (_, i) => Math.floor(Math.abs(Math.sin(i + 1)) * 2 ** 32));

export function md5Hex(bytes) {
  const padded = new Uint8Array((((bytes.length + 8) >> 6) + 1) << 6);
  padded.set(bytes);
  padded[bytes.length] = 0x80;
  const view = new DataView(padded.buffer);
  view.setUint32(padded.length - 8, (bytes.length << 3) >>> 0, true);
  view.setUint32(padded.length - 4, Math.floor(bytes.length / 2 ** 29), true);

  let a0 = 0x67452301, b0 = 0xefcdab89, c0 = 0x98badcfe, d0 = 0x10325476;
  for (let off = 0; off < padded.length; off += 64) {
    let a = a0, b = b0, c = c0, d = d0;
    for (let i = 0; i < 64; i++) {
      let f, g;
      if (i < 16) { f = (b & c) | (~b & d); g = i; }
      else if (i < 32) { f = (d & b) | (~d & c); g = (5 * i + 1) & 15; }
      else if (i < 48) { f = b ^ c ^ d; g = (3 * i + 5) & 15; }
      else { f = c ^ (b | ~d); g = (7 * i) & 15; }
      const x = (a + f + MD5_K[i] + view.getUint32(off + g * 4, true)) | 0;
      const s = MD5_S[((i >> 4) << 2) | (i & 3)];
      a = d; d = c; c = b;
      b = (b + ((x << s) | (x >>> (32 - s)))) | 0;
    }
    a0 = (a0 + a) | 0; b0 = (b0 + b) | 0; c0 = (c0 + c) | 0; d0 = (d0 + d) | 0;
  }
  const out = new DataView(new ArrayBuffer(16));
  [a0, b0, c0, d0].forEach((v, i) => out.setUint32(i * 4, v, true));
  return Array.from(new Uint8Array(out.buffer), (b) => b.toString(16).padStart(2, "0")).join("");
}

// esptool-js 0.7.1's hard reset only releases RTS and never asserts it, which leaves the chip in the bootloader.
export async function hardReset(transport) {
  await transport.setDTR(false);
  await transport.setRTS(true);
  await new Promise((resolve) => setTimeout(resolve, 100));
  await transport.setRTS(false);
}

export async function flash({ ESPLoader, Transport }, port, parts, { onStage, onProgress, onLog }) {
  const transport = new Transport(port, false);
  const terminal = { clean() {}, writeLine: onLog, write: onLog };
  const loader = new ESPLoader({ transport, baudrate: 115200, terminal });
  const total = parts.reduce((n, p) => n + p.data.length, 0);
  try {
    onStage("connect");
    await loader.main();
    if (loader.chip.CHIP_NAME !== "ESP32-S3") throw new Error(`Not a DashKit: found ${loader.chip.CHIP_NAME}`);

    onStage("erase");
    await loader.eraseFlash();

    onStage("write");
    await loader.writeFlash({
      fileArray: parts.map(({ data, address }) => ({ data, address })),
      flashMode: "keep",
      flashFreq: "keep",
      flashSize: "keep",
      eraseAll: false,
      compress: true,
      calculateMD5Hash: md5Hex,
      reportProgress: (index, written, size) => {
        const before = parts.slice(0, index).reduce((n, p) => n + p.data.length, 0);
        onProgress((before + parts[index].data.length * (written / size)) / total);
      },
    });

    onStage("reset");
    await hardReset(transport);
  } finally {
    await transport.disconnect().catch(() => {});
  }
}
