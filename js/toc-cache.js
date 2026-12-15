// TOC cache in the browser's localStorage, keyed by port and CRC32.
//
// The CRC identifies one firmware build's TOC exactly, so a cache hit is always
// valid. Caching is only a speed-up: if storage is blocked (private window,
// cleared site data) every function degrades to "no cache" and the TOC is
// downloaded again.

const PREFIX = 'cfdiag.toc.v1';

function key(port, crc) {
  return `${PREFIX}.${port}.${crc.toString(16)}`;
}

export function loadToc(port, crc, expectedCount) {
  try {
    const raw = localStorage.getItem(key(port, crc));
    if (!raw) return null;
    const items = JSON.parse(raw);
    if (!Array.isArray(items) || items.length !== expectedCount) return null;
    return items;
  } catch {
    return null;
  }
}

export function saveToc(port, crc, items) {
  try {
    localStorage.setItem(key(port, crc), JSON.stringify(items));
  } catch {
    // Quota or access error: run without a cache.
  }
}

export function clearTocCache() {
  try {
    for (let i = localStorage.length - 1; i >= 0; i--) {
      const k = localStorage.key(i);
      if (k && k.startsWith(PREFIX)) localStorage.removeItem(k);
    }
  } catch {
    // Nothing to clear if storage is unavailable.
  }
}
