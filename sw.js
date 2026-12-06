/* Offline shell for the static GitHub Pages site. Paths are relative to this file. */
const CACHE = "motion-logger-v3";
const ASSETS = [
  "./",
  "./index.html",
  "./manifest.json",
  "./css/app.css",
  "./js/app.js",
  "./js/fusion.js",
  "./js/capture.js",
  "./js/settings.js",
  "./js/units.js",
  "./js/demo.js",
  "./js/storage.js",
  "./js/charts.js",
  "./js/plot3d.js",
  "./js/export.js",
  "./icon-192.png",
  "./icon-512.png",
  "./apple-touch-icon.png",
];

self.addEventListener("install", (event) => {
  event.waitUntil(
    caches.open(CACHE).then((cache) => cache.addAll(ASSETS)).then(() => self.skipWaiting()),
  );
});

self.addEventListener("activate", (event) => {
  event.waitUntil(
    caches
      .keys()
      .then((keys) => Promise.all(keys.filter((key) => key !== CACHE).map((key) => caches.delete(key))))
      .then(() => self.clients.claim()),
  );
});

self.addEventListener("fetch", (event) => {
  const req = event.request;
  if (req.method !== "GET") return;
  const url = new URL(req.url);
  if (url.origin !== self.location.origin) return;
  if (url.pathname.endsWith("/sw.js")) return;
  event.respondWith(route(req));
});

async function route(req) {
  const cache = await caches.open(CACHE);
  if (req.mode === "navigate") {
    try {
      const fresh = await fetch(req);
      if (fresh.ok) cache.put("./index.html", fresh.clone());
      return fresh;
    } catch {
      return (await cache.match("./index.html")) || (await cache.match("./")) || Response.error();
    }
  }
  const hit = await cache.match(req);
  if (hit) return hit;
  try {
    const fresh = await fetch(req);
    if (fresh.ok) cache.put(req, fresh.clone());
    return fresh;
  } catch {
    return hit || Response.error();
  }
}
