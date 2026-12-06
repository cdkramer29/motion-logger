/**
 * Headless mobile check. Uses system Chrome via puppeteer-core:
 *   npm install --no-save puppeteer-core
 *   python3 -m http.server 8080
 *   node scripts/smoke.mjs
 */
import puppeteer from "puppeteer-core";
import { mkdir } from "node:fs/promises";

const base = process.env.BASE_URL || "http://127.0.0.1:8080";
const outDir = process.env.ARTIFACT_DIR || "/opt/cursor/artifacts";
await mkdir(outDir, { recursive: true });

const browser = await puppeteer.launch({
  executablePath: process.env.CHROME || "/usr/local/bin/google-chrome",
  headless: true,
  args: ["--no-sandbox", "--disable-dev-shm-usage", "--hide-scrollbars"],
});

const page = await browser.newPage();
const errors = [];
page.on("pageerror", (err) => errors.push(`pageerror: ${err.message}`));
page.on("console", (msg) => {
  if (msg.type() === "error") errors.push(`console: ${msg.text()}`);
});
page.on("requestfailed", (req) => {
  const url = req.url();
  if (url.includes("favicon")) return;
  errors.push(`request failed: ${url} ${req.failure()?.errorText || ""}`);
});

await page.setViewport({ width: 390, height: 844, deviceScaleFactor: 2, isMobile: true, hasTouch: true });
await page.setUserAgent(
  "Mozilla/5.0 (iPhone; CPU iPhone OS 17_5 like Mac OS X) AppleWebKit/605.1.15 (KHTML, like Gecko) Version/17.5 Mobile/15E148 Safari/604.1",
);

await page.goto(`${base}/`, { waitUntil: "networkidle0" });
await page.waitForSelector("#start");
await page.click("#open-settings");
await page.waitForSelector("#view-settings:not([hidden])");
await page.waitForFunction(() => document.querySelector('input[name="sensor-mode"][value="fused"]').checked);
await page.screenshot({ path: `${outDir}/settings_panel.png` });
await page.click("#settings-done");
await page.waitForSelector("#view-home:not([hidden])");
const homeText = await page.$eval("h1", (el) => el.textContent);
if (!homeText.includes("Motion")) throw new Error(`unexpected title ${homeText}`);

await page.click("#simulate");
await page.waitForSelector("#view-logging:not([hidden])");
await page.waitForSelector("#phase-card.settling");
await page.waitForFunction(() => {
  const left = Number(document.getElementById("phase-count")?.textContent);
  return left < 0.75 && left > 0.2;
});
await page.screenshot({ path: `${outDir}/settling_screen.png` });
await page.waitForSelector("#phase-card.calibrating", { timeout: 4000 });
await page.waitForFunction(() => {
  const left = Number(document.getElementById("phase-count")?.textContent);
  const samples = document.getElementById("live-meta")?.textContent || "";
  return left < 1.2 && left > 0.4 && /calibration samples/.test(samples);
});
await page.screenshot({ path: `${outDir}/calibrating_screen.png` });
await page.waitForFunction(() => {
  const elapsed = document.getElementById("elapsed")?.textContent || "";
  const meta = document.getElementById("live-meta")?.textContent || "";
  const gps = document.getElementById("live-gps")?.textContent || "";
  const match = meta.match(/(\d+) motion/);
  return elapsed >= "00:08" && match && Number(match[1]) > 40 && gps.includes("±");
}, { timeout: 8000 });
await page.screenshot({ path: `${outDir}/logging_screen.png` });

await page.waitForSelector("#view-results:not([hidden])", { timeout: 20000 });
await page.waitForFunction(() => document.querySelectorAll("#stats article").length >= 8);
const summary = await page.evaluate(() => window.__motionLogger.getState());
if (!summary.summary || !(summary.summary.distanceGround > 40)) {
  throw new Error(`distance too small ${JSON.stringify(summary.summary)}`);
}
if (summary.mode !== "fused") throw new Error(`expected fused, got ${summary.mode}`);

const ink = await page.evaluate(() => {
  function count(id) {
    const canvas = document.getElementById(id);
    const ctx = canvas.getContext("2d", { willReadFrequently: true });
    const { data, width, height } = ctx.getImageData(0, 0, canvas.width, canvas.height);
    let colored = 0;
    for (let i = 0; i < data.length; i += 16) {
      if (data[i] + data[i + 1] + data[i + 2] > 40 && data[i + 3] > 20) colored++;
    }
    return { colored, width, height };
  }
  return { pos: count("chart-pos"), vel: count("chart-vel"), acc: count("chart-acc"), plot: count("plot") };
});
for (const [name, info] of Object.entries(ink)) {
  if (info.width < 100 || info.colored < 20) throw new Error(`${name} canvas looks empty ${JSON.stringify(info)}`);
}

await page.screenshot({ path: `${outDir}/results_top.png` });
await page.screenshot({ path: `${outDir}/results_full.png`, fullPage: true });
const plotCard = await page.$("#plot-card");
await plotCard.screenshot({ path: `${outDir}/results_path.png` });

const csv = await page.evaluate(() => window.__motionLogger.buildCsv());
if (!csv.startsWith("time_s,ax_mps2,")) throw new Error("csv header missing");
if (!csv.includes("east_m")) throw new Error("csv missing fused columns");

await page.click("#unit-imperial");
await page.waitForFunction(() => document.getElementById("stats").innerText.includes("mph"));
const imperial = await page.$eval("#stats", (el) => el.innerText);
if (!imperial.includes("ft") && !imperial.includes("mi")) throw new Error(`imperial distance missing: ${imperial}`);
if (!imperial.includes("mph")) throw new Error("imperial speed missing");

await page.click("#accel-g");
await page.waitForFunction(() => {
  const articles = [...document.querySelectorAll("#stats article")];
  const accel = articles.find((el) => el.innerText.includes("Max acceleration") && !el.innerText.includes("(g)"));
  return accel && /\bg\b/.test(accel.innerText);
});
await page.screenshot({ path: `${outDir}/results_imperial.png` });

await page.click("#back");
await page.waitForSelector("#history button.session");
const historyText = await page.$eval("#history", (el) => el.innerText);
if (!historyText.includes("Simulated")) throw new Error(`history missing session: ${historyText}`);
await page.click("#history button.session");
await page.waitForSelector("#view-results:not([hidden])");

await page.goto(`${base}/?demo=results`, { waitUntil: "networkidle0" });
await page.waitForSelector("#view-results:not([hidden])");
const direct = await page.evaluate(() => window.__motionLogger.getState());
if (direct.mode !== "fused") throw new Error(`direct demo mode ${direct.mode}`);

if (errors.length) {
  console.error(errors.join("\n"));
  throw new Error(`${errors.length} browser errors`);
}

console.log("smoke ok", JSON.stringify({ summary: summary.summary, ink }, null, 2));
await browser.close();
