// Screenshot the booth Brave window (CDP port 9334) exactly as it looks, plus its console errors.
//   node tools\pitwall\booth_shot.cjs [out.png] [--reload]
// Start that Brave with tools\pitwall\booth_browser.ps1. Uses the debugViewer's playwright install.
const path = require("path");
const { chromium } = require(path.join(__dirname, "..", "..", "debugViewer", "node_modules", "playwright"));
(async () => {
  const out = process.argv.find((a) => a.endsWith(".png")) || path.join(process.env.TEMP, "booth-brave.png");
  const browser = await chromium.connectOverCDP("http://127.0.0.1:9334");
  const pages = browser.contexts().flatMap((c) => c.pages());
  const page = pages.find((p) => p.url().includes("/booth")) || pages[0];
  if (!page) { console.log("no page open"); process.exit(1); }
  const errors = [];
  page.on("console", (m) => { if (m.type() === "error") errors.push(m.text()); });
  page.on("pageerror", (e) => errors.push(String(e)));
  if (process.argv.includes("--reload")) await page.reload({ waitUntil: "load" });
  await page.waitForTimeout(2500);
  await page.screenshot({ path: out });
  const st = await page.evaluate(() => ({ body: document.body.className, size: `${innerWidth}x${innerHeight}` }));
  console.log(JSON.stringify({ url: page.url(), out, ...st, errors }));
  await browser.close();   // detaches only; the Brave window stays open
})().catch((e) => { console.error(String(e)); process.exit(1); });
