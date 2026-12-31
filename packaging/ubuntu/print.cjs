// Optional Windows release step. Set NODE_PATH to a Playwright installation.
const { chromium } = require("playwright");
const { pathToFileURL } = require("node:url");
const path = require("node:path");

(async () => {
  const dir = path.resolve(__dirname, "../../../Mockway-1.1-Ubuntu-24.04");
  const browser = await chromium.launch({channel: "chrome", headless:true});
  try {
    const page = await browser.newPage();
    await page.goto(pathToFileURL(path.join(dir, "Mockway-Control-Manual.html")).href);
    const issues = await page.evaluate(() => [...document.images].filter(i=>!i.naturalWidth).length);
    if (issues) throw Error("Missing figures");
    await page.addStyleTag({content: '@media print{h2{break-before:page;margin-top:0}h2#start{break-before:page}body{font-size:10pt;line-height:1.55}footer{margin-top:18px}td,th{font-size:10pt;padding:6px}img{max-height:100mm}main>figure:first-of-type img{max-height:133mm}p,li{orphans:2;widows:2}}'});
    await page.pdf({path:path.join(dir, "Mockway-Control-Manual.pdf"), format:"A4", printBackground:true,
      displayHeaderFooter:true, headerTemplate:"<span></span>",
      footerTemplate:'<div style="margin:0 16mm;width:100%;font:9px Arial;color:#476063">MOCKWAY ROBOTICS　 /　 ROS 2 JAZZY　 /　 1.1.0-1 <span style="float:right"><span class="pageNumber"></span> / <span class="totalPages"></span></span></div>'});
  } finally {await browser.close();}
})().catch(e=>{console.error(e); process.exitCode=1});
