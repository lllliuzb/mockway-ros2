// Run against a local Windows simulation using the same web files.
const {chromium} = require('playwright');
const {spawn} = require('node:child_process');
const path = require("node:path");
const assert = require("node:assert/strict");
(async()=>{
  const py=spawn(process.env.MOCKWAY_QA_PYTHON,["-B",path.join(__dirname,'web-fixture.py')],{windowsHide:true});
  py.stderr.pipe(process.stderr);
  let browser;
  try{
    const url=await new Promise((resolve,reject)=>{
      py.stdout.once("data",d=>resolve(d.toString().trim()));
      py.once("exit",()=>reject(Error("test server unavailable")));
    });
    browser=await chromium.launch({channel:'chrome',headless:true});
    for(const width of [1280,390]){
      const page=await browser.newPage({viewport:{width,height:890}});
      await page.goto(url);
      await page.locator('#scan').click({timeout:5000});
      await page.locator('#aligned').check();
      await page.locator('#zero').click();
      await page.locator('#phase').getByText('已记录软件零点').waitFor({timeout:4000});
      await page.locator('#preview').click();
      await page.locator('#phase').getByText('预览 · 无输出').waitFor({timeout:4000});
      assert.equal(await page.locator('tbody tr').count(),6);
      assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),true);
      await page.screenshot({path:path.resolve(__dirname,'../../../mockway-gravity-'+width+'.png'),fullPage:true});
      await page.locator('#start').click();
      await page.locator('#phase').getByText("模拟计算中").waitFor({timeout:4000});
      await page.waitForTimeout(1350);
      assert.equal(await page.locator('#phase').textContent(),"模拟计算中");
      await page.locator('#stop').click();
      await page.locator('#phase').getByText("已停止").waitFor({timeout:4000});
      console.log("PASS: UI",width);
      await page.close();
    }
  }finally{
    if(browser)await browser.close();
    py.kill();
  }
})().catch(e=>{console.error(e);process.exitCode=1});
