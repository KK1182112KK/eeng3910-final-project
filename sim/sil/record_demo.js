const { chromium } = require('/opt/node-tools/node_modules/playwright');
(async () => {
  const b = await chromium.launch();
  const ctx = await b.newContext({ viewport:{width:1280,height:900}, httpCredentials:{username:'user',password:'eeng3910'},
    recordVideo:{dir:'raw', size:{width:1280,height:900}} });
  const p = await ctx.newPage();
  await p.goto('http://127.0.0.1:8080/');
  await p.waitForTimeout(1500);
  const cap = async (t) => { await p.evaluate((t)=>{let d=document.getElementById('capx');
    if(!d){d=document.createElement('div');d.id='capx';d.style.cssText='position:fixed;left:50%;bottom:24px;transform:translateX(-50%);background:rgba(10,20,40,.92);color:#fff;font:600 22px Inter,Arial,sans-serif;padding:12px 22px;border-radius:10px;z-index:9999;max-width:1100px;text-align:center;border:2px solid #F28C28';document.body.appendChild(d);}
    d.textContent=t;}, t); };
  const click = async (sel) => { const el = p.locator(sel).first(); await el.scrollIntoViewIfNeeded(); await el.hover(); await p.waitForTimeout(300); await el.click(); };
  const W = (ms)=>p.waitForTimeout(ms);
  await cap('Software-in-the-loop: the real firmware core (fp_core.c) on a virtual Nucleo. Circuits and ADC are modelled.'); await W(5000);
  await cap('1. Power-up: every channel starts OFF'); await W(3000);
  await cap('2. DC1 and DC2 ON: each channel measured separately');
  await click('#on-DC1'); await W(800); await click('#on-DC2'); await W(4500);
  await cap('3. DC1 OFF, DC2 stays ON'); await click('#c-DC1 .btns button:nth-child(2)'); await W(4500);
  await cap('4. DC1 ON, then short the load: current exceeds the 5 mA limit');
  await click('#on-DC1'); await W(2500); await click('#sim-DC1 button:nth-child(2)'); await W(5000);
  await cap('DC1 tripped and latched in FAULT; DC2 unaffected'); await W(4000);
  await cap('5. ON is refused while latched'); await p.evaluate(()=>send('SET,DC1,ON')); await W(3500);
  await cap('Remove the short, RESET (goes to OFF), then ON again');
  await click('#sim-DC1 button:nth-child(3)'); await W(1200); await click('#rs-DC1'); await W(2000); await click('#on-DC1'); await W(4000);
  await cap('6. AC1: 120 V rms, current lags 20.7 deg, power factor 0.94');
  await click('#on-AC1'); await W(6000);
  await cap('AC1 amplitude raised: overload, AC1 trips'); await click('#sim-AC1 button:nth-child(3)'); await W(6000);
  await cap('7. AC2 model load ON, then 1.5 A overload'); await click('#on-AC2'); await W(3000);
  await click('#sim-AC2 button:nth-child(3)'); await W(5000);
  await cap('8. ALL OFF: every channel switched off at once'); await click('#alloff'); await W(4500);
  await cap('Event log records every trip, refusal and command'); await p.locator('#log').scrollIntoViewIfNeeded(); await W(5000);
  await p.screenshot({path:'final.png'});
  await ctx.close(); await b.close();
})();
