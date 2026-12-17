// Run against a fresh temporary workspace created with --preset demo: NODE_PATH=/path/to/node_modules node ros_studio/tests/browser.cjs
const {chromium}=require('playwright');
const assert=require('node:assert/strict');
(async()=>{
 const browser=await chromium.launch({headless:true});
 const page=await browser.newPage({viewport:{width:1500,height:1000},bypassCSP:true});
 const errors=[];page.on('pageerror',e=>errors.push(e.message));
 page.on('dialog',d=>d.accept());
 try{
  await page.goto(process.env.STUDIO_URL||'http://127.0.0.1:8876');
  await page.waitForSelector('.block');
  assert.equal(await page.locator('.block').count(),3);
  assert.equal(await page.locator('.wire').count(),2);
  await page.locator('#inspector input[type=number]').fill('0.25');
  await page.locator('#save').click();
  await page.waitForFunction(()=>document.querySelector('#saved').textContent.includes('r1'));
  await page.locator('#run-all').click();
  await page.waitForFunction(()=>document.querySelector('#runtime-summary').textContent==='2 components running');
  await page.locator('#watch').click();
  await page.waitForFunction(()=>document.querySelector('#topic-output').textContent.includes('Hello from ROS Studio'),{timeout:15000});
  await page.locator('#discover').click();
  await page.waitForFunction(()=>[...document.querySelectorAll('#discovered-topics option')].some(x=>x.value==='/chatter'),{timeout:15000});
  await page.locator('#stop-all').click();
  await page.waitForFunction(()=>document.querySelector('#runtime-summary').textContent==='0 components running');
  await page.locator('#unwatch').click();
  await page.locator('[data-kind=service]').click();
  assert.equal(await page.locator('.block').count(),4);
  await page.getByRole('button',{name:'Remove component',exact:true}).click();
  assert.equal(await page.locator('.block').count(),3);
  await page.locator('[data-kind=node]').click();
  await page.locator('#inspector input').first().fill('custom_test');
  await page.locator('#inspector input').first().press('Tab');
  await page.locator('.port-row').click();
  await page.locator('.block[data-id=chatter]').click();
  assert.equal(await page.locator('.wire').count(),3);
  await page.locator('#save').click();
  await page.waitForFunction(()=>document.querySelector('#saved').textContent.startsWith('Saved'));
  await page.locator('[data-view=dependencies]').click();
  await page.locator('#dependency-file').setInputFiles({name:'helpers.py',mimeType:'text/x-python',buffer:Buffer.from('VALUE = 42\n')});
  await page.waitForSelector('.dep-card');
  assert.match(await page.locator('.dep-card').innerText(),/import helpers/);
  await page.locator('[data-view=graph]').click();
  await page.locator('#fit').click();
  await page.locator('.block[data-id=talker]').click();
  // Script history/events are mocked for chat rendering; actual protocol is tested separately.
  await page.route('**/api/session',route=>route.fulfill({json:{component:'talker',thread_id:'browser-test-thread',cwd:'/tmp/test'}}));
  await page.route('**/api/chat/history?*',route=>route.fulfill({json:{data:[{id:'a',type:'agentMessage',text:'I can implement this node.'},{id:'u',type:'userMessage',content:[{type:'text',text:'Create my node'}]}],nextCursor:null}}));
  await page.route('**/api/chat/events?*',route=>route.fulfill({json:{events:[],requests:[],cursor:0}}));
  await page.locator('#create-session').click();
  await page.waitForSelector('.message.assistant');
  assert.match(await page.locator('#chat-history').innerText(),/Create my node/);
  await page.screenshot({path:'/tmp/ros-studio-desktop.png',fullPage:true});
  await page.setViewportSize({width:800,height:1100});
  await page.screenshot({path:'/tmp/ros-studio-narrow.png',fullPage:true});
  assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=window.innerWidth),true);
  assert.deepEqual(errors,[]);
  console.log('Browser PASS: graph edits/wiring, parameters, save, ROS start/stop, discovery/echo, dependency upload, chat history, responsive layout; no JS errors.');
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exit(1);});
