import {test,expect} from '@playwright/test';

for(const notice of ['预览名额已满，正在等待空闲名额。','预览连接中断，正在重试。','此设备的预览已被断开，点击恢复预览后重新连接。'])
test(`camera connection status reports preview failure: ${notice}`,async({page})=>{
  const idle={status:'idle',active:false,owned:false};
  const state={target:'robot',assembly:'g1',reference_source:'retarget',
    modules:{retarget:idle,planner:idle,camera:{status:'running',active:true,owned:true,
      instance_id:'camera-one',viewer_proxy_url:'/viewers/camera/'},wbc:idle,collection:idle},
    collections_root:'/tmp/capture',sessions:[],collection:{}};
  await page.route('**/api/**',route=>route.fulfill({json:route.request().url().endsWith('/api/status')?state:[]}));
  await page.route('**/viewers/camera/',route=>route.fulfill({contentType:'text/html',
    body:`<html><body><img id="camera"><div id="stats">WAITING</div><div id="notice">${notice}</div><button id="retry">重试预览</button></body></html>`}));
  await page.goto('/');
  await page.getByLabel('主画面来源').selectOption('camera');
  await expect(page.locator('.viewer-connection')).toContainText([notice]);
  await expect(page.getByText('相机正在等待新图像。',{exact:true})).toHaveCount(0);
});

for(const view of ['collection','modules'])test(`Reference viewer stays connected across mode changes (${view})`,async({page})=>{
  const reference={status:'running',active:true,owned:true,instance_id:'reference-one',pid:100,
    viewer_proxy_url:'/viewers/reference/'};
  const state:any={target:'robot',assembly:'g1',reference_source:'retarget',
    reference_status:{mode:'retarget',requested_mode:'retarget'},
    planner_config:'custom.yaml',planner_configs:['custom.yaml'],
    modules:{retarget:{...reference},planner:{...reference},camera:{status:'idle',active:false,owned:false},
      wbc:{status:'idle',active:false,owned:false},collection:{status:'idle',active:false,owned:false}},
    collections_root:'/tmp/capture',sessions:[],collection:{}};
  let loads=0;
  await page.route('**/api/**',async route=>{
    expect(route.request().method()).toBe('GET');
    await route.fulfill({json:new URL(route.request().url()).pathname==='/api/status'?state:[]});
  });
  await page.route('**/viewers/reference/',route=>{
    loads++;
    return route.fulfill({contentType:'text/html',body:'<html><body><canvas width="300" height="200"></canvas><span class="tabler-icon-cloud-check">Connected</span></body></html>'});
  });
  await page.goto('/');
  if(view==='modules')await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'模块',exact:true}).click();
  const iframe=page.locator('iframe[title="Reference Motion 可视化"]');
  await expect(iframe).toBeVisible();
  await expect(page.frameLocator('iframe[title="Reference Motion 可视化"]').locator('canvas')).toBeVisible();
  const original=await iframe.elementHandle();
  const token='camera-pose-preserved';
  await iframe.evaluate((element,value)=>{(element as HTMLIFrameElement).contentDocument!.body.dataset.camera=value;},token);
  const initialLoads=loads;
  for(const mode of ['planner','retarget','planner']){
    state.reference_source=mode;
    state.reference_status={mode,requested_mode:mode};
    await expect(page.getByLabel('参考方式',{exact:true})).toHaveValue(mode);
    expect(await original!.evaluate(element=>element.isConnected)).toBe(true);
    expect(await iframe.evaluate(element=>(element as HTMLIFrameElement).contentDocument!.body.dataset.camera)).toBe(token);
    expect(loads).toBe(initialLoads);
  }
  await page.getByRole('button',{name:'重新载入 Reference Motion',exact:true}).click();
  await expect.poll(()=>loads).toBe(initialLoads+1);
  expect(await original!.evaluate(element=>element.isConnected)).toBe(false);
  const beforeRestart=await iframe.elementHandle();
  for(const mode of ['retarget','planner'])state.modules[mode].instance_id='reference-two';
  await expect.poll(()=>loads).toBe(initialLoads+2);
  expect(await beforeRestart!.evaluate(element=>element.isConnected)).toBe(false);
});

test('mode changes preserve the selected preview windows',async({page})=>{
  const reference={status:'running',active:true,owned:true,instance_id:'reference-one',viewer_proxy_url:'/viewers/reference/'};
  const state:any={target:'robot',assembly:'g1',reference_source:'retarget',reference_status:{mode:'retarget'},
    modules:{retarget:{...reference},planner:{...reference},camera:{...reference,instance_id:'camera-one',viewer_proxy_url:'/viewers/camera/'},
      wbc:{status:'idle',active:false},collection:{status:'idle',active:false}},
    collections_root:'/tmp/capture',sessions:[],collection:{}};
  await page.route('**/api/**',route=>route.fulfill({json:route.request().url().endsWith('/api/status')?state:[]}));
  await page.route('**/viewers/**',route=>route.fulfill({contentType:'text/html',body:'<html><body><canvas width="300" height="200"></canvas><span class="tabler-icon-cloud-check">Connected</span></body></html>'}));
  await page.goto('/');
  await page.getByLabel('主画面来源').selectOption('camera');
  await page.getByLabel('副画面来源').selectOption('reference');
  const camera=await page.locator('iframe[title="相机预览 可视化"]').elementHandle();
  const referenceFrame=await page.locator('iframe[title="Reference Motion 可视化"]').elementHandle();
  state.reference_source='planner';state.reference_status.mode='planner';
  await expect(page.getByLabel('参考方式',{exact:true})).toHaveValue('planner');
  await expect(page.getByLabel('主画面来源')).toHaveValue('camera');
  await expect(page.getByLabel('副画面来源')).toHaveValue('reference');
  expect(await camera!.evaluate(element=>element.isConnected)).toBe(true);
  expect(await referenceFrame!.evaluate(element=>element.isConnected)).toBe(true);
});
