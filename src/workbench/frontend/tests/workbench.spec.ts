import { test,expect } from '@playwright/test';

async function fillTask(page:import('@playwright/test').Page, task='test_capture'){
  await page.getByLabel('任务名 task').fill(task);
  await page.getByLabel('任务指令 instruction').fill('Pick up the towel.');
}
const captureDate=()=>new Date().toLocaleDateString('sv-SE',{timeZone:'Asia/Shanghai'}).replaceAll('-','');
const snapshot=()=>({robot:'g1',robots:{g1:'G1'},hand_options:{g1:'无',g1_revo2:'Revo2'},assembly:'g1_revo2',assemblies:{g1_revo2:'G1 + Revo2',g1:'G1'},
  capabilities:{pico_guide:true,hands:true},modules:{retarget:{status:'external',active:true,owned:false},wbc:{status:'external',active:true,owned:false},collection:{status:'running',active:true,owned:true,instance_id:'collector-one'}},collections_root:'/data/teleoperation_data/raw',sessions:['demo'],collection:{output:'/data/teleoperation_data/raw/demo',phase:'collecting',controllable:true,status:{state:'idle',episode_index:0,attempt_id:null as string|null,saved_count:0,num_episodes:50,elapsed_s:0},episodes:[] as object[]}});

test('sidebar stays quiet on initial load, disconnect and reconnect',async({page})=>{
  const state=snapshot();
  let online=false;
  await page.route('**/api/**',route=>online?route.fulfill({json:state}):route.abort());
  await page.goto('/');
  const sidebar=page.getByRole('complementary',{name:'任务与配置'});
  const start=page.getByRole('button',{name:'开始本段',exact:true});
  for(const connected of [false,true,false,true]){
    online=connected;
    await expect(page.getByRole('img',{name:connected?'已连接':'连接中',exact:true})).toBeVisible();
    await expect(start).toBeEnabled({enabled:connected});
    await expect(sidebar).not.toContainText('等待工作台连接');
    await expect(sidebar.locator('[role=alert], .notice, .banner, .warning-text, .hint, .preflight')).toHaveCount(0);
  }
});

test('home Retarget starts on click with the configured height',async({page})=>{
  const state=snapshot();
  state.modules.retarget={status:'idle',active:false,owned:false};
  const starts:any[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(route.request().method()==='POST'){
      expect(path).toBe('/api/tasks/retarget/start');
      starts.push(route.request().postDataJSON());
      state.modules.retarget={status:'starting',active:true,owned:true};
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const start=page.getByRole('button',{name:'运行 Reference Motion',exact:true});
  await expect(start).toBeEnabled();
  expect(starts).toHaveLength(0);
  await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
  await page.getByRole('spinbutton',{name:'Retarget 启动身高（米）'}).fill('1.82');
  await page.getByRole('button',{name:'保存设置',exact:true}).click();
  await start.click();
  await expect(start).toHaveCount(0);
  expect(starts).toHaveLength(1);
  expect(starts[0].height).toBe(1.82);
  expect(starts[0].request_id).toBeTruthy();
});

test('episode controls work without health monitoring and retain saved history',async({page})=>{
  const state:any=snapshot();const actions:any[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/status'){await route.fulfill({json:state});return;}
    if(path.startsWith('/api/episodes/')){
      const body=route.request().postDataJSON();actions.push({path,body});
      if(path.endsWith('/start')){state.collection.status.state='record';state.collection.status.attempt_id='.episode_0.test.tmp';}
      if(path.endsWith('/save')){state.collection.status.state='idle';state.collection.status.saved_count=1;state.collection.status.episode_index=1;state.collection.status.attempt_id=null;state.collection.episodes=[{name:'episode_000000',duration_s:3,phase:'pending_validation',invalid:true,complete:false}];}
      await route.fulfill({json:{ok:true,status:state.collection.status}});return;
    }
    if(route.request().method()!=='GET')throw new Error('Unexpected module launch');
    await route.fulfill({json:[]});
  });
  await page.goto('/');
  await expect(page.getByRole('heading',{name:'当前任务'})).toBeVisible();
  await expect(page.getByRole('region',{name:'本次采集'}).getByRole('button',{name:'结束采集'})).toHaveCount(0);
  await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'模块',exact:true}).click();
  await expect(page.getByRole('button',{name:'停止 Reference Motion',exact:true}).first()).toBeDisabled();
  await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'采集',exact:true}).click();
  await page.getByRole('button',{name:'开始本段',exact:true}).click();
  await expect(page.getByRole('button',{name:'停止并保存'})).toBeEnabled();
  state.collection.health={unix_ns:0,required_issues:{'/hand/left/state':['stale_reception']},required_data_failed:true};
  await expect(page.getByText('1 路必需数据异常')).toHaveCount(0);
  await expect(page.getByRole('button',{name:'停止并保存'})).toBeEnabled();
  await page.getByRole('button',{name:'停止并保存'}).click();
  expect(actions[1].body.attempt_id).toBe('.episode_0.test.tmp');
  await expect(page.getByText('数据有异常')).toBeVisible();
  await expect(page.getByRole('button',{name:'开始本段',exact:true})).toBeEnabled();
  await page.screenshot({path:test.info().outputPath('ui-desktop.png'),fullPage:true});
  await page.setViewportSize({width:390,height:844});
  expect(await page.evaluate(()=>document.documentElement.scrollWidth<=window.innerWidth)).toBeTruthy();
  await page.screenshot({path:test.info().outputPath('ui-mobile.png'),fullPage:true});
});

test('uncertain requests retry with the same identity',async({page})=>{
  const state=snapshot();let calls=0;const ids:string[]=[];
  await page.route('**/api/status',route=>route.fulfill({json:state}));
  await page.route('**/api/episodes/start',async route=>{
    ids.push(route.request().postDataJSON().request_id);calls++;
    if(calls===1){await route.abort();return;}
    await route.fulfill({json:{ok:true}});
  });
  await page.goto('/');
  await page.getByRole('button',{name:'开始本段',exact:true}).click();
  await expect(page.getByRole('button',{name:'重试请求'})).toBeVisible();
  await expect(page.getByRole('button',{name:'停止流程',exact:true})).toBeDisabled();
  await page.getByRole('button',{name:'重试请求'}).click();
  expect(ids).toHaveLength(2);expect(ids[0]).toBe(ids[1]);
});


test('full operator guide stays identical across targets, modes and policy capabilities',async({page})=>{
  let state=snapshot();
  await page.route('**/api/**',route=>route.fulfill({json:state}));
  const guide=page.locator('.operator-guide');
  let original:string|undefined;
  for(const variant of [
    {target:'robot',policy:{states:{walk:{role:'velocity'}}}},
    {target:'simulator',reference_mode:'retarget'},
    {reference_mode:'retarget+planner'},
    {reference_mode:'vla'},
    {reference_mode:'vla',capabilities:{vla_settings:false}},
    {capabilities:{pico_guide:false}},
  ]){
    state=Object.assign(snapshot(),variant);
    await page.goto('/');
    await expect(page.getByRole('img',{name:'已连接',exact:true})).toBeVisible();
    await page.getByRole('button',{name:'说明',exact:true}).click();
    await expect(guide.getByRole('heading',{name:'准备设备'})).toBeVisible();
    await expect(guide.getByRole('heading',{name:'采集流程'})).toBeVisible();
    await expect(guide.getByRole('heading',{name:'VR 按键速查'})).toBeVisible();
    await expect(guide.getByRole('table').getByText('Y + B',{exact:true})).toBeVisible();
    await expect(guide.getByText('左右食指 Trigger',{exact:true})).toBeVisible();
    original??=await guide.innerText();
    expect(await guide.innerText()).toBe(original);
  }
  for(const [locale,grip,reset,description] of [
    ['zh-CN','右 Grip','双 Grip + X','重置人体并重新估计身高'],
    ['en','Right grip','Both grips + X','Reset human tracking and re-estimate height'],
  ]){
    await page.locator('.language-picker select').selectOption(locale);
    const tracking=guide.locator('.guide-tracking');
    for(const [key,mode] of [['X','Retarget'],['Y','Planner'],['B','Hybrid'],['A','Inference']]){
      await expect(guide.getByRole('row').filter({hasText:grip+' + '+key})).toContainText(mode);
      await expect(tracking.getByRole('listitem').filter({hasText:grip+' + '+key})).toContainText(mode);
    }
    await expect(guide.getByRole('row').filter({hasText:reset})).toContainText(description);
    const steps=guide.locator('.guide-calibration-steps > li');
    const zh=locale==='zh-CN';
    await expect(steps.nth(0).locator('strong')).toContainText(zh?'双脚并拢，不要分开':'Keep your feet together');
    const toolkit=steps.nth(0).locator('.guide-toolkit');
    await expect(toolkit).toContainText(zh?'无需勾选 Head':'leave Head unchecked');
    for(const field of ['PC Service','Controller','Full-body','Send','WORKING'])await expect(toolkit).toContainText(field);
    await expect(steps.nth(1).locator('img, kbd')).toHaveCount(0);
    await expect(steps.nth(1)).toContainText(zh?'确认并启动':'Confirm and start');
    await expect(steps.nth(1)).toContainText(zh?'续采已有文件夹':'Resume existing session');
    await expect(steps.nth(1)).toContainText(zh?'不录相机':'No cameras');
    await expect(steps.nth(2)).toContainText(zh?'参考跟踪':'Tracking');
    const paths=tracking.getByRole('list').first().getByRole('listitem');
    await expect(paths).toHaveCount(2);
    await expect(paths.nth(0)).toContainText(zh?'有独立的速度控制策略':'With a separate velocity policy');
    await expect(paths.nth(0)).toContainText(/Y \+ B.*A \+ B/);
    await expect(paths.nth(1)).toContainText(zh?'没有独立的速度控制策略':'Without a separate velocity policy');
    await expect(paths.nth(1)).toContainText(zh?'直接按 A + B':'press A + B');
    await expect(steps.nth(3)).toContainText(zh?'等待开始':'Ready');
    await expect(steps.nth(3)).toContainText(zh?'确认删除':'Confirm deletion');
    await expect(steps.nth(4)).toContainText(zh?'片段库':'Episodes');
    await expect(steps).toHaveCount(8);
    await expect(steps.nth(5)).toContainText(zh?'批量校验':'Verify all');
    await expect(steps.nth(5)).toContainText(zh?'信号校验通过':'Verified');
    for(const field of ['LeRobot','15 Hz','Prompt',zh?'目标目录':'Destination',zh?'开始转换':'Start conversion']){
      await expect(steps.nth(6)).toContainText(field);
    }
    await expect(steps.nth(7)).toContainText(zh?'后台运行':'Run in background');
    await expect(steps.nth(7)).toContainText('conversion_report.json');
    await expect(steps.nth(7)).toContainText(zh?'模块 → 转换 → 运行状态':'Modules → Convert → Status');
    await expect(guide).not.toContainText('$t(');
    await page.getByRole('link',{name:zh?'校验与转换':'Verify and convert'}).click();
    await expect(guide.locator('#guide-dataset')).toBeInViewport();
    await expect(guide.getByRole('table').locator('tbody')).toHaveCount(4);
    await page.setViewportSize({width:390,height:844});
    expect(await guide.evaluate(el=>el.scrollWidth<=el.clientWidth)).toBeTruthy();
    await page.setViewportSize({width:1280,height:960});
  }
});

test('navigation, module details, operator guide and home viewers',async({page})=>{
  const state:any=snapshot();
  state.modules.retarget.viewer_proxy_url='/viewers/reference/';
  state.modules.retarget.command=['scripts/reference.sh','--initial-mode','retarget'];
  state.modules.camera={status:'idle',active:false,owned:false};
  const mutations:string[]=[];
  await page.route('**/api/**',async route=>{
    if(route.request().method()!=='GET')mutations.push(route.request().url());
    await route.fulfill({json:route.request().url().endsWith('/api/status')?state:[]});
  });
  await page.route('**/viewers/reference/',route=>route.fulfill({contentType:'text/html',body:'<html><body><canvas width="300" height="200"></canvas><span class="tabler-icon-cloud-check">Connected</span></body></html>'}));
  await page.goto('/');
  await expect(page.frameLocator('iframe[title="Reference Motion 可视化"]').locator('canvas')).toBeVisible();
  await expect(page.getByRole('button',{name:'运行 相机预览'})).toBeVisible();
  const nav=page.getByRole('navigation',{name:'工作台导航'});
  await nav.getByRole('button',{name:'模块',exact:true}).click();
  await expect(page.getByRole('region',{name:'运行模块'})).toBeVisible();
  await page.getByRole('tab',{name:'启动命令'}).click();
  await expect(page.locator('pre')).toContainText('--initial-mode retarget');
  await page.getByRole('button',{name:'查看 控制器'}).click();
  await expect(page.getByRole('tab',{name:'可视化'})).toHaveCount(0);
  const help=nav.getByRole('button',{name:'说明',exact:true});
  await help.click();
  await expect(help).toHaveAttribute('aria-pressed','true');
  await expect(page.getByRole('heading',{name:'VR 按键速查'})).toBeVisible();
  await expect(page.getByText('校准并连接 PICO',{exact:true})).toBeVisible();
  await expect(page.getByText('追踪器绑在两侧脚踝',{exact:false})).toBeVisible();
  const pictures=page.locator('.guide-image');
  await expect(pictures).toHaveCount(5);
  for(const file of ['controller-buttons','controller-hold','tracker-wear','tracker-app','xrobotoolkit']){
    const link=pictures.locator('a[href="/assets/guide/pico/'+file+'.svg"]');
    await expect(link).toHaveAttribute('target','_blank');
    await expect(link.locator('img')).toHaveAttribute('src','/assets/guide/pico/'+file+'.svg');
    await expect.poll(()=>link.locator('img').evaluate(img=>(img as HTMLImageElement).naturalWidth)).toBeGreaterThan(0);
  }
  await expect(page.getByRole('row').filter({hasText:'双 Grip + Y'}).getByText('重新校准地面。')).toBeVisible();
  await page.screenshot({path:test.info().outputPath('restored-guide.png'),fullPage:true});
  const calibration=page.locator('.guide-calibration-steps .guide-pictures');
  for(const width of [1280,390]){
    await page.setViewportSize({width,height:960});
    const [wear,app]=await calibration.locator('img').evaluateAll(images=>images.map(img=>img.getBoundingClientRect().toJSON()));
    expect(wear.height).toBeGreaterThan(0);
    expect(Math.abs(wear.height-app.height)).toBeLessThan(1);
    if(width===1280)expect(wear.top).toBe(app.top);
    else expect(app.top).toBeGreaterThan(wear.bottom);
    await calibration.screenshot({path:test.info().outputPath('calibration-'+width+'.png')});
    await page.locator('.guide-toolkit').screenshot({path:test.info().outputPath('toolkit-'+width+'.png')});
  }
  await page.setViewportSize({width:1280,height:960});
  for(const label of ['Reference Motion','控制器']){
    await page.locator('.operator-guide').getByRole('button',{name:'查看 '+label}).click();
    await expect(page.locator('.module-detail-heading h2')).toHaveText(label);
    await help.click();
  }
  await help.click();
  await expect(help).toHaveAttribute('aria-pressed','false');
  await expect(page.getByRole('heading',{name:'VR 按键速查'})).toBeHidden();
  await expect(page.getByRole('button',{name:'运行 相机预览'})).toBeVisible();
  for(const title of ['说明','模块','采集']){
    await page.setViewportSize({width:390,height:844});
    await nav.getByRole('button',{name:title,exact:true}).click();
    expect(await page.evaluate(()=>document.documentElement.scrollWidth<=window.innerWidth)).toBeTruthy();
  }
  expect(mutations).toEqual([]);
});


for(const existing of [false,true]){
  test(`start all orders missing modules and prepares collection (existing=${existing})`,async({page})=>{
    const state:any=snapshot();
    state.modules.smpl={status:'idle',active:false,owned:false};
    for(const task of ['retarget','camera','wbc','collection'])state.modules[task]={status:'idle',active:false,owned:false};
    if(existing){
      state.modules.retarget={status:'external',active:true,owned:false,command:['scripts/reference.sh','--actual-human-height','1.68']};
      state.modules.camera={status:'running',active:true,owned:true};
    }
    const starts:{task:string;body:any}[]=[];
    await page.route('**/api/**',async route=>{
      const path=new URL(route.request().url()).pathname;
      if(path==='/api/tasks/wbc/readiness'){await route.fulfill({json:{ready:true}});return;}
      if(path==='/api/directories'){await route.fulfill({json:{path:state.collections_root+'/demo',parent:state.collections_root,project:'/project',home:'/home/user',writable:true,empty:false,is_collection:true,dirs:[]}});return;}
      if(route.request().method()==='POST'){
        expect(path).toMatch(/^\/api\/tasks\/(retarget|camera|wbc|collection)\/start$/);
        const task=path.split('/')[3];
        starts.push({task,body:route.request().postDataJSON()});
        state.modules[task]={status:'running',active:true,owned:true};
      }
      await route.fulfill({json:path==='/api/status'?state:{ok:true}});
    });
    await page.goto('/');
    await page.getByRole('button',{name:'启动流程',exact:true}).click();
    const settings=page.getByRole('dialog',{name:'启动采集流程'});
    const height=settings.getByRole('spinbutton',{name:'Retarget 启动身高（米）'});
    await expect(height).toBeEnabled();
    if(existing)await expect(page.getByText(/当前生效身高：1.68 米/)).toBeVisible();
    await height.fill('1.82');
    await settings.getByRole('spinbutton',{name:'目标录制段数'}).fill('23');
    if(existing){
      await settings.getByRole('checkbox',{name:'续采已有文件夹'}).check();
      await settings.getByRole('button',{name:'选择采集保存目录'}).click();
      await expect(page.getByRole('dialog',{name:'选择工作站文件夹'})).toBeVisible();
      await page.getByRole('button',{name:'选择此文件夹',exact:true}).click();
    } else await fillTask(page,'operator_session');
    expect(starts).toHaveLength(0);
    await settings.getByRole('button',{name:'确认并启动',exact:true}).click();
    await expect(page.getByRole('button',{name:'流程已启动',exact:true})).toBeDisabled();
    expect(starts.map(s=>s.task)).toEqual(existing?['wbc','collection']:['retarget','camera','wbc','collection']);
    if(!existing)expect(starts[0].body.height).toBe(1.82);
    expect(starts.at(-1)?.body.num_episodes).toBe(23);
    expect(starts.at(-1)?.body.session).toBe(existing?'demo':'operator_session_'+captureDate());
    expect(starts.at(-1)?.body.resume).toBe(existing);
    await expect(settings).toHaveCount(0);
  });
}

for(const failure of ['request','process']){
  test(`start all stops on ${failure} failure without starting later modules`,async({page})=>{
    const state:any=snapshot();
    for(const task of ['retarget','camera','wbc','collection'])state.modules[task]={status:'idle',active:false,owned:false};
    const starts:string[]=[];
    await page.route('**/api/**',async route=>{
      const path=new URL(route.request().url()).pathname;
      if(path==='/api/collection/history'){
        const output=new URL(route.request().url()).searchParams.get('path');
        return route.fulfill({json:{output,episodes:[]}});
      }
      if(route.request().method()==='POST'){
        const task=path.split('/')[3];starts.push(task);
        if(failure==='request'){await route.fulfill({status:409,json:{detail:'ROS 检查失败'}});return;}
        state.modules[task]={status:'failed',active:false,owned:false};
      }
      await route.fulfill({json:path==='/api/status'?state:{ok:true}});
    });
    await page.goto('/');
    await page.getByRole('button',{name:'启动流程',exact:true}).click();
    await fillTask(page);
  await page.getByRole('button',{name:'确认并启动',exact:true}).click();
    await expect(page.getByRole('alert')).toContainText('一键启动在 Reference Motion 处停止');
    expect(starts).toEqual(['retarget']);
    await expect(page.getByRole('button',{name:'启动流程',exact:true})).toBeEnabled();
  });
}

test('height can be cleared and edited while Retarget runs, applies only on next launch',async({page})=>{
  const state:any=snapshot();
  state.modules.retarget.command=['scripts/reference.sh','--actual-human-height','1.68'];
  state.modules.camera={status:'idle',active:false,owned:false};
  const starts:any[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(route.request().method()==='POST'){
      expect(path).toBe('/api/tasks/retarget/start');starts.push(route.request().postDataJSON());
      state.modules.retarget={status:'running',active:true,owned:true,command:['scripts/reference.sh','--actual-human-height',String(starts[0].height)]};
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
  const height=page.getByRole('spinbutton',{name:'Retarget 启动身高（米）'});
  await expect(height).toBeEnabled();
  await height.fill('');await expect(height).toHaveValue('');
  await expect(page.getByRole('button',{name:'保存设置',exact:true})).toBeEnabled();
  await height.fill('0.5');
  await expect(page.getByRole('button',{name:'保存设置',exact:true})).toBeDisabled();
  await height.fill('1.82');
  await expect(page.getByText(/当前生效身高：1.68 米/)).toBeVisible();
  expect(starts).toHaveLength(0);
  await page.getByRole('button',{name:'保存设置',exact:true}).click();
  state.modules.retarget={status:'stopped',active:false,owned:false};
  await page.getByRole('button',{name:'运行 Reference Motion',exact:true}).click();
  await expect.poll(()=>starts.length).toBe(1);
  expect(starts[0].height).toBe(1.82);
  await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
  await expect(page.getByText(/当前生效身高：1.82 米/)).toBeVisible();

});

test('module status shows only running or not running across list, detail and preview',async({page})=>{
  const state:any=snapshot();
  state.modules.retarget={status:'running',active:true,owned:true};
  state.modules.wbc={status:'starting',active:true,owned:true};
  state.modules.camera={status:'failed',active:false,owned:false};
  state.modules.collection={status:'lost',active:false,owned:false};
  const mutations:string[]=[];
  await page.route('**/api/**',async route=>{
    if(route.request().method()!=='GET')mutations.push(new URL(route.request().url()).pathname);
    await route.fulfill({json:route.request().url().endsWith('/api/status')?state:[]});
  });
  await page.goto('/');
  await expect(page.locator('.home-modules .badge').first()).toHaveCSS('color','rgb(8, 121, 81)');
  await expect(page.locator('.viewer-heading .badge').first()).toHaveCSS('color','rgb(8, 121, 81)');
  await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'模块',exact:true}).click();
  const badges=page.locator('.module-list .badge');
  await expect(badges.nth(0)).toHaveText('运行中');
  await expect(badges.nth(0)).toHaveCSS('color','rgb(8, 121, 81)');
  await expect(badges.nth(1)).toHaveText('运行中');
  await expect(page.locator('.module-list').getByRole('button',{name:'运行 控制器'})).toHaveAttribute('aria-busy','true');
  for(const index of [2,3]){
    await expect(badges.nth(index)).toHaveText('未运行');
    await expect(badges.nth(index)).toHaveCSS('background-color','rgb(238, 238, 240)');
  }
  await expect(page.locator('.module-detail-heading .badge')).toHaveCSS('color','rgb(8, 121, 81)');
  await expect(page.locator('.module-detail-heading').getByRole('button',{name:'运行 Reference Motion',exact:true})).toBeDisabled();
  await page.screenshot({path:test.info().outputPath('modules-status-desktop.png'),fullPage:true});
  state.modules.retarget={status:'stopped',active:false,owned:false};
  await expect(badges.nth(0)).toHaveText('未运行');
  await expect(page.locator('.module-detail-heading .badge')).toHaveText('未运行');
  await expect(page.locator('.viewer-heading .badge').first()).toHaveText('未运行');
  await expect(badges.nth(0)).toHaveCSS('background-color','rgb(238, 238, 240)');
  state.modules.retarget={status:'external',active:true,owned:false};
  await expect(badges.nth(0)).toHaveText('运行中');
  await expect(badges.nth(0)).toHaveCSS('color','rgb(8, 121, 81)');
  await expect(page.locator('.module-list').getByRole('button',{name:'运行 Reference Motion',exact:true})).toHaveCount(0);
  await expect(page.locator('.module-list').getByRole('button',{name:'停止 Reference Motion',exact:true})).toBeDisabled();
  await page.setViewportSize({width:390,height:844});
  expect(await page.evaluate(()=>document.documentElement.scrollWidth<=window.innerWidth)).toBeTruthy();
  await page.screenshot({path:test.info().outputPath('modules-status-mobile.png'),fullPage:true});
  await page.locator('.language-picker select').selectOption('en');
  await expect(badges.nth(0)).toHaveText('Running');
  await expect(badges.nth(2)).toHaveText('Not running');
  await expect(badges.nth(3)).toHaveText('Not running');
  state.modules.wbc.status='stopping';
  await expect(page.locator('.module-list').getByRole('button',{name:/^Stop /}).nth(1)).toHaveAttribute('aria-busy','true');
  await expect(badges.nth(1)).toHaveText('Running');
  expect(mutations).toEqual(['/api/language']);
});


function runningModules(){
  const state:any=snapshot();
  for(const task of ['collection','wbc','retarget','camera'])state.modules[task]={status:'running',active:true,owned:true,instance_id:`${task}-one`};
  return state;
}

for(const validating of [false,true]){
  test(`stop all waits for collection finalization before modules (validating=${validating})`,async({page})=>{
    const state=runningModules();
    state.collection.status.state='record';state.collection.status.attempt_id='attempt-one';
    if(validating){state.collection.phase='validating';state.collection.controllable=false;}
    const calls:{path:string;body:any}[]=[];
    await page.route('**/api/**',async route=>{
      const path=new URL(route.request().url()).pathname;
      if(route.request().method()==='POST'){
        calls.push({path,body:route.request().postDataJSON()});
        if(path==='/api/episodes/stop'){
          state.collection.phase='validating';state.collection.controllable=false;
        } else {
          const task=path.split('/')[3];
          expect(state.collection.phase).toBe('finished');
          expect(state.modules.collection.active).toBe(false);
          state.modules[task]={...state.modules[task],status:'stopped',active:false,owned:false};
        }
      }
      await route.fulfill({json:path==='/api/status'?state:{ok:true}});
    });
    await page.goto('/');
    await page.getByRole('button',{name:'停止流程',exact:true}).click();
    await expect(page.getByRole('button',{name:'正在结束采集…',exact:true})).toBeDisabled();
    await expect.poll(()=>state.collection.phase).toBe('validating');
    expect(calls.map(c=>c.path)).toEqual(validating?[]:['/api/episodes/stop']);
    if(!validating)expect(calls[0].body).toMatchObject({instance_id:'collection-one',episode_index:0,attempt_id:'attempt-one'});
    state.collection.phase='finished';state.modules.collection={...state.modules.collection,status:'exited',active:false,owned:false};
    await expect(page.getByText('流程已停止，常驻服务和外部进程仍在运行')).toBeVisible();
    expect(calls.map(c=>c.path)).toEqual([...(validating?[]:['/api/episodes/stop']),'/api/tasks/wbc/stop','/api/tasks/retarget/stop','/api/tasks/camera/stop']);
    for(const call of calls)expect(call.body.request_id).toBeTruthy();
    await expect(page.getByRole('button',{name:'停止流程',exact:true})).toBeDisabled();
  });
}

test('stop all preserves external modules and stops only owned instances',async({page})=>{
  const state=runningModules();state.modules.collection.active=false;
  state.modules.retarget={status:'external',active:true,owned:false};
  const calls:string[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(route.request().method()==='POST'){
      calls.push(path);const task=path.split('/')[3];
      expect(route.request().postDataJSON().instance_id).toBe(`${task}-one`);
      state.modules[task]={...state.modules[task],status:'stopped',active:false,owned:false};
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  await page.getByRole('button',{name:'停止流程',exact:true}).click();
  await expect(page.getByText('流程已停止，常驻服务和外部进程仍在运行')).toBeVisible();
  expect(calls).toEqual(['/api/tasks/wbc/stop','/api/tasks/camera/stop']);
  await expect(page.getByText('外部运行模块需在原终端停止：Reference Motion。')).toBeVisible();
  await expect(page.getByRole('button',{name:'停止流程',exact:true})).toBeDisabled();
});

for(const scenario of ['external_collection','rejected_stop','changed_instance','unfinished_collection']){
  test(`stop all preserves later modules on ${scenario}`,async({page})=>{
    const state=runningModules();const calls:string[]=[];
    if(scenario==='external_collection')state.modules.collection={status:'external',active:true,owned:false};
    await page.route('**/api/**',async route=>{
      const path=new URL(route.request().url()).pathname;
      if(route.request().method()==='POST'){
        calls.push(path);
        expect(path).toBe('/api/episodes/stop');
        if(scenario==='rejected_stop'){await route.fulfill({json:{ok:false,error:'保存失败'}});return;}
        if(scenario==='changed_instance')state.modules.collection.instance_id='collection-replaced';
        if(scenario==='unfinished_collection')state.modules.collection={...state.modules.collection,status:'failed',active:false,owned:false};
      }
      await route.fulfill({json:path==='/api/status'?state:{ok:true}});
    });
    await page.goto('/');
    await page.getByRole('button',{name:'停止流程',exact:true}).click();
    await expect(page.getByRole('alert')).toContainText('一键停止在 采集器 处中断');
    const reason={external_collection:'请先在原终端结束采集',rejected_stop:'保存失败',changed_instance:'模块实例已变化',unfinished_collection:'数据收尾未完成'}[scenario];
    await expect(page.getByRole('alert')).toContainText(reason!);
    expect(calls).toEqual(scenario==='external_collection'?[]:['/api/episodes/stop']);
    expect(state.modules.wbc.active).toBe(true);expect(state.modules.retarget.active).toBe(true);
  });
}


for(const active of [false,true]){
  test(`resume restores the actual collection after reload (active=${active})`,async({page})=>{
    const state:any=snapshot();
    const parent='/data/operator/custom';const session='recorded-session';const output=parent+'/'+session;
    state.collection.output=output;state.collection.status.num_episodes=73;
    if(!active){state.modules.collection={status:'exited',active:false,owned:false};state.collection.phase='finished';}
    const validations:any[]=[];
    await page.route('**/api/**',async route=>{
      const url=new URL(route.request().url());
      expect(route.request().method()).toBe('GET');
      if(url.pathname==='/api/collection/validate'){
        const params=Object.fromEntries(url.searchParams);validations.push(params);
        const valid=params.collections_dir===parent&&params.session===session&&params.resume==='true';
        await route.fulfill({status:valid?200:409,json:valid?{output}:{detail:'请选择某次采集的文件夹'}});return;
      }
      await route.fulfill({json:url.pathname==='/api/status'?state:{ok:true}});
    });
    await page.goto('/');
    await expect(page.locator('.task-title button')).toHaveAttribute('title',output);
    await page.reload();
    await expect(page.locator('.task-title button')).toHaveAttribute('title',output);
    if(active){
      state.modules.collection={status:'exited',active:false,owned:false};
      state.collection.phase='finished';
      await expect(page.getByRole('region',{name:'本次采集',exact:true}).getByText('采集已结束',{exact:true})).toBeVisible();
      await expect(page.locator('.task-title button')).toHaveAttribute('title',output);
    }
    await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
    const settings=page.getByRole('dialog',{name:'采集设置',exact:true});
    await expect(settings.getByRole('checkbox',{name:'续采已有文件夹'})).toBeChecked();
    await expect(settings.locator('.directory-field code')).toHaveText(output);
    await expect(settings.getByRole('spinbutton',{name:'目标录制段数'})).toHaveValue('73');
    await settings.getByRole('button',{name:'保存设置',exact:true}).click();
    await expect(settings).toHaveCount(0);
    expect(validations).toEqual([{collections_dir:parent,session,resume:'true'}]);
  });
}

for(const reopen of [false,true]){
  test(`resume retains the selected folder ${reopen?'after reopening settings':'while editing settings'}`,async({page})=>{
    const state:any=snapshot();state.modules.collection={status:'idle',active:false,owned:false};
    const parent='/data/operator';const validations:any[]=[];
    await page.route('**/api/**',async route=>{
      const url=new URL(route.request().url());
      expect(route.request().method()).toBe('GET');
      if(url.pathname==='/api/directories'){
        await route.fulfill({json:{path:parent,parent:'/data',project:'/project',home:'/home/user',writable:true,empty:false,dirs:[]}});return;
      }
      if(url.pathname==='/api/collection/validate')validations.push(Object.fromEntries(url.searchParams));
      await route.fulfill({json:url.pathname==='/api/status'?state:{ok:true}});
    });
    await page.goto('/');
    const open=page.getByRole('button',{name:'选择保存目录',exact:true});
    await open.click();
    const settings=page.getByRole('dialog',{name:'采集设置',exact:true});
    await settings.getByRole('button',{name:'选择采集父目录'}).click();
    await page.getByRole('dialog',{name:'选择工作站文件夹'}).getByRole('button',{name:'选择此文件夹',exact:true}).click();
    await fillTask(page,'existing-session');
    if(reopen){
      await settings.getByRole('button',{name:'保存设置',exact:true}).click();
      await expect(settings).toHaveCount(0);
      await open.click();
    }
    const resume=settings.getByRole('checkbox',{name:'续采已有文件夹'});
    await resume.check();
    await expect(settings.locator('.directory-field code')).toHaveText(parent+'/existing-session_'+captureDate());
    await resume.uncheck();
    await expect(settings.locator('.directory-field code')).toHaveText(parent);
    await expect(settings.getByRole('textbox',{name:'任务名 task'})).toHaveValue('existing-session');
    await resume.check();
    await settings.getByRole('button',{name:'保存设置',exact:true}).click();
    await expect(settings).toHaveCount(0);
    expect(validations.at(-1)).toEqual({collections_dir:parent,session:'existing-session_'+captureDate(),resume:'true'});
    await open.click();
    await expect(resume).toBeChecked();
    await expect(settings.locator('.directory-field code')).toHaveText(parent+'/existing-session_'+captureDate());
  });
}

test('upstream folder dialog selects a resume directory and collector uses the confirmed settings',async({page})=>{
  const state:any=snapshot();state.modules.collection={status:'idle',active:false,owned:false};
  const root=state.collections_root;const chosen=root+'/existing-a';const calls:any[]=[];
  await page.route('**/api/**',async route=>{
    const url=new URL(route.request().url());
    if(url.pathname==='/api/collection/history')return route.fulfill({json:{output:chosen,num_episodes:50,episodes:[{name:'episode_000018',duration_s:1}]}});
    if(url.pathname==='/api/directories'){
      const path=url.searchParams.get('path');
      await route.fulfill({json:{path:path===chosen?chosen:root,parent:path===chosen?root:'/data/teleoperation_data',project:'/project',home:'/home/user',writable:true,empty:false,is_collection:path===chosen,sessions:['existing-a'],dirs:path===chosen?[]:[{name:'existing-a',path:chosen}]}});return;
    }
    if(route.request().method()==='POST'){
      expect(url.pathname).toBe('/api/tasks/collection/start');calls.push(route.request().postDataJSON());
    }
    await route.fulfill({json:url.pathname==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const summary=page.getByRole('region',{name:'本次采集',exact:true});
  await expect(summary.locator('.collection-folder input, .collection-setup input, .path-button')).toHaveCount(0);
  await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
  const settings=page.getByRole('dialog',{name:'采集设置',exact:true});
  const selectedPath=state.collection.output;
  await settings.getByRole('checkbox',{name:'续采已有文件夹'}).check();
  await expect(settings.locator('.directory-field code')).toHaveText(selectedPath!);
  await settings.getByRole('button',{name:'选择采集保存目录'}).click();
  const browser=page.getByRole('dialog',{name:'选择工作站文件夹'});
  await expect(browser.getByRole('button',{name:'选择此文件夹',exact:true})).toBeDisabled();
  await expect(browser.getByText('已有采集',{exact:false})).toBeVisible();
  await browser.getByRole('button',{name:'打开文件夹 existing-a',exact:true}).click();
  await expect(browser.getByLabel('当前文件夹')).toHaveText(chosen);
  await browser.getByRole('button',{name:'选择此文件夹',exact:true}).click();
  await expect(browser).toHaveCount(0);
  await expect(settings).toBeVisible();
  await settings.getByRole('checkbox',{name:'续采已有文件夹'}).uncheck();
  await expect(settings.locator('.directory-field code')).toHaveText(root);
  await expect(settings.getByRole('textbox',{name:'任务名 task'})).toHaveValue('');
  await settings.getByRole('checkbox',{name:'续采已有文件夹'}).check();
  await expect(settings.locator('.directory-field code')).toHaveText(chosen);
  await settings.getByRole('spinbutton',{name:'目标录制段数'}).fill('23');
  await settings.getByRole('button',{name:'保存设置',exact:true}).click();
  await expect(summary.locator('.task-title button')).toHaveAttribute('title',chosen);
  await expect(summary.locator('.task-title button')).toHaveText('existing-a');
  await expect(summary.getByRole('progressbar')).toHaveAttribute('aria-valuenow','1');
  await expect(summary.getByRole('progressbar')).toHaveAttribute('aria-valuemax','23');
  expect(calls).toHaveLength(0);
  await page.getByRole('navigation').getByRole('button',{name:'模块',exact:true}).click();
  await page.getByRole('button',{name:'运行 采集器',exact:true}).first().click();
  await page.getByRole('button',{name:'验证并启动采集',exact:true}).click();
  await expect.poll(()=>calls.length).toBe(1);
  expect(calls[0]).toMatchObject({collections_dir:root,session:'existing-a',num_episodes:23,resume:true});
});

test('folder browser handles errors, creates folders and nested cancel preserves settings',async({page})=>{
  const state:any=snapshot();state.modules.collection={status:'idle',active:false,owned:false};
  const root=state.collections_root;const creations:any[]=[];
  await page.route('**/api/**',async route=>{
    const url=new URL(route.request().url());
    if(url.pathname==='/api/directories'){
      let path=url.searchParams.get('path')||root;
      if(path==='/missing'){await route.fulfill({status:409,json:{detail:'请选择机器人上已存在的目录'}});return;}
      if(route.request().method()==='POST'){creations.push(route.request().postDataJSON());path=root+'/operator';}
      await route.fulfill({json:{path,parent:'/missing',project:'/project',home:'/home/user',writable:true,empty:true,dirs:[]}});return;
    }
    expect(route.request().method()).toBe('GET');await route.fulfill({json:state});
  });
  await page.goto('/');
  // Wait for the saved session to load before opening the settings dialog.
  const original=state.collection.output;
  await expect(page.locator('.task-title button')).toHaveAttribute('title',original);
  await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
  const settings=page.getByRole('dialog',{name:'采集设置',exact:true});
  await settings.getByRole('button',{name:'选择采集父目录'}).click();
  const browser=page.getByRole('dialog',{name:'选择工作站文件夹'});
  await browser.getByRole('button',{name:'上级文件夹',exact:true}).click();
  await expect(browser.getByRole('alert')).toContainText('请选择机器人上已存在的目录');
  await expect(browser.getByRole('button',{name:'选择此文件夹',exact:true})).toBeDisabled();
  await browser.getByRole('button',{name:'取消',exact:true}).click();
  await expect(settings).toBeVisible();
  await settings.getByRole('button',{name:'选择采集父目录'}).click();
  await browser.getByRole('button',{name:'新建文件夹',exact:true}).click();
  await browser.getByRole('textbox',{name:'新文件夹名称'}).fill('operator');
  await browser.getByRole('button',{name:'创建',exact:true}).click();
  await expect(browser.getByRole('button',{name:'operator',exact:true})).toHaveAttribute('aria-pressed','true');
  await expect(browser.getByLabel('当前文件夹')).toHaveText(root);
  expect(creations[0]).toMatchObject({parent:root,name:'operator'});
  await browser.getByRole('button',{name:'选择此文件夹',exact:true}).click();
  await expect(settings.locator('.directory-field code')).toHaveText(root+'/operator');
  await page.screenshot({path:test.info().outputPath('session-dialog-desktop.png')});
  await page.setViewportSize({width:390,height:844});
  await settings.getByRole('button',{name:'选择采集父目录'}).click();
  await expect(browser.getByRole('button',{name:'选择此文件夹',exact:true})).toBeEnabled();
  expect(await browser.evaluate(el=>el.scrollWidth<=el.clientWidth)).toBe(true);
  await page.screenshot({path:test.info().outputPath('directory-dialog-mobile.png')});
  await browser.getByRole('button',{name:'取消',exact:true}).click();
  await settings.getByRole('button',{name:'取消',exact:true}).click();
  await expect(page.locator('.task-title button')).toHaveAttribute('title',original);
});

test('start dialog cancel launches nothing and recording controls stay fixed on every operational page',async({page})=>{
  const state:any=snapshot();state.modules.collection.active=false;
  await page.route('**/api/**',async route=>{expect(route.request().method()).toBe('GET');await route.fulfill({json:state});});
  await page.goto('/');
  await page.getByRole('button',{name:'启动流程',exact:true}).click();
  await page.getByRole('textbox',{name:'任务名 task'}).fill('cancelled');
  await page.getByRole('button',{name:'取消',exact:true}).click();
  await expect(page.locator('.task-title button')).not.toContainText('cancelled');
  for(const width of [1440,390]){
    await page.setViewportSize({width,height:900});
    for(const title of ['采集','模块']){
      await page.getByRole('navigation').getByRole('button',{name:title,exact:true}).click();
      const bar=page.getByRole('contentinfo',{name:'录制控制'});
      await expect(bar).toBeVisible();
      const bounds=await bar.boundingBox();expect(bounds!.y+bounds!.height).toBeLessThanOrEqual(901);
      expect(await page.evaluate(()=>document.documentElement.scrollWidth<=window.innerWidth)).toBe(true);
    }
  }
});

test('one click discards only the current attempt without a dialog',async({page})=>{
  const state:any=snapshot();state.collection.status.state='record';state.collection.status.attempt_id='original';
  const calls:any[]=[];
  await page.route('**/api/**',async route=>{
    if(route.request().method()==='POST'){
      expect(route.request().url()).toContain('/api/episodes/discard');
      calls.push(route.request().postDataJSON());
      state.collection.status.state='idle';
    }
    await route.fulfill({json:route.request().url().endsWith('/api/status')?state:{ok:true}});
  });
  await page.goto('/');
  await page.getByRole('button',{name:'丢弃本段',exact:true}).click();
  await expect(page.getByRole('dialog')).toHaveCount(0);
  await expect.poll(()=>calls.length).toBe(1);
  expect(calls[0]).toMatchObject({instance_id:'collector-one',episode_index:0,attempt_id:'original'});
});

test('invalid collection paths are rejected before any module starts',async({page})=>{
  const state:any=snapshot();state.modules.collection.active=false;
  const launches:string[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(route.request().method()==='POST')launches.push(path);
    if(path==='/api/collection/validate'){await route.fulfill({status:409,json:{detail:'目录已存在；请使用新名称或选择续采'}});return;}
    await route.fulfill({json:state});
  });
  await page.goto('/');
  await page.getByRole('button',{name:'启动流程',exact:true}).click();
  await fillTask(page);
  await page.getByRole('button',{name:'确认并启动',exact:true}).click();
  const dialog=page.getByRole('dialog',{name:'启动采集流程'});
  await expect(dialog.getByRole('alert')).toContainText('目录已存在');
  await expect(dialog.getByRole('button',{name:'确认并启动',exact:true})).toBeEnabled();
  expect(launches).toEqual([]);
});

test('cancelling during directory validation never starts a workflow',async({page})=>{
  const state:any=snapshot();state.modules.collection.active=false;
  let release=()=>{};let validating=false;const launches:string[]=[];
  const validation=new Promise<void>(resolve=>{release=resolve;});
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(route.request().method()==='POST')launches.push(path);
    if(path==='/api/collection/validate'){validating=true;await validation;await route.fulfill({json:{output:'/valid'}});return;}
    await route.fulfill({json:state});
  });
  await page.goto('/');
  await page.getByRole('button',{name:'启动流程',exact:true}).click();
  await fillTask(page);
  await page.getByRole('button',{name:'确认并启动',exact:true}).click();
  await expect.poll(()=>validating).toBe(true);
  await page.getByRole('button',{name:'取消',exact:true}).click();
  const response=page.waitForResponse('**/api/collection/validate?*');release();await response;
  await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
  await expect(page.getByRole('dialog',{name:'采集设置',exact:true})).toBeVisible();
  expect(launches).toEqual([]);
});

for(const existingWbc of [false,true]){
  test(`workflow continues to collection without a WBC topic gate (existing=${existingWbc})`,async({page})=>{
    const state:any=snapshot();
    for(const task of ['retarget','camera','wbc','collection'])state.modules[task]={status:'idle',active:false,owned:false};
    if(existingWbc)state.modules.wbc={status:'external',active:true,owned:false};
    let checks=0;const starts:string[]=[];
    await page.route('**/api/**',async route=>{
      const path=new URL(route.request().url()).pathname;
      if(path==='/api/tasks/wbc/readiness'){checks++;await route.fulfill({json:{ready:false}});return;}
      if(route.request().method()==='POST'){
        const task=path.split('/')[3];
        starts.push(task);state.modules[task]={status:'running',active:true,owned:true};
      }
      await route.fulfill({json:path==='/api/status'?state:{ok:true}});
    });
    await page.goto('/');
    await page.getByRole('button',{name:'启动流程',exact:true}).click();
    await fillTask(page);
  await page.getByRole('button',{name:'确认并启动',exact:true}).click();
    await expect(page.getByRole('button',{name:'流程已启动',exact:true})).toBeDisabled();
    expect(starts).toEqual(existingWbc?['retarget','camera','collection']:['retarget','camera','wbc','collection']);
    expect(checks).toBe(0);
  });
}

test('an unavailable WBC readiness endpoint does not stop collection startup',async({page})=>{
  const state:any=snapshot();state.modules.collection.active=false;state.modules.camera={status:'external',active:true,owned:false};
  const starts:string[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/tasks/wbc/readiness'){await route.fulfill({status:409,json:{detail:'控制器已退出，请查看模块日志'}});return;}
    if(route.request().method()==='POST'){
      starts.push(path);
      if(path==='/api/tasks/collection/start')state.modules.collection={status:'running',active:true,owned:true};
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  await page.getByRole('button',{name:'启动流程',exact:true}).click();
  await fillTask(page);
  await page.getByRole('button',{name:'确认并启动',exact:true}).click();
  await expect.poll(()=>starts).toContain('/api/tasks/collection/start');
  await expect(page.getByRole('alert')).toHaveCount(0);
});

test('saved episodes are not presented as awaiting mandatory readback',async({page})=>{
  const state:any=snapshot();
  state.modules.collection.active=false;
  state.collection.phase='finished';
  state.collection.status.saved_count=1;
  state.collection.episodes=[{name:'episode_000000',duration_s:3,phase:'saved',invalid:false,complete:false}];
  await page.route('**/api/**',route=>route.fulfill({json:state}));
  await page.goto('/');
  await expect(page.getByText('已保存',{exact:true})).toBeVisible();
  await expect(page.getByText('待读回',{exact:true})).toHaveCount(0);
  await expect(page.getByText('验证通过',{exact:true})).toHaveCount(0);
});

test('simulation target switches previews and starts the simulation workflow',async({page})=>{
  const state:any=snapshot();state.target='robot';state.collection={};
  for(const name of ['retarget','camera','wbc','collection'])state.modules[name]={status:'idle',active:false,owned:false};
  state.modules.export={status:'external',active:true,owned:false};
  const starts:string[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/target'){
      state.target=route.request().postDataJSON().target;
      state.modules.simulator={status:'idle',active:false,owned:false};
    }
    if(path.endsWith('/start')){
      expect(route.request().postDataJSON().target).toBe('simulator');
      const name=path.split('/')[3];starts.push(name);
      state.modules[name]={status:'running',active:true,owned:true,instance_id:name};
    }
    await route.fulfill({json:path==='/api/status'?state:path.endsWith('/readiness')?{ready:true}:{ok:true}});
  });
  await page.goto('/');
  const simulation = page.getByRole('button',{name:'仿真',exact:true});
  await expect(simulation).toBeDisabled();
  await expect(page.getByLabel('手部装配',{exact:true})).toBeDisabled();
  state.modules.export={status:'idle',active:false,owned:false};
  await expect(simulation).toBeEnabled();
  await simulation.click();
  await expect(page.locator('.target-label').filter({hasText:'仿真'})).toBeVisible();
  await expect(page.getByLabel('主画面来源')).toHaveValue('simulator');
  expect(starts).toEqual([]);
  await page.getByRole('button',{name:'启动流程',exact:true}).click();
  await fillTask(page);
  await page.getByRole('button',{name:'确认并启动',exact:true}).click();
  await expect.poll(()=>starts).toEqual(['simulator','retarget','camera','wbc','collection']);
  await expect(page.getByRole('button',{name:'真机',exact:true})).toBeDisabled();
});

test('simulation page survives reload and shows mobile target selection',async({page})=>{
  const state:any=snapshot();state.target='simulator';state.collection={};
  for(const name of ['retarget','camera','wbc','collection','simulator'])state.modules[name]={status:'idle',active:false,owned:false};
  await page.route('**/api/status',route=>route.fulfill({json:state}));
  await page.goto('/');
  await expect(page.getByRole('button',{name:'仿真',exact:true})).toHaveAttribute('aria-pressed','true');
  await expect(page.getByLabel('主画面来源')).toHaveValue('simulator');
  await page.setViewportSize({width:390,height:844});
  await expect(page.getByRole('button',{name:'仿真',exact:true})).toBeVisible();
  expect(await page.evaluate(()=>document.documentElement.scrollWidth<=window.innerWidth)).toBeTruthy();
});


test('assembly selection persists in status and accompanies module starts',async({page})=>{
  const state:any=snapshot();
  state.target='simulator';state.assembly='g1_revo2';
  for(const name of ['simulator','retarget','camera','wbc','collection'])state.modules[name]={status:'idle',active:false,owned:false};
  state.collection={};
  const starts:any[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/target')Object.assign(state,route.request().postDataJSON());
    if(path==='/api/tasks/simulator/start'){
      starts.push(route.request().postDataJSON());
      state.modules.simulator={status:'running',active:true,owned:true};
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const assembly=page.getByRole('combobox',{name:'手部装配'});
  await expect(assembly).toBeEnabled();
  await assembly.selectOption('g1');
  await expect(assembly).toHaveValue('g1');
  await page.reload();
  await expect(assembly).toHaveValue('g1');
  await page.setViewportSize({width:390,height:844});
  expect(await page.evaluate(()=>document.documentElement.scrollWidth<=window.innerWidth)).toBeTruthy();
  await page.getByRole('button',{name:'运行 MuJoCo 仿真',exact:true}).click();
  expect(starts).toHaveLength(1);
  expect(starts[0]).toMatchObject({target:'simulator',assembly:'g1'});
  await expect(assembly).toBeDisabled();
});


test('Retarget defaults to automatic height without opening settings',async({page})=>{
  const state=snapshot();state.modules.retarget={status:'idle',active:false,owned:false};
  const starts:any[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(route.request().method()==='POST')starts.push(route.request().postDataJSON());
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  await page.getByRole('button',{name:'运行 Reference Motion',exact:true}).click();
  await expect.poll(()=>starts.length).toBe(1);
  expect(starts[0].height).toBeNull();
  await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
  await expect(page.getByRole('spinbutton',{name:'Retarget 启动身高（米）'})).toHaveValue('');
});


test('assembly selection keeps the shared WBC strategies and default',async({page})=>{
  const state:any=snapshot();
  state.target='robot';state.assembly='g1_revo2';
  state.wbc_config='mimiclite_v1_1.yaml';state.wbc_configs=[state.wbc_config,'sonic_v1_1.yaml'];
  state.modules={retarget:{status:'idle',active:false},wbc:{status:'idle',active:false},collection:{status:'idle',active:false}};
  const selections:any[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/target'){
      const body=route.request().postDataJSON();selections.push(body);state.assembly=body.assembly;
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const config=page.getByRole('combobox',{name:'控制配置',exact:true});
  await expect(config).toHaveValue('mimiclite_v1_1.yaml');
  await page.getByRole('combobox',{name:'手部装配',exact:true}).selectOption('g1');
  await expect.poll(()=>selections.length).toBe(1);
  await expect(page.getByRole('combobox',{name:'机器人型号',exact:true})).toHaveValue('g1');
  await expect(config).toHaveValue('mimiclite_v1_1.yaml');
  await expect(config.getByRole('option')).toHaveText(state.wbc_configs);
  expect(selections[0]).toMatchObject({target:'robot',assembly:'g1'});
});

test('WBC YAML selection persists, reaches starts and locks during every active state',async({page})=>{
  const state:any=snapshot();
  state.target='robot';state.assembly='g1_revo2';
  state.wbc_config='mimiclite_v1_1.yaml';state.wbc_configs=['mimiclite_v1_1.yaml','trial.yml'];
  state.modules.wbc={status:'idle',active:false,owned:false};
  const starts:any[]=[];const selections:any[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/wbc/config'){
      const body=route.request().postDataJSON();selections.push(body);state.wbc_config=body.config;
    }
    if(path==='/api/tasks/wbc/start'){
      starts.push(route.request().postDataJSON());
      state.modules.wbc={status:'starting',active:true,owned:true,command:['wbc.sh','--config','/project/configs/robots/g1/wbc/trial.yml']};
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const config=page.getByRole('combobox',{name:'控制配置',exact:true});
  await expect(config).toBeEnabled();
  await expect(config.getByRole('option')).toHaveText(['mimiclite_v1_1.yaml','trial.yml']);
  await config.selectOption('trial.yml');
  await expect(config).toHaveValue('trial.yml');
  expect(selections).toEqual([{target:'robot',assembly:'g1_revo2',config:'trial.yml'}]);
  expect(starts).toEqual([]);
  await page.reload();
  await expect(config).toHaveValue('trial.yml');
  await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'模块',exact:true}).click();
  await page.getByRole('button',{name:'运行 控制器',exact:true}).first().click();
  await expect.poll(()=>starts.length).toBe(1);
  expect(starts[0]).toMatchObject({target:'robot',assembly:'g1_revo2',wbc_config:'trial.yml'});
  await expect(config).toBeDisabled();
  const help=page.getByRole('button',{name:'控制器说明'});
  await help.click();
  await expect(page.getByRole('tooltip')).toContainText('当前加载：trial.yml');
  await page.keyboard.press('Escape');
  for(const status of ['running','stopping','external']){
    state.modules.wbc={status,active:true,owned:status!=='external'};
    await page.reload();await expect(config).toBeDisabled();
  }
  state.modules.wbc={status:'stopped',active:false,owned:false};
  await page.reload();await expect(config).toBeEnabled();
  await page.setViewportSize({width:390,height:844});
  expect(await page.evaluate(()=>document.documentElement.scrollWidth<=window.innerWidth)).toBeTruthy();
});

test('a removed WBC YAML stays visible and a rejected selection preserves the saved config',async({page})=>{
  const state:any=snapshot();
  state.wbc_config='removed.yaml';state.wbc_configs=['mimiclite_v1_1.yaml'];
  state.modules.wbc={status:'stopped',active:false,owned:false};
  await page.route('**/api/**',async route=>{
    if(route.request().method()==='POST'){
      await route.fulfill({status:409,json:{detail:'请先停止控制器再切换配置'}});return;
    }
    await route.fulfill({json:state});
  });
  await page.goto('/');
  const config=page.getByRole('combobox',{name:'控制配置',exact:true});
  await expect(config).toHaveValue('removed.yaml');
  await expect(config.locator('option:checked')).toHaveText('removed.yaml（文件不存在）');
  await config.selectOption('mimiclite_v1_1.yaml');
  await expect(page.getByRole('alert')).toContainText('请先停止控制器');
  await expect(config).toHaveValue('removed.yaml');
});

for(const existing of [false,true])test(`offline VLA workflow prepares recording without starting an episode (existing=${existing})`,async({page})=>{
  const state:any={...snapshot(),target:'robot',assembly:'g1_revo2',reference_source:'retarget',reference_mode:'vla',capabilities:{vla:true},collection:{},
    vla_settings:{host:'192.0.2.10',port:10099,instruction:'',enable_rtc:true,execution_steps:20,prefix_steps:10}};
  for(const task of ['retarget','camera','wbc','collection'])state.modules[task]={status:'idle',active:false,owned:false};
  if(existing)for(const task of ['retarget','camera','wbc'])state.modules[task]={status:'running',active:true,owned:true};
  const posts:string[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/reference/vla/connection'){
      expect(state.modules.retarget.active).toBe(false);
      return route.fulfill({json:{...state.vla_settings,reachable:false}});
    }
    if(route.request().method()==='POST'){
      posts.push(path);
      expect(path).toMatch(/^\/api\/tasks\/(retarget|camera|wbc|collection)\/start$/);
      const task=path.split('/')[3];state.modules[task]={status:'running',active:true,owned:true};
      if(task==='collection')state.collection={...snapshot().collection};
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const start=page.getByRole('button',{name:'启动流程',exact:true});
  await expect(start).toHaveCount(1);
  await expect(page.getByRole('button',{name:'启动推理流程',exact:true})).toHaveCount(0);
  await expect(page.getByRole('button',{name:'启动整套流程',exact:true})).toHaveCount(0);
  await page.getByLabel('推理指令',{exact:true}).fill('pick up the pillow');
  await expect(start).toBeDisabled();
  await page.getByRole('button',{name:'取消修改',exact:true}).click();
  await start.click();
  const dialog=page.getByRole('dialog',{name:'启动采集流程'});
  await expect(dialog.getByRole('spinbutton',{name:'Retarget 启动身高（米）'})).toHaveCount(0);
  expect(posts).toHaveLength(0);
  await fillTask(page);
  await dialog.getByRole('button',{name:'确认并启动',exact:true}).click();
  await expect(page.getByRole('button',{name:'流程已启动',exact:true})).toBeDisabled();
  expect(posts).toEqual((existing?['collection']:['retarget','camera','wbc','collection']).map(task=>`/api/tasks/${task}/start`));
  await expect(page.getByRole('button',{name:'开始本段',exact:true})).toBeEnabled();
  expect(state.collection.status.state).toBe('idle');
});

test('saved episode deletion pins the row and collection, requires confirmation, and refreshes the count',async({page})=>{
  const state:any=snapshot();state.modules.collection.active=false;
  Object.assign(state.collection,{instance_id:'capture-id',phase:'finished',saved_count:2,
    episodes:['episode_000000','episode_000001'].map((name,i)=>({name,start_id:String(100+i),duration_s:2}))});
  const sent:any[]=[];
  await page.route('**/api/**',async route=>{
    if(route.request().method()==='POST'){
      expect(new URL(route.request().url()).pathname).toBe('/api/episodes/delete-saved');
      sent.push(route.request().postDataJSON());state.collection.episodes.pop();state.collection.saved_count=1;
      await route.fulfill({json:{ok:true}});
    }else await route.fulfill({json:state});
  });
  state.collection.output='/raw/'+('very_long_task_'.repeat(6));
  await page.setViewportSize({width:360,height:740});
  await page.goto('/');
  const remove=page.getByRole('button',{name:'删除 episode_000001',exact:true});
  await page.getByRole('button',{name:'片段操作 episode_000001'}).click();
  await remove.click();
  const dialog=page.getByRole('dialog',{name:'删除已保存的 Episode？'});
  await expect(dialog).toContainText('episode_000001');
  await expect(dialog.getByText(state.collection.output,{exact:true})).toBeVisible();
  expect(await dialog.evaluate(d=>d.scrollWidth<=d.clientWidth)).toBe(true);
  await dialog.getByRole('button',{name:'取消'}).click();
  expect(sent).toHaveLength(0);
  await page.getByRole('button',{name:'片段操作 episode_000001'}).click();
  await remove.click();
  await dialog.getByRole('button',{name:'确认删除'}).click();
  await expect(remove).toHaveCount(0);
  expect(sent[0]).toMatchObject({output:state.collection.output,instance_id:'capture-id',name:'episode_000001',start_id:'101'});
  await expect(page.locator('.history-panel')).toContainText('1 条');
  state.modules.export={active:true};
  await page.getByRole('button',{name:'片段操作 episode_000000'}).click();
  await expect(page.getByRole('button',{name:'删除 episode_000000'})).toBeDisabled();
});


test('saved list follows the selected save or resume location without separate history controls',async({page})=>{
  const state:any=snapshot();state.modules.collection.active=false;
  const row={name:'episode_000001',start_id:'123',duration_s:2};
  Object.assign(state.collection,{instance_id:'latest',phase:'finished',episodes:[row],saved_count:1});
  const root=state.collections_root,old=root+'/old',fresh=root+'/new_'+captureDate();
  const previous={output:old,phase:'done',num_episodes:17,collection_id:'1790000000000000001',episodes:[{...row,start_id:'456'}]};
  let deleted:any;
  await page.route('**/api/**',async route=>{
    const url=new URL(route.request().url()),path=url.searchParams.get('path');
    if(url.pathname==='/api/directories')return route.fulfill({json:{path,parent:root,project:root,home:root,
      is_collection:path===old,dirs:path===old?[]:[{name:'old',path:old}]}});
    if(url.pathname==='/api/collection/history')return route.fulfill({json:path===old?previous:{output:path,episodes:[]}});
    if(route.request().method()==='POST'){
      expect(url.pathname).toBe('/api/episodes/delete-saved');
      deleted=route.request().postDataJSON();previous.episodes=[];
    }
    return route.fulfill({json:url.pathname==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const list=page.locator('.history-panel');
  await expect(list.getByRole('button',{name:'片段操作 episode_000001'})).toBeVisible();
  await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
  await page.getByLabel('续采已有文件夹').uncheck();
  await fillTask(page,'new');
  await page.getByRole('button',{name:'保存设置',exact:true}).click();
  await expect(list).toContainText(fresh);
  await expect(page.getByRole('progressbar')).toHaveAttribute('aria-valuenow','0');
  await expect(list).toContainText('0 条');
  await expect(list.getByRole('button',{name:/选择历史任务|返回当前保存位置|返回预览/})).toHaveCount(0);
  await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
  await page.getByLabel('续采已有文件夹').check();
  await page.getByRole('button',{name:'选择采集保存目录'}).click();
  await page.getByRole('button',{name:'打开文件夹 old'}).click();
  await page.getByRole('button',{name:'选择此文件夹'}).click();
  await page.getByRole('button',{name:'保存设置',exact:true}).click();
  await expect(page.getByRole('progressbar')).toHaveAttribute('aria-valuenow','1');
  await list.getByRole('button',{name:'片段操作 episode_000001'}).click();
  await list.getByRole('button',{name:'删除 episode_000001'}).click();
  const dialog=page.getByRole('dialog',{name:'删除已保存的 Episode？'});
  await expect(dialog).toContainText(old);
  await dialog.getByRole('button',{name:'确认删除'}).click();
  await expect(list).toContainText('0 条');
  await expect(page.getByRole('progressbar')).toHaveAttribute('aria-valuenow','0');
  expect(deleted).toMatchObject({output:old,collection_id:previous.collection_id,name:row.name,start_id:'456'});
  expect(deleted).not.toHaveProperty('instance_id');
  await expect(list).toContainText(old);
  await expect(list.getByRole('button',{name:'片段操作 episode_000001'})).toHaveCount(0);
});

test('mobile library omits export receipts and supports batch checks and retries',async({page})=>{
  const state:any=snapshot();
  state.modules.collection.active=false;
  const output=state.collection.output;
  const rows=[0,1,2].map(i=>({name:'episode_00000'+i,start_id:'179749978126225594'+i,duration_s:2.3}));
  Object.assign(state.collection,{phase:'finished',saved_count:3,episodes:rows});
  state.modules.export={status:'finished',active:false,result:{name:'demo',phase:'done',
    dataset:'/data/demo',archive:'/reports/demo',validation:{episodes:3,frames:121}}};
  const requests:string[]=[];
  await page.route('**/api/**',async route=>{
    if(route.request().method()==='GET')return route.fulfill({json:state});
    expect(new URL(route.request().url()).pathname).toBe('/api/episodes/verify');
    const {name,start_id,output:path}=route.request().postDataJSON();
    expect(path).toBe(output);
    requests.push(start_id);
    if(requests.length===2)return route.fulfill({status:409,json:{detail:'MCAP 文件缺失'}});
    const passed=name!==rows[2].name;
    await route.fulfill({json:{name,start_id,passed,missing_required:passed?[]:['/robot/reference'],
      missing_optional:['/pico/hands'],mismatched:[],counts:{'/sim/robot/state':35}}});
  });
  await page.setViewportSize({width:360,height:740});
  await page.goto('/');
  const library=page.getByRole('region',{name:'片段库'});
  await expect(library).toContainText('episode_000001');
  await expect(library.getByText('最近转换',{exact:true})).toHaveCount(0);
  await expect(library.locator('.export-result')).toHaveCount(0);
  await page.getByRole('button',{name:'批量校验'}).click();
  const items=page.locator('.episode-row');
  await expect(items.first()).toContainText('缺少 1 项必需信号');
  expect(requests).toEqual(rows.map(row=>row.start_id));
  await expect(items.last().locator('summary')).toContainText('信号校验通过');
  await items.last().locator('summary').click();
  await expect(items.last().getByText('缺 1 项可选信号')).toBeVisible();
  await items.nth(1).locator('summary').click();
  await expect(page.getByText('MCAP 文件缺失')).toBeVisible();
  await items.nth(1).getByRole('button',{name:'片段操作 episode_000001'}).click();
  await items.nth(1).getByRole('button',{name:'校验 episode_000001'}).click();
  await expect(items.nth(1)).toContainText('信号校验通过');
  await items.first().locator('summary').click();
  await expect(page.getByText('/robot/reference',{exact:true})).toBeVisible();
  expect(await page.evaluate(()=>document.documentElement.scrollWidth<=window.innerWidth)).toBeTruthy();
  rows[0].start_id='1797499781262255999';
  await expect(items.last().locator('summary')).toContainText('已保存');
});

test('workflow controls stay anchored through start, record and stop',async({page})=>{
  const state=snapshot();
  await page.route('**/api/status',route=>route.fulfill({json:state}));
  for(const width of [1340,768,390,320]){
    await page.setViewportSize({width,height:850});
    let baseline:number[][]|undefined;
    for(const phase of ['off','idle','record','off']){
      state.modules.collection.active=phase!=='off';
      state.collection.status.state=phase;
      state.collection.status.attempt_id=phase==='record'?'a':null;
      await page.goto('/');
      await expect(page.getByLabel('机器人型号')).toHaveValue('g1');
      const dock=page.locator('.recording-bar');
      await expect(dock.locator('.discard')).toHaveCount(phase==='record'?1:0);
      const controls=await dock.locator('.dock-side svg,.recording-timer,.transport .button').evaluateAll(nodes=>nodes.map(el=>{
        const {x,y,width,height}=el.getBoundingClientRect();
        return [x,y,width,height];
      }));
      expect(controls.length).toBe(5);
      if(!baseline)baseline=controls;
      expect(controls).toEqual(baseline);
      for(const [x,,w] of controls){expect(x).toBeGreaterThanOrEqual(0);expect(x+w).toBeLessThanOrEqual(width);}
    }
  }
});

test('采集配置与预览独立，采集器工作期间锁定',async({page})=>{
  const state={...snapshot(),target:'robot',recorder_preset:'default',
    recorder_presets:{default:{label:'默认采集'},no_camera:{label:'不录相机'}}};
  state.modules.collection.active=false;
  state.modules.collection.status='idle';
  await page.route('**/api/**',route=>{
    const request=route.request();
    if(request.method()==='POST'){
      expect(new URL(request.url()).pathname).toBe('/api/collection/config');
      expect(request.postDataJSON()).toEqual({target:'robot',assembly:'g1_revo2',config:'no_camera'});
      state.recorder_preset='no_camera';
    }
    return route.fulfill({json:state});
  });
  await page.goto('/');
  const config=page.getByLabel('采集配置',{exact:true});
  await expect(config).toHaveValue('default');
  await config.selectOption('no_camera');
  await expect(config).toHaveValue('no_camera');
  await page.getByLabel('主画面来源').selectOption('camera');
  await expect(config).toHaveValue('no_camera');
  state.modules.collection.active=true;
  state.modules.collection.status='running';
  await expect(config).toBeDisabled();
});

for(const resume of [true,false]){
  test(`launch uses the current task's full path and count (resume=${resume})`,async({page})=>{
    const state:any=snapshot();
    state.modules.collection={status:'stopped',active:false,owned:false};
    state.modules.camera={status:'running',active:true,owned:true};
    const root='/data/operator/custom',previous='fold_20261021';
    state.collection.output=root+'/'+previous;
    state.collection.phase='finished';
    state.collection.status.num_episodes=31;
    const calls:any[]=[],checks:any[]=[];
    await page.route('**/api/**',async route=>{
      const url=new URL(route.request().url());
      if(url.pathname==='/api/collection/validate')checks.push(Object.fromEntries(url.searchParams));
      if(url.pathname==='/api/collection/history')return route.fulfill({json:{output:url.searchParams.get('path'),episodes:[]}});
      if(route.request().method()==='POST'){
        expect(url.pathname).toBe('/api/tasks/collection/start');
        const body=route.request().postDataJSON();
        calls.push(body);
        state.modules.collection={status:'running',active:true,owned:true};
        state.collection.output=body.collections_dir+'/'+body.session;
        state.collection.phase='collecting';
        state.collection.status.num_episodes=body.num_episodes;
      }
      await route.fulfill({json:url.pathname==='/api/status'?state:{ok:true}});
    });
    await page.goto('/');
    const name=resume?previous:'new_'+captureDate(),path=root+'/'+name;
    if(!resume){
      await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
      await page.getByLabel('续采已有文件夹').uncheck();
      await fillTask(page,'new');
      await page.getByLabel('目标录制段数').fill('18');
      await page.getByRole('button',{name:'保存设置',exact:true}).click();
    }
    await expect(page.locator('.task-title button')).toHaveAttribute('title',path);
    await page.getByRole('button',{name:'启动流程',exact:true}).click();
    await expect(page.getByRole('dialog',{name:'启动采集流程'})).toHaveCount(0);
    await expect.poll(()=>calls.length).toBe(1);
    expect(checks).toHaveLength(resume?1:2);
    expect(checks.at(-1)).toEqual({collections_dir:root,session:name,resume:String(resume)});
    expect(calls[0]).toMatchObject({collections_dir:root,session:name,resume,num_episodes:resume?31:18});
    if(resume)expect(calls[0]).not.toHaveProperty('instruction');
    else expect(calls[0].instruction).toBe('Pick up the towel.');
    await expect(page.getByRole('button',{name:'流程已启动',exact:true})).toBeDisabled();
    await expect(page.locator('.task-title button')).toHaveAttribute('title',path);
  });
}

for(const full of [false,true]){
  test(`direct launch checks the saved task before any module starts (full=${full})`,async({page})=>{
    const state:any=snapshot();
    state.collection.phase='finished';
    for(const task of ['retarget','camera','wbc','collection'])state.modules[task]={status:'idle',active:false,owned:false};
    const starts:string[]=[];
    await page.route('**/api/**',async route=>{
      const url=new URL(route.request().url());
      if(url.pathname==='/api/collection/validate'){
        if(!full)return route.fulfill({status:409,json:{detail:'采集目录不可用'}});
        return route.fulfill({json:{output:state.collection.output,saved_count:50}});
      }
      if(route.request().method()==='POST'){
        const task=url.pathname.split('/')[3];
        starts.push(task);
        state.modules[task]={status:'running',active:true,owned:true};
      }
      return route.fulfill({json:url.pathname==='/api/status'?state:{ok:true}});
    });
    await page.goto('/');
    await page.getByRole('button',{name:'启动流程',exact:true}).click();
    const dialog=page.getByRole('dialog',{name:'启动采集流程'});
    await expect(dialog.getByRole('alert')).toContainText(full?'已保存 50 段':'采集目录不可用');
    await expect(dialog.locator('.directory-field code')).toHaveText(state.collection.output);
    expect(starts).toEqual([]);
    if(full){
      await dialog.getByLabel('目标录制段数').fill('60');
      await dialog.getByRole('button',{name:'确认并启动'}).click();
      await expect.poll(()=>starts).toEqual(['retarget','camera','wbc','collection']);
    }
  });
}

test('direct launch keeps an active collector and starts only the missing module',async({page})=>{
  const state:any=snapshot();
  state.modules.camera={status:'idle',active:false,owned:false};
  const requests:string[]=[];
  await page.route('**/api/**',async route=>{
    const url=new URL(route.request().url());
    if(url.pathname==='/api/collection/validate'||route.request().method()==='POST')requests.push(url.pathname);
    if(url.pathname==='/api/tasks/camera/start')state.modules.camera={status:'running',active:true,owned:true};
    return route.fulfill({json:url.pathname==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  await page.getByRole('button',{name:'启动流程',exact:true}).click();
  await expect(page.getByRole('dialog')).toHaveCount(0);
  await expect(page.getByRole('button',{name:'流程已启动',exact:true})).toBeDisabled();
  expect(requests).toEqual(['/api/tasks/camera/start']);
});

test('starting Reference Motion leaves task panel quiet and keeps launch failures visible',async({page})=>{
  const state=snapshot();
  state.modules.collection.active=false;
  state.collection.phase='finished';
  state.modules.retarget={status:'idle',active:false,owned:false};
  let release!:()=>void;
  const pending=new Promise<void>(resolve=>{release=resolve;});
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/tasks/retarget/start'){
      await pending;
      return route.fulfill({status:409,json:{detail:'测试启动失败'}});
    }
    return route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const starting=page.waitForRequest('**/api/tasks/retarget/start');
  await page.getByRole('button',{name:'启动流程',exact:true}).click();
  await starting;
  try{
    await expect(page.getByRole('button',{name:'正在启动…',exact:true})).toBeDisabled();
    await expect(page.locator('.launch')).toHaveAttribute('aria-busy','true');
    await expect(page.locator('.viewer-empty button[aria-busy=true]').first()).toBeVisible();
    await expect(page.locator('.collection-setup .warning-text')).toHaveCount(0);
    await expect(page.getByText(/已运行模块会继续沿用/)).toHaveCount(0);
  }finally{release();}
  await expect(page.getByRole('alert')).toContainText('测试启动失败');
});

test('hover preserves the record and save button backgrounds, text and position',async({page})=>{
  const state=snapshot();
  await page.route('**/api/status',route=>route.fulfill({json:state}));
  await page.goto('/');
  for(const name of ['开始本段','停止并保存']){
    if(name==='停止并保存'){
      state.collection.status.state='record';
      state.collection.status.attempt_id='hover-test';
    }
    const button=page.getByRole('button',{name,exact:true});
    await expect(button).toBeEnabled();
    const appearance=()=>button.evaluate(el=>{
      const style=getComputedStyle(el);
      const {x,y,width,height}=el.getBoundingClientRect();
      return {background:style.background,color:style.color,border:style.border,x,y,width,height,
        animations:el.getAnimations().length};
    });
    const initial=await appearance();
    if(name==='开始本段')expect(initial.background).toContain('linear-gradient');
    else expect(initial.background).toContain('rgb(201, 45, 56)');
    expect(initial.animations).toBe(0);
    await button.hover();
    expect(await appearance()).toEqual(initial);
    await page.mouse.move(0,0);
    expect(await appearance()).toEqual(initial);
  }
});

test('height follows solver capabilities in both forms and never leaks to an unused input',async({page})=>{
  const state:any={...snapshot(),retarget_height_mode:'optional'};
  state.modules.retarget={status:'idle',active:false,owned:false};
  const starts:any[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/tasks/retarget/start')starts.push(route.request().postDataJSON());
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const input=page.locator('#startup-height');
  await input.fill('1.76');
  state.retarget_height_mode='none';
  await expect(input).toHaveCount(0);
  await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
  await expect(page.getByRole('dialog')).toBeVisible();
  await expect(page.getByRole('spinbutton',{name:/启动身高/})).toHaveCount(0);
  await page.getByRole('button',{name:'取消',exact:true}).click();
  await page.getByRole('button',{name:'运行 Reference Motion',exact:true}).click();
  await expect.poll(()=>starts.length).toBe(1);
  expect(starts[0]).not.toHaveProperty('height');
});

test('required height blocks empty starts and follows the language selection',async({page})=>{
  const state:any={...snapshot(),retarget_height_mode:'required'};
  state.modules.retarget={status:'idle',active:false,owned:false};
  const starts:any[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/tasks/retarget/start')starts.push(route.request().postDataJSON());
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const input=page.locator('#startup-height');
  await expect(input).toHaveAttribute('placeholder','必填');
  const start=page.getByRole('button',{name:'运行 Reference Motion',exact:true});
  await start.click();
  await expect(page.getByText('当前 Retarget 需要填写启动身高',{exact:true}).first()).toBeVisible();
  expect(starts).toHaveLength(0);
  await page.getByRole('button',{name:'选择保存目录',exact:true}).click();
  const dialog=page.getByRole('dialog');
  await expect(dialog.getByPlaceholder('必填')).toBeVisible();
  await expect(dialog.getByRole('button',{name:'保存设置'})).toBeDisabled();
  await dialog.getByRole('button',{name:'取消',exact:true}).click();
  await page.getByLabel('语言',{exact:true}).selectOption('en');
  await expect(input).toHaveAttribute('placeholder','Required');
  await page.getByLabel('Language',{exact:true}).selectOption('zh-CN');
  await input.fill('1.73');
  await start.click();
  await expect.poll(()=>starts[0]?.height).toBe(1.73);
});
