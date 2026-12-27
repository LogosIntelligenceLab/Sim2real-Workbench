import catalog from './catalog';
import {test,expect} from '@playwright/test';

const planners=[['replay.yaml','Replay · 合成站姿'],['motionplanner.yaml','MotionPlanner']];
for(const [name,label] of planners)test(`${label} can launch Reference on the simulator`,async({page})=>{
  const target='simulator';
  const state:any={catalog,target,assembly:'g1',reference_source:'retarget',planner_config:'replay.yaml',
    planner_configs:planners.map(([config])=>config),
    wbc_config:'mimiclite_v1_1.yaml',wbc_configs:['mimiclite_v1_1.yaml'],collections_root:'/tmp/capture',sessions:[],collection:{},modules:{}};
  for(const task of ['planner','retarget','wbc','camera','collection','simulator'])state.modules[task]={status:'idle',active:false,owned:false};
  let submitted:any;
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/reference/config'){
      const body=route.request().postDataJSON();state.reference_source=body.source;state.planner_config=body.config||state.planner_config;
    }
    if(path==='/api/tasks/planner/start'){
      submitted=route.request().postDataJSON();state.modules.planner={status:'running',active:true,owned:true,instance_id:'planner'};
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  await page.getByLabel('参考方式',{exact:true}).selectOption('planner');
  await page.getByLabel('Planner 配置',{exact:true}).selectOption({label});
  await expect(page.getByLabel('Planner 配置',{exact:true})).toHaveValue(name);
  await page.getByLabel('主画面来源').selectOption('reference');
  await page.getByRole('button',{name:'运行 Reference Motion',exact:true}).click();
  await expect.poll(()=>submitted?.planner_config).toBe(name);
  expect(submitted.target).toBe(target);
});

for(const target of ['simulator','robot']) test(`Planner full workflow records episodes without Retarget (${target})`,async({page})=>{
  const state:any={target,assembly:'g1',scene:'empty',wbc_config:'mimiclite_v1_1.yaml',wbc_configs:['mimiclite_v1_1.yaml'],reference_source:'retarget',planner_config:target==='simulator'?'replay.yaml':'',planner_configs:target==='simulator'?['replay.yaml']:['custom.yaml'],modules:{},collections_root:'/tmp/capture',sessions:[],collection:{}};
  for(const task of ['simulator','planner','retarget','wbc','camera','collection','export'])state.modules[task]={status:'idle',active:false,owned:false};
  const starts:string[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/reference/config'){
      const body=route.request().postDataJSON();state.reference_source=body.source;state.planner_config=body.config;
    }else if(path.startsWith('/api/episodes/')){
      const status=state.collection.status;
      if(path.endsWith('/start'))Object.assign(status,{state:'record',attempt_id:'attempt-0'});
      if(path.endsWith('/save'))Object.assign(status,{state:'idle',attempt_id:null,episode_index:1,saved_count:1});
    }else if(path.endsWith('/start')){
      const task=path.split('/')[3];starts.push(task);state.modules[task]={status:'running',active:true,owned:true,instance_id:task};
      if(task==='collection'){
        const body=route.request().postDataJSON();
        state.collection={phase:'collecting',controllable:true,output:body.collections_dir+'/'+body.session,status:{state:'idle',episode_index:0,attempt_id:null,saved_count:0,num_episodes:body.num_episodes,elapsed_s:0}};
      }
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  await page.getByLabel('参考方式',{exact:true}).selectOption('planner');
  await expect(page.getByLabel('Planner 配置',{exact:true})).toBeVisible();
  await expect(page.getByLabel('Planner 配置',{exact:true})).toHaveValue(target==='simulator'?'replay.yaml':'custom.yaml');
  const help=page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'说明',exact:true});
  await help.click();
  const guide=page.locator('.operator-guide');
  const beforeStart=await guide.innerText();
  await help.click();
  await page.getByRole('button',{name:'启动流程',exact:true}).click();
  const settings=page.getByRole('dialog',{name:'启动采集流程'});
  await expect(settings.getByRole('spinbutton',{name:'Retarget 启动身高（米）'})).toHaveCount(0);
  await settings.getByRole('textbox',{name:'任务名 task'}).fill('planner_capture');
  await page.getByLabel('任务指令 instruction').fill('Walk forward.');
  await settings.getByRole('button',{name:'确认并启动',exact:true}).click();
  await expect(page.getByRole('button',{name:'流程已启动',exact:true})).toBeVisible();
  expect(starts).toEqual([...(target==='simulator'?['simulator']:[]),'planner','camera','wbc','collection']);
  await expect(page.getByLabel('参考方式',{exact:true})).toBeDisabled();
  await expect(page.getByLabel('Planner 配置',{exact:true})).toBeDisabled();
  await page.getByRole('button',{name:'开始本段',exact:true}).click();
  await expect(page.getByRole('button',{name:'停止并保存',exact:true})).toBeEnabled();
  await page.getByRole('button',{name:'停止并保存',exact:true}).click();
  await expect(page.getByRole('button',{name:'开始本段',exact:true})).toBeEnabled();
  expect(state.collection.status.saved_count).toBe(1);
  await help.click();
  await expect(page.getByRole('heading',{name:'校准并连接 PICO'})).toBeVisible();
  await expect(page.getByRole('heading',{name:'VR 按键速查'})).toBeVisible();
  expect(await guide.innerText()).toBe(beforeStart);
  await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'模块',exact:true}).click();
  await expect(page.getByRole('button',{name:'查看 Reference Motion',exact:true})).toHaveCount(1);
  await expect(page.getByRole('button',{name:'查看 Retarget',exact:true})).toHaveCount(0);
  await expect(page.getByRole('button',{name:'查看 Planner',exact:true})).toHaveCount(0);
  await page.getByRole('button',{name:'查看 Reference Motion',exact:true}).click();
  await expect(page.getByRole('tab',{name:'可视化'})).toBeVisible();
  await expect(page.getByText('Reference Motion',{exact:true}).last()).toBeVisible();
});


test('Reference Motion switches producers and starts Planner preview without WBC',async({page})=>{
  const idle={status:'idle',active:false,owned:false};
  const state:any={target:'robot',assembly:'g1',reference_source:'retarget',
    planner_config:'custom.yaml',planner_configs:['custom.yaml'],
    modules:{retarget:{...idle},planner:{...idle},wbc:{...idle},collection:{...idle},camera:{...idle}},
    collections_root:'/tmp/capture',sessions:[],collection:{}};
  const starts:string[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/reference/config')state.reference_source=route.request().postDataJSON().source;
    if(path.endsWith('/start')){
      const task=path.split('/')[3];starts.push(task);
      state.modules[task]={status:'running',active:true,owned:true,viewer_proxy_url:'/viewers/reference/'};
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.route('**/viewers/reference/',route=>route.fulfill({contentType:'text/html',
    body:'<html><body><canvas width="300" height="200"></canvas><span class="tabler-icon-cloud-check">Connected</span></body></html>'}));
  await page.goto('/');
  await expect(page.getByLabel('主画面来源')).toHaveValue('reference');
  await page.getByLabel('参考方式',{exact:true}).selectOption('planner');
  await page.getByRole('button',{name:'运行 Reference Motion',exact:true}).click();
  await expect(page.frameLocator('iframe[title="Reference Motion 可视化"]').locator('canvas')).toBeVisible();
  expect(starts).toEqual(['planner']);
  expect(state.modules.wbc.active).toBe(false);
  await expect(page.getByLabel('控制配置',{exact:true})).toBeEnabled();
});
