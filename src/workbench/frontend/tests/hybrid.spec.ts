import {test,expect} from '@playwright/test';
test('custom hybrid planner selection, configuration and keyboard',async({page})=>{
 const state:any={target:'simulator',assembly:'g1',input_source:'vr',reference_source:'retarget',reference_mode:'retarget',
  retarget_height_mode:'none',retarget_config:'umr.json',retarget_configs:['umr.json'],
  planner_config:'replay.yaml',planner_configs:['replay.yaml','custom.yaml','other.yaml'],
  hybrid_planner_configs:['custom.yaml','other.yaml'],policy:{reference_state:'custom_tracking'},
  wbc_config:'mimiclite_v1_1.yaml',wbc_configs:['mimiclite_v1_1.yaml'],modules:{},collections_root:'/tmp/capture',sessions:[],collection:{}};
 for(const task of ['planner','retarget','wbc','camera','collection','simulator'])state.modules[task]={status:'idle',active:false,owned:false};
 const commands:any[]=[];const modes:any[]=[];let started:any;
 await page.route('**/api/**',async route=>{
  const path=new URL(route.request().url()).pathname;
  if(path==='/api/reference/config'){
   const body=route.request().postDataJSON();modes.push(body);state.reference_mode=body.source;state.planner_config=body.config;
  }
  if(path==='/api/tasks/retarget/start'){
   started=route.request().postDataJSON();state.modules.retarget={status:'running',active:true,owned:true};
   state.modules.wbc={status:'running',active:true,owned:true};state.wbc_control={state:'custom_tracking'};
   state.reference_status={mode:'retarget+planner',requested_mode:'retarget+planner',supported_modes:['retarget','retarget+planner'],keyboard_velocity:true,epoch:4,stream_id:'hybrid',paused:false};
  }
  if(path==='/api/reference/velocity')commands.push(route.request().postDataJSON());
  if(path==='/api/wbc/velocity')throw new Error('Hybrid commands reached WBC velocity controller');
  await route.fulfill({json:path==='/api/status'?state:{ok:true}});
 });
 await page.goto('/');
 await page.getByLabel('参考方式',{exact:true}).selectOption('retarget+planner');
 await expect(page.getByLabel('Retarget 配置',{exact:true})).toBeVisible();
 await expect(page.locator('#startup-height')).toHaveCount(0);
 const plans=page.getByLabel('Planner 配置',{exact:true});
 await expect(plans).toHaveValue('custom.yaml');
 await expect(plans.locator('option')).toHaveText(['custom.yaml','other.yaml']);
 await plans.selectOption('other.yaml');
 await expect.poll(()=>modes.at(-1)?.source).toBe('retarget+planner');
 await page.getByLabel('主画面来源').selectOption('reference');
 await page.getByRole('button',{name:'运行 Reference Motion',exact:true}).click();
 await expect.poll(()=>started?.planner_config).toBe('other.yaml');
 expect(started).not.toHaveProperty('height');
 await expect(page.getByLabel('参考方式',{exact:true})).toHaveValue('retarget+planner');
 await page.getByRole('heading',{name:'控制器'}).click();
 for(const [key,forward,left,yaw] of [['w',1,0,0],['s',-1,0,0],['a',0,1,0],['d',0,-1,0],['q',0,0,1],['e',0,0,-1]] as const){
  await page.keyboard.down(key);await expect.poll(()=>commands.at(-1)).toMatchObject({stream_id:'hybrid',epoch:4,forward,left,yaw});
  await page.keyboard.up(key);await expect.poll(()=>commands.at(-1)).toMatchObject({forward:0,left:0,yaw:0});
 }
 await page.keyboard.down('q');await expect.poll(()=>commands.at(-1)?.yaw).toBe(1);
 await page.evaluate(()=>window.dispatchEvent(new Event('blur')));
 await expect.poll(()=>commands.at(-1)?.yaw).toBe(0);await page.keyboard.up('q');
 state.reference_status.paused=true;await expect.poll(async()=>{await page.waitForTimeout(100);return commands.at(-1)?.yaw;}).toBe(0);
 await page.waitForTimeout(1000);const count=commands.length;await page.keyboard.press('w');expect(commands.length).toBe(count);
});

test('Hybrid is selectable before the solver and filters profiles by the installed module',async({page})=>{
  const state:any={target:'simulator',assembly:'custom',input_source:'capture',reference_source:'retarget',
    reference_mode:'retarget',retarget_config:'plain.json',retarget_configs:['plain.json','body.json','joint.json'],
    hybrid_retarget_configs:['body.json','joint.json'],planner_config:'solo.yaml',
    planner_configs:['solo.yaml','walk.yaml'],hybrid_planner_configs:['walk.yaml'],
    modules:{retarget:{active:false,status:'idle'}},collections_root:'/tmp/capture',collection:{}};
  const posts:string[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(route.request().method()==='POST'){
      posts.push(path);
      const body=route.request().postDataJSON();
      state.reference_mode=body.source;
      state.retarget_config=body.source==='retarget'?'plain.json':'body.json';
      state.planner_config=body.config;
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const mode=page.getByLabel('参考方式',{exact:true});
  const solver=page.getByLabel('Retarget 配置',{exact:true});
  await expect(solver).toHaveValue('plain.json');
  await mode.selectOption('retarget+planner');
  await expect(solver).toHaveValue('body.json');
  await expect(solver.locator('option')).toHaveText(['body.json','joint.json']);
  await expect(page.getByLabel('Planner 配置',{exact:true}).locator('option')).toHaveText(['walk.yaml']);
  await mode.selectOption('retarget');
  await expect(solver).toHaveValue('plain.json');
  expect(posts).toEqual(['/api/reference/config','/api/reference/config']);
  state.modules.retarget={active:true,status:'running',owned:true};
  state.planner_config='walk.yaml';
  state.retarget_config='body.json';
  const plannerOption=mode.locator('option[value="planner"]');
  const hybridOption=mode.locator('option[value="retarget+planner"]');
  await expect(plannerOption).toBeDisabled();
  await expect(hybridOption).toBeDisabled();
  state.reference_status={mode:'retarget',supported_modes:['retarget','planner','retarget+planner']};
  await expect(plannerOption).toBeEnabled();
  await expect(hybridOption).toBeEnabled();
  state.reference_status={mode:'retarget',supported_modes:['retarget'],planner_error:'missing model'};
  await expect(plannerOption).toBeDisabled();
  await expect(hybridOption).toBeDisabled();
  state.retarget_config='plain.json';
  state.reference_status={mode:'retarget',supported_modes:['retarget','retarget+planner']};
  await expect(mode.locator('option[value="retarget+planner"]')).toBeDisabled();
});
