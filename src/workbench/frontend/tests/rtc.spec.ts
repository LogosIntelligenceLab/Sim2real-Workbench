import {test,expect} from '@playwright/test';
test('RTC defaults, editing, persistence and locking during Reference execution',async({page})=>{
 const state:any={target:'robot',assembly:'g1_revo2',reference_mode:'vla',vla_config:'remote.yaml',vla_configs:['remote.yaml'],capabilities:{vla:true},modules:{},collections_root:'/tmp/capture',sessions:[],collection:{},vla_settings:{host:'192.0.2.10',port:10093,instruction:'',enable_rtc:true,execution_steps:15,prefix_steps:6}};
 for(const task of ['simulator','planner','retarget','wbc','camera','collection','export'])state.modules[task]={status:'idle',active:false,owned:false};
 let saved:any;

 await page.route('**/api/**',async route=>{
  if(route.request().url().endsWith('/api/reference/vla/connection'))
   return route.fulfill({json:{...state.vla_settings,reachable:false}});
  if(route.request().url().endsWith('/api/reference/vla')){saved=route.request().postDataJSON();state.vla_settings=saved;}
  await route.fulfill({json:route.request().url().endsWith('/api/status')?state:{ok:true}});
 });
 await page.goto('/');
 await expect(page.getByLabel('上层策略',{exact:true})).toHaveValue('remote.yaml');
 await expect(page.getByText('高级配置',{exact:true})).toHaveCount(0);
 for(const name of ['服务器 IP','服务器端口','启用 RTC','RTC 执行步数','RTC 前缀步数','推理指令'])
  await expect(page.getByLabel(name,{exact:true})).toBeVisible();
 const prefix=await page.getByLabel('RTC 前缀步数',{exact:true}).boundingBox();
 const execution=await page.getByLabel('RTC 执行步数',{exact:true}).boundingBox();
 expect(prefix!.x+prefix!.width).toBeLessThanOrEqual(execution!.x);
 expect(prefix!.y).toBe(execution!.y);
 const instruction=page.getByLabel('推理指令',{exact:true});
 const save=page.getByRole('button',{name:'保存',exact:true});
 await expect(instruction).toHaveValue('');
 await expect(save).toBeDisabled();
 const start=page.locator('button.launch');
 const tip=page.locator('#launch-reason');
 await expect(tip).toBeHidden();
 await expect(start).toBeEnabled();
 const labelBox=await page.getByText('推理指令',{exact:true}).boundingBox();
 const saveBox=await save.boundingBox();
 expect(saveBox!.x).toBeGreaterThan(labelBox!.x+labelBox!.width);
 expect(Math.abs(saveBox!.y+saveBox!.height/2-labelBox!.y-labelBox!.height/2)).toBeLessThan(2);
 await page.getByLabel('服务器 IP').fill('192.0.2.20');
 await page.getByLabel('服务器端口').fill('10101');
 await start.hover();
 await expect(tip).toHaveText('请先保存推理配置');
 await save.click();
 await expect(start).toBeEnabled();
 expect(saved.instruction).toBe('');
 await page.getByLabel('推理指令').fill('pick up the pillow');
 await expect(page.getByLabel('启用 RTC',{exact:true})).toBeChecked();
 await expect(page.getByLabel('RTC 执行步数',{exact:true})).toHaveValue('15');await expect(page.getByLabel('RTC 前缀步数',{exact:true})).toHaveValue('6');
 await page.getByLabel('RTC 前缀步数',{exact:true}).fill('10');
 await page.getByLabel('RTC 执行步数',{exact:true}).fill('20');
 expect(await page.getByLabel('RTC 执行步数',{exact:true}).evaluate((input:HTMLInputElement)=>input.validity.valid)).toBe(true);await page.getByRole('button',{name:'保存',exact:true}).click();
 expect(saved).toMatchObject({host:'192.0.2.20',port:10101,instruction:'pick up the pillow',execution_steps:20,prefix_steps:10});
 await page.reload();
 await expect(page.getByLabel('推理指令')).toHaveValue('pick up the pillow');
 await expect(page.getByText('高级配置',{exact:true})).toHaveCount(0);
 await expect(page.getByLabel('RTC 执行步数',{exact:true})).toHaveValue('20');
 await page.getByLabel('启用 RTC',{exact:true}).uncheck();await expect(page.getByLabel('RTC 前缀步数',{exact:true})).toBeDisabled();
 await page.getByRole('button',{name:'保存',exact:true}).click();expect(saved.enable_rtc).toBe(false);
 state.modules.retarget.active=true;await expect(page.getByLabel('启用 RTC',{exact:true})).toBeDisabled();
 await expect(page.getByLabel('服务器 IP')).toBeDisabled();
 await expect(page.getByLabel('服务器端口')).toBeDisabled();
 await page.getByLabel('推理指令').fill('put it down');
 await page.getByRole('button',{name:'保存并应用',exact:true}).click();
 expect(saved.instruction).toBe('put it down');
 await page.locator('.language-picker select').selectOption('en');
 await expect(page.getByLabel('High-level policy',{exact:true})).toHaveValue('remote.yaml');
 await expect(page.getByText('Advanced',{exact:true})).toHaveCount(0);
 await expect(page.getByLabel('Instruction',{exact:true})).toHaveValue('put it down');
});

test('Inference follows profile metadata, language and selected endpoint',async({page})=>{
 const state:any={target:'robot',assembly:'lab',reference_mode:'vla',vla_config:'one.yaml',
  vla_configs:['one.yaml','two.yml'],catalog:{inference:{
   'one.yaml':{label:'实验',label_en:'Experiment',description:'默认模型'},
   'two.yml':{label:'实验',label_en:'Experiment',description_en:'Alternative model'}}},
  capabilities:{vla:true,vla_settings:true},modules:{},collections_root:'/tmp/capture',sessions:[],collection:{},
  vla_settings:{host:'192.0.2.10',port:10093,instruction:'first',enable_rtc:true,execution_steps:15,prefix_steps:6}};
 for(const task of ['simulator','planner','retarget','wbc','camera','collection','export'])
  state.modules[task]={status:'idle',active:false,owned:false};
 let saved:any;
 await page.route('**/api/**',async route=>{
  const path=new URL(route.request().url()).pathname;
  if(path==='/api/reference/config'){
   state.vla_config=route.request().postDataJSON().vla_config;
   state.vla_settings={...state.vla_settings,host:'192.0.2.20',instruction:'second'};
  }
  if(path==='/api/reference/vla')saved=route.request().postDataJSON();
  await route.fulfill({json:path==='/api/status'?state:{ok:true}});
 });
 await page.goto('/');
 const selector=page.getByLabel('上层策略',{exact:true});
 await expect(selector.locator('option')).toHaveText(['实验 · one.yaml','实验 · two.yml']);
 await expect(selector).toHaveAttribute('title','one.yaml · 默认模型');
 await page.getByLabel('推理指令',{exact:true}).fill('unsaved');
 await selector.selectOption('two.yml');
 await expect(page.getByLabel('服务器 IP')).toHaveValue('192.0.2.20');
 await expect(page.getByLabel('推理指令',{exact:true})).toHaveValue('second');
 await page.getByLabel('推理指令',{exact:true}).fill('updated');
 await page.getByRole('button',{name:'保存',exact:true}).click();
 await expect.poll(()=>saved).toMatchObject({vla_config:'two.yml',instruction:'updated'});
 await page.locator('.language-picker select').selectOption('en');
 const translated=page.getByLabel('High-level policy',{exact:true});
 await expect(translated).toHaveAttribute('title','two.yml · Alternative model');
 await expect(translated.locator('option:checked')).toHaveText('Experiment · two.yml');
});
