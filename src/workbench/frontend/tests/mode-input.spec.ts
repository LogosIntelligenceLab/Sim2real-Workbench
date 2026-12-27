import catalog from './catalog';
import {test,expect} from '@playwright/test';
test('the human input selector follows available choices without changing the source',async({page})=>{
 const state:any={target:'robot',assembly:'g1_revo2',input_source:'vr',input_sources:{vr:'PICO'},
  reference_source:'retarget',reference_mode:'retarget',retarget_config:'gmr.json',retarget_configs:['gmr.json'],
  modules:{retarget:{active:false,status:'idle'}},collections_root:'/tmp/capture',sessions:[],collection:{}};
 const changes:string[]=[];
 await page.route('**/api/**',route=>{
  if(route.request().url().endsWith('/api/input-source'))changes.push(route.request().url());
  return route.fulfill({json:state});
 });
 await page.goto('/');
 const human=page.getByLabel('人体输入',{exact:true});
 await expect(page.getByLabel('Retarget 配置',{exact:true})).toHaveValue('gmr.json');
 await expect(human).toHaveCount(0);
 state.input_sources={vr:'PICO',body:'Motion capture'};
 await expect(human).toHaveValue('vr');
 state.input_sources={body:'Motion capture'};
 state.input_source='body';
 state.input_capabilities={web_controls:true};
 state.reference_mode='retarget+planner';
 await expect(page.getByRole('button',{name:'暂停参考',exact:true})).toBeVisible();
 await expect(human).toHaveCount(0);
 state.input_sources={vr:'PICO',body:'Motion capture'};
 await expect(human).toHaveValue('body');
 expect(changes).toEqual([]);
});

test('Human input is retained and only shown for Retarget modes; four modes are peers',async({page})=>{
 const state:any={target:'robot',assembly:'g1_revo2',input_sources:{vr:catalog.inputs.vr.label,body:catalog.inputs.body.label},input_source:'body',input_capabilities:{web_controls:true},capabilities:{vla:true},reference_source:'retarget',reference_mode:'retarget',
  retarget_config:'gmr.json',retarget_configs:['gmr.json'],planner_config:'custom.yaml',planner_configs:['custom.yaml'],
  modules:{},collections_root:'/tmp/capture',sessions:[],collection:{}};
 for(const task of ['planner','retarget','wbc','camera','collection','simulator'])state.modules[task]={status:'idle',active:false,owned:false};
 const sourceChanges:any[]=[];
 await page.route('**/api/**',async route=>{
  const path=new URL(route.request().url()).pathname;
  if(path==='/api/reference/config'){
   const body=route.request().postDataJSON();state.reference_mode=body.source;state.reference_source=body.source==='planner'?'planner':'retarget';
  }
  if(path==='/api/input-source'){sourceChanges.push(route.request().postDataJSON());state.input_source=route.request().postDataJSON().source;}
  await route.fulfill({json:path==='/api/status'?state:{ok:true}});
 });
 await page.goto('/');const mode=page.getByLabel('参考方式',{exact:true});const human=page.getByLabel('人体输入',{exact:true});
 await expect(mode.locator('option')).toHaveText(['Retarget · 人体遥操','Planner · 运动规划','Hybrid · 上肢遥操 / 下肢规划','Inference · 模型推理']);
 await expect(mode.locator('optgroup')).toHaveCount(0);
 await expect(human.locator('option')).toHaveText(['PICO','标准人体 · ROS']);
 await expect(human).toHaveValue('body');
 await expect(mode.locator('option[value="retarget+planner"]')).toBeDisabled();
 for(const target of ['planner','vla','retarget']){
  await mode.selectOption(target);await expect(mode).toHaveValue(target);
  if(target==='planner'||target==='vla'){
   await expect(human).toHaveCount(0);
  }else await expect(human).toHaveValue('body');
 }
 expect(sourceChanges).toEqual([]);
 await human.selectOption('vr');await expect(human).toHaveValue('vr');
 await mode.selectOption('vla');await page.reload();await expect(human).toHaveCount(0);
 await mode.selectOption('retarget');await expect(human).toHaveValue('vr');
});

test('planner modes follow target, input, policy and running backend capabilities',async({page})=>{
 const state:any={target:'robot',assembly:'g1_revo2',input_source:'vr',reference_source:'retarget',reference_mode:'retarget',
   capabilities:{planner:true,retarget:true,vla:true},planner_configs:[],hybrid_planner_configs:[],
   modules:{retarget:{active:false,status:'idle'}},collections_root:'/tmp/capture',sessions:[],collection:{}};
 await page.route('**/api/**',route=>route.fulfill({json:state}));
 await page.goto('/');
 const choices=page.getByLabel('参考方式',{exact:true}).locator('option:enabled');
 await expect(choices).toHaveText(['Retarget · 人体遥操','Inference · 模型推理']);
 state.capabilities.vla=false;
 state.input_source='custom';
 state.input_capabilities={web_controls:true};
 await expect(choices).toHaveText(['Retarget · 人体遥操']);
 await expect(page.getByRole('button',{name:'暂停参考',exact:true})).toBeVisible();
 state.capabilities.vla=true;
 state.input_capabilities={controller:true};
 state.target='simulator';state.assembly='g1';state.planner_config='replay.yaml';state.planner_configs=['replay.yaml','motionplanner.yaml'];
 await expect(choices).toHaveText(['Retarget · 人体遥操','Planner · 运动规划','Inference · 模型推理']);
 state.retarget_only=true;
 await page.reload();
 await expect(choices).toHaveText(['Retarget · 人体遥操']);
 state.retarget_only=false;state.reference_source='planner';state.reference_mode='planner';
 state.modules.planner={active:true,status:'running'};state.reference_status={mode:'planner',supported_modes:['planner']};
 await expect(choices).toHaveText(['Planner · 运动规划']);
});
