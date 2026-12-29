import {test,expect,type Page} from '@playwright/test';

async function setup(page:Page,active=true){
 const state:any={target:'robot',assembly:'g1_revo2',reference_mode:'vla',capabilities:{vla:true},modules:{},collections_root:'/tmp/capture',sessions:[],collection:{},
  reference_status:active?{stream_id:'fixture',mode:'vla',requested_mode:'vla',epoch:7,handover_supported:true,handover_ready:true,paused:false,handover:{}}:{},
  vla_settings:{host:'192.0.2.10',port:10099,instruction:'pick pillow',enable_rtc:true,execution_steps:20,prefix_steps:10}};
 for(const task of ['simulator','planner','retarget','wbc','camera','collection','export'])state.modules[task]={status:active?'running':'idle',active:active&&task==='retarget',owned:active};
 const requests:{path:string;body:any}[]=[];
 const response={reject:false};
 await page.route('**/api/**',async route=>{
  const path=new URL(route.request().url()).pathname;
  if(route.request().method()==='POST'){
   const body=route.request().postDataJSON();requests.push({path,body});
   if(response.reject){await route.fulfill({status:400,json:{detail:'参考来源已变化，请刷新后重试'}});return;}
   if(path==='/api/reference/handover'){
    state.reference_status.requested_mode=body.source;
    state.reference_status.handover={request_id:body.request_id,to:body.source,phase:'waiting'};
    state.reference_status.holding_reason=body.source==='vla'?'invalidated':'等待有效的双手遥操输入';
   }else if(path==='/api/reference/config'){
    state.reference_mode=body.source;
   }
  }
  await route.fulfill({json:path==='/api/status'?state:{ok:true}});
 });
 await page.goto('/');
 await expect(page.getByLabel('参考方式',{exact:true})).toHaveValue('vla');
 return {state,requests,response};
}

test('mode selector performs guarded HIL handover and shows requested vs actual mode',async({page})=>{
 const {state,requests}=await setup(page);
 const selector=page.getByLabel('参考方式',{exact:true});
 const status=page.locator('[aria-label=模式切换状态]');
 await expect(page.getByRole('button',{name:'人工接管',exact:true})).toHaveCount(0);
 await expect(page.getByRole('button',{name:'交还模型推理',exact:true})).toHaveCount(0);
 await selector.selectOption('retarget');
 await expect(selector).toHaveValue('retarget');
 expect(requests[0]).toMatchObject({path:'/api/reference/handover',body:{stream_id:'fixture',expected_mode:'vla',expected_epoch:7,source:'retarget'}});
 await expect(status).toBeHidden();
 await page.getByRole('button',{name:'动作参考说明'}).click();
 await expect(status).toBeVisible();
 await expect(status).toContainText('等待人工遥操就绪');
 await expect(status).toContainText('当前：模型推理');
 state.reference_status.mode='retarget';state.reference_mode='retarget';state.reference_status.epoch=8;state.reference_status.handover.phase='transitioning';
 await expect(status).toContainText('正在过渡');
 state.reference_status.handover.phase='applied';
 await expect(status).toContainText('已交接至人工遥操');
 await selector.selectOption('vla');
 await expect(selector).toHaveValue('vla');
 expect(requests[1]).toMatchObject({path:'/api/reference/handover',body:{expected_mode:'retarget',expected_epoch:8,source:'vla'}});
 await expect(status).toContainText('等待模型推理就绪');
 await expect(status).toContainText('等待有效输入');
 state.reference_status.holding_reason='waiting_for_inference';
 await expect(status).toContainText('等待推理结果');
 expect(requests).toHaveLength(2);
});

test('selecting the actual source cancels a pending transfer through handover',async({page})=>{
 const {requests}=await setup(page);
 const selector=page.getByLabel('参考方式',{exact:true});
 await selector.selectOption('retarget');
 await expect(selector).toHaveValue('retarget');
 await selector.selectOption('vla');
 await expect(selector).toHaveValue('vla');
 expect(requests).toHaveLength(2);
 expect(requests[1]).toMatchObject({path:'/api/reference/handover',body:{source:'vla',expected_mode:'vla',expected_epoch:7}});
 expect(requests[1].body.request_id).not.toBe(requests[0].body.request_id);
});

test('paused or unsupported handover cannot fall back to ordinary mode commands',async({page})=>{
 const {state,requests}=await setup(page);
 const selector=page.getByLabel('参考方式',{exact:true});
 const status=page.locator('[aria-label=模式切换状态]');
 state.reference_status.paused=true;
 await expect(status).toContainText('已暂停');
 await expect(selector.locator('option[value="retarget"]')).toHaveJSProperty('disabled',true);
 state.reference_status.paused=false;state.reference_status.handover_supported=false;
 await expect(status).toContainText('未提供接管接口');
 await expect(selector.locator('option[value="retarget"]')).toHaveJSProperty('disabled',true);
 state.reference_status.handover_supported=true;state.reference_status.handover_ready=false;
 await expect(status).toContainText('等待 Reference 接管接口就绪');
 await expect(selector.locator('option[value="retarget"]')).toHaveJSProperty('disabled',true);
 expect(requests).toHaveLength(0);
});

test('before startup the selector only saves mode; live Planner still uses config endpoint',async({page})=>{
 const {state,requests}=await setup(page,false);
 const selector=page.getByLabel('参考方式',{exact:true});
 await selector.selectOption('retarget');
 await expect(selector).toHaveValue('retarget');
 expect(requests[0]).toMatchObject({path:'/api/reference/config',body:{source:'retarget'}});
 await selector.selectOption('vla');
 await expect(selector).toHaveValue('vla');
 expect(requests[1]).toMatchObject({path:'/api/reference/config',body:{source:'vla'}});
 state.modules.retarget.active=true;state.planner_configs=['custom.yaml'];state.planner_config='custom.yaml';
 state.reference_status={mode:'vla',requested_mode:'vla',handover_supported:true,handover_ready:true};
 await expect(page.locator('[aria-label=模式切换状态]')).toHaveCount(1);
 // A configured model alone cannot authorize a switch during startup.
 const planner=selector.locator('option[value="planner"]');
 await expect(planner).toHaveJSProperty('disabled',true);
 state.reference_status.supported_modes=['retarget','vla','planner'];
 await expect(planner).toHaveJSProperty('disabled',false);
 await selector.selectOption('planner');
 await expect.poll(()=>requests.length).toBe(3);
 expect(requests[2]).toMatchObject({path:'/api/reference/config',body:{source:'planner'}});
 expect(requests.every(r=>r.path==='/api/reference/config')).toBe(true);
});

test('rejected handover retains actual selection and does not issue a fallback command',async({page})=>{
 const {requests,response}=await setup(page);response.reject=true;
 const selector=page.getByLabel('参考方式',{exact:true});
 await selector.selectOption('retarget');
 await expect(page.getByText('参考来源已变化，请刷新后重试',{exact:true})).toBeVisible();
 await expect(selector).toHaveValue('vla');
 expect(requests).toHaveLength(1);
 expect(requests[0].path).toBe('/api/reference/handover');
});

test('Retarget can select Planner or guarded Inference before its first frame',async({page})=>{
 const {state,requests}=await setup(page);
 Object.assign(state,{reference_mode:'retarget',planner_config:'plan.yaml',planner_configs:['plan.yaml']});
 Object.assign(state.reference_status,{mode:'retarget',requested_mode:'retarget',sequence:0,holding:true,
   supported_modes:['retarget','planner','vla'],independent_human_input:true});
 const selector=page.getByLabel('参考方式',{exact:true});
 await expect(selector).toHaveValue('retarget');
 await selector.selectOption('planner');
 await expect.poll(()=>requests.length).toBe(1);
 expect(requests[0]).toMatchObject({path:'/api/reference/config',body:{source:'planner',config:'plan.yaml'}});
 await expect(selector).toHaveValue('retarget');
 await selector.selectOption('vla');
 await expect(selector).toHaveValue('vla');
 expect(requests[1]).toMatchObject({path:'/api/reference/handover',body:{source:'vla',expected_mode:'retarget',expected_epoch:7}});
});
