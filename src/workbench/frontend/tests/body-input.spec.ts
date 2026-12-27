import catalog from './catalog';
import {test,expect} from '@playwright/test';
test('Standard human input isolates modes, exposes reference controls and locks while running',async({page})=>{
  const state:any={input_sources:{vr:catalog.inputs.vr.label,body:catalog.inputs.body.label},input_source:'vr',target:'simulator',assembly:'g1_revo2',planner_config:'',planner_configs:['motionplanner.yaml'],scene:'empty',retarget_config:'gmr.json',retarget_configs:['gmr.json','umr.json'],reference_source:'retarget',reference_mode:'retarget',modules:{},collections_root:'/tmp/capture',sessions:[],collection:{}};
  for(const task of ['simulator','planner','retarget','wbc','camera','collection','export'])state.modules[task]={status:'idle',active:false,owned:false};
  const changes:any[]=[];const controls:any[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/input-source'){
      const body=route.request().postDataJSON();changes.push(body);state.input_source=body.source;state.input_capabilities={web_controls:true};state.retarget_config='gmr.json';state.retarget_configs=['gmr.json'];
    }
    if(path==='/api/reference/config'){
      const body=route.request().postDataJSON();state.reference_mode=body.source;state.reference_source=body.source;state.planner_config=body.config;
    }
    if(path==='/api/reference/control')controls.push(route.request().postDataJSON());
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  await expect(page.getByText('高级配置',{exact:true})).toHaveCount(0);
  const source=page.getByLabel('人体输入',{exact:true});await source.selectOption('body');await expect(source).toHaveValue('body');
  await expect(source.locator('option:checked')).toHaveText('标准人体 · ROS');
  await page.getByLabel('语言',{exact:true}).selectOption('en');
  await expect(page.getByLabel('Human input',{exact:true}).locator('option:checked')).toHaveText('Standard body · ROS');
  await page.getByLabel('Language',{exact:true}).selectOption('zh-CN');
  await expect(source).toHaveValue('body');
  expect(changes).toEqual([{target:'simulator',assembly:'g1_revo2',source:'body'}]);
  await expect(page.getByLabel('Retarget 配置',{exact:true})).toHaveValue('gmr.json');
  await expect(page.getByLabel('参考方式',{exact:true}).locator('option[value="planner"]')).toBeEnabled();
  await expect(page.getByLabel('参考方式',{exact:true}).locator('option[value="vla"]')).toBeDisabled();
  await page.getByLabel('参考方式',{exact:true}).selectOption('planner');
  await expect(page.getByLabel('Planner 配置',{exact:true})).toHaveValue('motionplanner.yaml');
  await page.getByLabel('参考方式',{exact:true}).selectOption('retarget');
  await expect(page.getByRole('button',{name:'暂停参考',exact:true})).toBeDisabled();
  state.modules.retarget={status:'running',active:true,owned:true,instance_id:'reference'};await page.reload();
  await expect(source).toBeDisabled();
  for(const [label,action] of [['暂停参考','pause'],['恢复参考','resume'],['校准地面','ground'],['重新校准','reset']]){
    await page.getByRole('button',{name:label,exact:true}).click();
    await expect.poll(()=>controls.at(-1)).toEqual({target:'simulator',action});
  }
});
