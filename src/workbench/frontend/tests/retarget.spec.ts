import catalog from './catalog';
import {test,expect} from '@playwright/test';

test('Retarget selector saves UMR, survives reload and passes selection to launch',async({page})=>{
  const state:any={catalog,target:'simulator',assembly:'g1',scene:'empty',retarget_config:'gmr.json',retarget_configs:['gmr.json','umr.json'],reference_source:'retarget',modules:{},collections_root:'/tmp/capture',sessions:[],collection:{}};
  for(const task of ['simulator','planner','retarget','wbc','camera','collection','export'])state.modules[task]={status:'idle',active:false,owned:false};
  const selections:any[]=[];const starts:any[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/retarget/config'){
      const body=route.request().postDataJSON();selections.push(body);state.retarget_config=body.config;
    }else if(path==='/api/tasks/retarget/start'){
      starts.push(route.request().postDataJSON());state.modules.retarget={status:'running',active:true,owned:true,instance_id:'retarget'};
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const selector=page.getByLabel('Retarget 配置',{exact:true});
  await expect(selector).toHaveValue('gmr.json');
  await expect(selector.locator('option')).toHaveText(['GMR','UMR']);
  await selector.selectOption('umr.json');
  await expect(selector).toHaveValue('umr.json');
  expect(selections).toEqual([{target:'simulator',assembly:'g1',config:'umr.json'}]);
  await page.reload();
  await expect(selector).toHaveValue('umr.json');
  await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'模块',exact:true}).click();
  await page.getByRole('button',{name:'查看 Reference Motion',exact:true}).click();
  await page.getByRole('button',{name:'运行 Reference Motion',exact:true}).last().click();
  await expect(selector).toBeDisabled();
  expect(starts).toHaveLength(1);
  expect(starts[0].retarget_config).toBe('umr.json');
  await page.setViewportSize({width:390,height:844});
  expect(await page.evaluate(()=>document.documentElement.scrollWidth<=window.innerWidth)).toBeTruthy();
});
