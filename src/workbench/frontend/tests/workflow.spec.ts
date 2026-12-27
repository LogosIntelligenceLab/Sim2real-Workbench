import {test,expect} from '@playwright/test';

for(const exit of [false,true]){
  test(exit?'detects a previous module exiting while the camera starts':'continues the confirmed session after camera failure',async({page})=>{
    const modules:Record<string,object>={};
    const sequence=['simulator','retarget','camera','wbc','collection'];
    for(const task of sequence)modules[task]={active:false,owned:false,status:'idle'};
    const starts:string[]=[];
    let instruction='';
    await page.route('**/api/**',async route=>{
      const path=new URL(route.request().url()).pathname;
      if(path==='/api/status')return route.fulfill({json:{
        target:'simulator',assembly:'g1',scene:'empty',modules,collections_root:'/tmp/raw',sessions:[],
        collection:starts.includes('collection')?{controllable:true,status:{state:'idle',saved_count:0}}:{}
      }});
      if(path==='/api/collection/history'){
        const output=new URL(route.request().url()).searchParams.get('path');
        return route.fulfill({json:{output,episodes:[]}});
      }
      if(path.startsWith('/api/logs/'))return route.fulfill({json:['diagnostic for '+path.split('/').pop()]});
      if(path.endsWith('/start')){
        const task=path.split('/')[3];
        starts.push(task);
        if(task==='camera'&&starts.length===3){
          if(!exit)return route.fulfill({status:409,json:{detail:'相机未连接'}});
          modules.retarget={active:false,owned:false,status:'failed'};
        }
        modules[task]={active:true,owned:true,status:'running',instance_id:task};
        if(task==='collection')instruction=route.request().postDataJSON().instruction;
      }
      return route.fulfill({json:{ok:true}});
    });
    await page.goto('/');
    const sidebar=page.getByRole('complementary',{name:'任务与配置'});
    await expect(page.getByRole('button',{name:'启动流程',exact:true})).toBeEnabled();
    await expect(page.getByLabel('Retarget 配置',{exact:true})).toBeVisible();
    await page.getByRole('button',{name:'启动流程',exact:true}).click();
    await page.getByLabel('任务名 task').fill('retry_capture');
    await page.getByLabel('任务指令 instruction').fill('Stand upright.');
    await page.getByRole('button',{name:'确认并启动'}).click();
    await expect(page.getByRole('alert')).toContainText(exit?'Reference Motion':'相机未连接');
    await expect(sidebar.getByRole('alert')).toHaveCount(0);
    expect(starts).toEqual(sequence.slice(0,3));
    await page.getByRole('button',{name:'查看日志',exact:true}).click();
    await expect(page.getByText('diagnostic for '+(exit?'retarget':'camera'))).toBeVisible();
    await page.getByRole('button',{name:'继续启动'}).click();
    await expect(page.getByRole('button',{name:'开始本段',exact:true})).toBeEnabled();
    await expect(sidebar.locator('.collection-folder .badge')).toHaveText('等待开始');
    expect(starts).toEqual(['simulator','retarget','camera',exit?'retarget':'camera','wbc','collection']);
    expect(instruction).toBe('Stand upright.');
    await expect(page.getByRole('button',{name:'继续启动'})).toHaveCount(0);
  });
}

test('compact layout keeps configuration and recording controls accessible',async({page})=>{
  await page.setViewportSize({width:390,height:844});
  await page.route('**/api/status',route=>route.fulfill({json:{
    target:'robot',assembly:'g1_revo2',assembly_label:'G1 + Revo2',modules:{},collection:{},sessions:[],collections_root:'/tmp/raw',
    wbc_config:'g1_very_long_configuration_name.yaml'
  }}));
  await page.goto('/');
  await expect(page.getByText('真机 · G1 + Revo2')).toBeVisible();
  await page.getByRole('button',{name:/展开配置/}).click();
  await expect(page.getByText('高级配置',{exact:true})).toHaveCount(0);
  await expect(page.getByLabel('Retarget 配置',{exact:true})).toBeVisible();
  for(const tag of ['header.topbar','main','footer.recording-bar']){
    expect(await page.locator(tag).evaluate(el=>el.scrollWidth-el.clientWidth),tag).toBeLessThanOrEqual(1);
  }
});
