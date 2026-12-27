import {test,expect,type Route} from '@playwright/test';

const catalog={default:'default',profiles:{
  default:{'zh-CN':'LeRobot · 默认',en:'LeRobot · Default'},
  compact:{'zh-CN':'低帧率',en:'Lower frame rate'}
}};
const episodes=[{name:'episode_000002',duration_s:12},{name:'episode_000005',duration_s:33}];
const original={dataset_name:'demo_20261224',instruction:'Fold the towel.'};
function conversionApi(route:Route,task?:typeof original){
  const url=new URL(route.request().url());
  if(url.pathname==='/api/conversion/profiles')return route.fulfill({json:catalog});
  if(url.pathname==='/api/collection/history'){
    const output=url.searchParams.get('path')!;
    const interrupted=output.endsWith('interrupted');
    return route.fulfill({json:{output,export_task:task,interrupted,phase:output.endsWith('live')||interrupted?'collecting':'finished',
      episodes:output.endsWith('empty')?[]:episodes}});
  }
}

for(const language of ['zh-CN','en']){
  test('conversion selection, profile, prompt, progress and background '+language,async({page})=>{
    const zh=language==='zh-CN';
    await page.addInitScript(lang=>localStorage.setItem('sim2real.language',lang),language);
    const state:any={target:'simulator',assembly:'g1',conversion_dir:'/data/lerobot',capabilities:{export:true},
      modules:{export:{status:'idle',active:false}},collections_root:'/data/raw',sessions:['live','empty','interrupted',original.dataset_name],
      collection:{output:'/data/raw/'+original.dataset_name,phase:'finished',export_task:original,episodes}};
    const posts:any[]=[];
    await page.route('**/api/**',async route=>{
      const response=conversionApi(route,original);if(response)return response;
      const path=new URL(route.request().url()).pathname;
      if(route.request().method()==='POST'){
        posts.push({path,body:route.request().postDataJSON()});
        state.modules.export={status:'running',active:true,owned:true,instance_id:'export-one',
          result:{phase:'converting',stage:'encoding',completed:1,total:2,name:original.dataset_name}};
      }
      await route.fulfill({json:path==='/api/status'?state:{ok:true}});
    });
    await page.goto('/');
    await page.locator('.history-head button').filter({hasText:zh?'转换':'Convert'}).click();
    const dialog=page.getByRole('dialog');
    const start=dialog.getByRole('button',{name:zh?'开始转换':'Start conversion'});
    await expect(start).toBeEnabled();
    const source=dialog.getByLabel(zh?'采集任务':'Recording',{exact:true});
    for(const name of ['live','empty']){
      await source.selectOption('/data/raw/'+name);
      await expect(dialog.locator('p.muted')).toHaveText(name==='live'?(zh?'采集结束后即可转换。':'Finish recording before converting this session.'):(zh?'此任务没有已保存的片段。':'This recording has no saved episodes.'));
      await expect(start).toHaveCount(0);
    }
    await source.selectOption('/data/raw/interrupted');
    await expect(start).toBeEnabled();
    await source.selectOption(state.collection.output);
    const all=dialog.getByRole('checkbox').first();
    await expect(all).toBeChecked();
    await all.uncheck();await expect(start).toBeDisabled();
    await dialog.getByText('episode_000005').click();
    await expect(all).toHaveJSProperty('indeterminate',true);
    const profile=dialog.getByLabel(zh?'转换配置':'Conversion profile');
    await profile.selectOption('compact');
    await expect(profile.locator('option:checked')).toHaveText(zh?'低帧率':'Lower frame rate');
    const prompt=dialog.getByLabel(/^Prompt/);
    await expect(prompt).toHaveValue(original.instruction);
    await prompt.fill('Other');
    await dialog.getByRole('button',{name:zh?'恢复原指令':'Restore original'}).click();
    await expect(prompt).toHaveValue(original.instruction);
    await prompt.fill('拿起毛巾。');
    await page.setViewportSize({width:390,height:844});
    expect(await dialog.evaluate(e=>e.scrollWidth<=e.clientWidth)).toBeTruthy();
    await start.click();
    await expect(dialog.getByRole('progressbar')).toHaveAttribute('value','1');
    expect(posts).toHaveLength(1);
    expect(posts[0]).toMatchObject({path:'/api/tasks/export/start',body:{...original,raw_root:state.collection.output,
      output_dir:state.conversion_dir,profile:'compact',episodes:['episode_000005'],prompt:'拿起毛巾。'}});
    await dialog.getByRole('button',{name:zh?'后台运行':'Run in background'}).click();
    await expect(dialog).toHaveCount(0);
    await page.locator('.history-head button').filter({hasText:zh?'转换':'Converting'}).click();
    await expect(dialog.getByRole('progressbar')).toBeVisible();
    state.modules.export={active:false,status:'exited',result:{phase:'done',validation:{episodes:2,frames:120},dataset:'/data/lerobot/demo'}};
    await expect(dialog).toContainText(zh?'转换完成':'Conversion complete');
    await expect(dialog).toContainText('120');
    expect(posts).toHaveLength(1);
  });
}

test('legacy recording requires a name and prompt, and start errors stay in the dialog',async({page})=>{
  await page.route('**/api/**',async route=>{
    const response=conversionApi(route);if(response)return response;
    if(route.request().method()==='POST'){
      expect(new URL(route.request().url()).pathname).toBe('/api/tasks/export/start');
      await route.fulfill({status:409,json:{detail:'请选择已结束的采集目录'}});return;
    }
    await route.fulfill({json:{modules:{},collections_root:'/data/raw',sessions:[],
      conversion_dir:'/data/lerobot',capabilities:{export:true},collection:{output:'/data/raw/demo'}}});
  });
  await page.goto('/');
  await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'模块',exact:true}).click();
  await page.getByRole('button',{name:'运行 转换'}).first().click();
  const dialog=page.getByRole('dialog',{name:'转换'});
  const start=dialog.getByRole('button',{name:'开始转换'});
  await dialog.getByLabel(/^数据集名称/).fill('fold_towel_20261020');
  await expect(start).toBeDisabled();
  await dialog.getByLabel('Prompt').fill('拿起毛巾并对折。');
  await start.click();
  await expect(dialog.getByRole('alert')).toHaveText('请选择已结束的采集目录');
  await expect(dialog).toBeVisible();
});

test('new recording binds its name and instruction; a refreshed page exports the finished collection directly',async({page})=>{
  const modules=Object.fromEntries(['retarget','camera','wbc','collection','export'].map(name=>[name,{active:false,owned:false,status:'idle'}]));
  const state:any={target:'robot',assembly:'g1_revo2',conversion_dir:'/data/lerobot',capabilities:{export:true},modules,collections_root:'/data/raw',collection:{}};
  const requests:any[]=[];
  await page.route('**/api/**',async route=>{
    const response=conversionApi(route,state.collection.export_task);if(response)return response;
    const path=new URL(route.request().url()).pathname;
    if(route.request().method()==='POST'){
      const body=route.request().postDataJSON();requests.push({path,body});
      const task=path.split('/')[3];state.modules[task]={active:true,owned:true,status:'running'};
      if(task==='collection')state.collection={output:'/data/raw/'+body.session,export_task:{dataset_name:body.session,instruction:body.instruction}};
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  await page.getByRole('button',{name:'启动流程',exact:true}).click();
  const dialog=page.getByRole('dialog');
  const start=dialog.getByRole('button',{name:'确认并启动'});
  await dialog.getByLabel('任务名 task').fill('fold_towel');
  await expect(start).toBeDisabled();
  await dialog.getByLabel('任务指令 instruction').fill('Fold the blue towel.');
  const path=await dialog.locator('.destination-preview code').innerText();
  const name=path.split('/').at(-1)!;
  expect(path).toBe(state.collections_root+'/'+name);
  expect(name).toMatch(/^fold_towel_[0-9]{8}$/);
  await start.click();
  await expect.poll(()=>requests.some(r=>r.path==='/api/tasks/collection/start')).toBe(true);
  expect(state.collection.export_task).toEqual({dataset_name:name,instruction:'Fold the blue towel.'});
  state.modules.collection={active:false,owned:false,status:'exited'};
  Object.assign(state.collection,{phase:'finished',saved_count:50});
  await page.reload();
  await page.getByRole('button',{name:'转换',exact:true}).click();
  await expect(dialog.locator('.directory-field code')).toHaveText(state.conversion_dir+'/'+name);
  await expect(dialog.getByLabel(/^Prompt/)).toHaveValue('Fold the blue towel.');
  await expect(dialog.getByRole('textbox',{name:'任务名 task'})).toHaveCount(0);
  await dialog.getByRole('button',{name:'取消',exact:true}).click();
  expect(requests.some(r=>r.path==='/api/tasks/export/start')).toBe(false);
  await page.getByRole('button',{name:'转换',exact:true}).click();
  await dialog.getByRole('button',{name:'开始转换'}).click();
  await expect.poll(()=>requests.at(-1).path).toBe('/api/tasks/export/start');
  expect(requests.at(-1).body).toMatchObject({raw_root:'/data/raw/'+name,dataset_name:name,instruction:'Fold the blue towel.'});
});


test('collection toolbar exports an older folder without a current collection',async({page})=>{
  const root='/data/raw',source=root+'/fold_20261020',task={dataset_name:'fold_20261020',instruction:'Fold the towel.'};
  const state={modules:{},collection:{},collections_root:root,sessions:[],conversion_dir:'/data/lerobot',capabilities:{export:true}};
  const posts:any[]=[];
  await page.route('**/api/**',async route=>{
    const response=conversionApi(route,task);if(response)return response;
    const url=new URL(route.request().url());
    if(url.pathname==='/api/directories'){
      const inside=url.searchParams.get('path')===source;
      return route.fulfill({json:{path:inside?source:root,parent:root,is_collection:inside,export_task:inside?task:null,
        sessions:[task.dataset_name],dirs:inside?[]:[{name:task.dataset_name,path:source}]}});
    }
    if(route.request().method()==='POST')posts.push({path:url.pathname,...route.request().postDataJSON()});
    return route.fulfill({json:url.pathname==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const stop=page.getByRole('button',{name:'停止流程',exact:true});
  await expect(stop).toBeDisabled();
  const open=page.getByRole('button',{name:'转换',exact:true});
  await expect(page.locator('.history-head').getByRole('button',{name:'转换',exact:true})).toBeEnabled();
  await open.click();
  const dialog=page.getByRole('dialog',{name:'转换',exact:true});
  await expect(dialog.getByRole('button',{name:'开始转换'})).toHaveCount(0);
  await dialog.getByRole('button',{name:'选择原始采集目录'}).click();
  await page.getByRole('button',{name:'打开文件夹 '+task.dataset_name}).click();
  await page.getByRole('button',{name:'选择此文件夹'}).click();
  await expect(dialog.getByLabel(/^Prompt/)).toHaveValue(task.instruction);
  expect(posts).toHaveLength(0);
  await dialog.getByRole('button',{name:'开始转换'}).click();
  await expect(dialog.getByRole('button',{name:'开始转换'})).toHaveCount(0);
  expect(posts).toHaveLength(1);
  expect(posts[0]).toMatchObject({path:'/api/tasks/export/start',raw_root:source,...task});
});

test('conversion can create a target folder even before the default exists',async({page})=>{
  const task={dataset_name:'fold_20261020',instruction:'Fold the towel.'};
  const source='/data/raw/'+task.dataset_name;
  const state={modules:{},collection:{output:source,export_task:task},collections_root:'/data/raw',
    conversion_dir:'/data/lerobot',capabilities:{export:true}};
  let submitted;
  await page.route('**/api/**',async route=>{
    const response=conversionApi(route,task);if(response)return response;
    const request=route.request(),url=new URL(request.url());
    if(url.pathname==='/api/directories'){
      if(request.method()==='POST'){
        expect(request.postDataJSON()).toMatchObject({parent:'/data',name:'custom'});
        return route.fulfill({json:{path:'/data/custom',parent:'/data',writable:true,empty:true,dirs:[]}});
      }
      const path=url.searchParams.get('path');
      if(path===state.conversion_dir)return route.fulfill({status:409,json:{detail:'目录不存在'}});
      return route.fulfill({json:{path,parent:'/data',writable:path==='/data',dirs:[{name:'readonly',path:'/data/readonly'}]}});
    }
    if(request.method()==='POST'){
      expect(url.pathname).toBe('/api/tasks/export/start');
      submitted=request.postDataJSON();
    }
    return route.fulfill({json:url.pathname==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  await page.locator('.history-head').getByRole('button',{name:'转换'}).click();
  const dialog=page.getByRole('dialog',{name:'转换',exact:true});
  await dialog.getByRole('button',{name:'选择目标目录'}).click();
  const picker=page.getByRole('dialog',{name:'选择工作站文件夹'});
  await picker.getByRole('button',{name:'打开文件夹 readonly'}).click();
  await expect(picker.getByRole('button',{name:'选择此文件夹'})).toBeDisabled();
  await picker.getByRole('button',{name:'上级文件夹'}).click();
  await picker.getByRole('button',{name:'新建文件夹'}).click();
  await expect(picker.getByRole('button',{name:'选择此文件夹'})).toBeDisabled();
  await picker.getByLabel('新文件夹名称').fill('readonly');
  await expect(picker.getByRole('button',{name:'创建',exact:true})).toBeDisabled();
  await picker.getByLabel('新文件夹名称').fill('custom');
  await picker.getByRole('button',{name:'创建',exact:true}).click();
  const child=picker.getByRole('button',{name:'custom',exact:true});
  await expect(child).toHaveAttribute('aria-pressed','true');
  await expect(picker.getByLabel('当前文件夹')).toHaveText('/data');
  await expect(picker).not.toContainText('没有子文件夹');
  await expect(picker).not.toContainText('文件夹是空的');
  await expect(picker.getByRole('status')).toContainText('custom');
  await picker.getByRole('button',{name:'选择此文件夹'}).click();
  await expect(dialog).toContainText('/data/custom/'+task.dataset_name);
  await dialog.getByRole('button',{name:'开始转换'}).click();
  await expect(dialog.getByRole('button',{name:'开始转换'})).toHaveCount(0);
  expect(submitted).toMatchObject({...task,raw_root:source,output_dir:'/data/custom',episodes:episodes.map(e=>e.name)});
  expect(submitted).not.toHaveProperty('prompt');
});
