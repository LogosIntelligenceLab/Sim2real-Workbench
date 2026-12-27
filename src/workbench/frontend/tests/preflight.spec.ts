import {test,expect} from '@playwright/test';

test('workflow checks before spawning, supports repair and clears old results',async({page})=>{
  const selection={target:'simulator',assembly:'g1',scene:'empty',wbc_config:'mimiclite_v1_1.yaml',
    reference_mode:'retarget',input_source:'vr',retarget_config:'gmr.json',planner_config:'replay.yaml'};
  const modules:any={};
  for(const name of ['retarget','planner','simulator','wbc','camera','collection'])
    modules[name]={active:false,owned:false,status:'idle'};
  let fixed=false;
  let release!:()=>void;
  const pendingStart=new Promise<void>(resolve=>{release=resolve;});
  let checks=0;
  const starts:string[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/status')return route.fulfill({json:{...selection,capabilities:{preflight:true},
      wbc_configs:['mimiclite_v1_1.yaml','sonic_v1_1.yaml'],collections_root:'/tmp/raw',sessions:[],modules,collection:{}}});
    if(path==='/api/collection/history'){
      const output=new URL(route.request().url()).searchParams.get('path');
      return route.fulfill({json:{output,episodes:[]}});
    }
    if(path==='/api/preflight'){
      checks++;
      return route.fulfill({json:{...selection,ready:fixed,robot:'g1',asset:'g1_29dof',
        reference_policy:'mimiclite',policies:[{name:'mimiclite',type:'tracking',policy_config:'/tmp/model/policy.yaml'}],
        issues:fixed?[]:[{code:'missing_model',message:'mimiclite 模型资源缺失',fix:'导入完整模型包',path:'/tmp/model/policy.yaml'}]}});
    }
    if(path==='/api/wbc/config')selection.wbc_config=route.request().postDataJSON().config;
    if(path.endsWith('/start')){starts.push(path);await pendingStart;return route.fulfill({status:409,json:{detail:'mock stop'}});}
    return route.fulfill({json:{ok:true}});
  });
  await page.goto('/');
  const library=page.locator('.history-head');
  await expect(page.getByLabel('控制配置',{exact:true})).toHaveValue(selection.wbc_config);
  const libraryOffset=()=>library.evaluate(el=>el.getBoundingClientRect().top-document.querySelector('[aria-label="控制配置"]')!.getBoundingClientRect().top);
  const initialPosition=await libraryOffset();
  await page.getByRole('button',{name:'启动流程',exact:true}).click();
  await page.getByRole('textbox',{name:'任务名 task'}).fill('preflight');
  await page.getByLabel('任务指令 instruction').fill('Stand upright.');
  await page.getByRole('button',{name:'确认并启动'}).click();
  const result=page.getByLabel('启动检查结果');
  await expect(result).toContainText('导入完整模型包');
  await expect(result).toContainText('/tmp/model/policy.yaml');
  expect(starts).toEqual([]);
  await result.getByText('查看 JSON').click();
  await expect(result.locator('pre')).toContainText('missing_model');
  fixed=true;
  await expect(page.getByRole('button',{name:'重新检查'})).toHaveCount(0);
  await page.getByRole('button',{name:'启动流程',exact:true}).click();
  await expect(page.getByRole('dialog',{name:'启动采集流程'})).toHaveCount(0);
  await expect.poll(()=>starts).toEqual(['/api/tasks/simulator/start']);
  await expect(result).toHaveCount(0);
  await expect(page.getByText('配置检查通过')).toHaveCount(0);
  expect(await libraryOffset()).toBeCloseTo(initialPosition,0);
  release();
  await expect(page.getByRole('alert')).toContainText('mock stop');
  expect(checks).toBe(2);
  await page.getByLabel('控制配置',{exact:true}).selectOption('sonic_v1_1.yaml');
  await expect(result).toHaveCount(0);
  expect(starts).toEqual(['/api/tasks/simulator/start']);
});

test('live preflight reports realtime denial without starting modules',async({page})=>{
  const selection={target:'robot',assembly:'g1',scene:'empty',wbc_config:'mimiclite_v1_1.yaml',
    reference_mode:'retarget',input_source:'vr',retarget_config:'gmr.json',planner_config:'replay.yaml'};
  const modules=Object.fromEntries(['retarget','planner','simulator','wbc','camera','collection']
    .map(name=>[name,{active:false,owned:false,status:'idle'}]));
  const starts:string[]=[];
  let ready=false;
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/status')return route.fulfill({json:{...selection,capabilities:{preflight:true},
      wbc_configs:['mimiclite_v1_1.yaml'],collections_root:'/tmp/raw',sessions:[],modules,collection:{}}});
    if(path==='/api/preflight')return route.fulfill({json:{...selection,ready,robot:'g1',asset:'g1_29dof',
      policies:[],realtime:ready?'available':'failed',issues:ready?[]:[{code:'realtime_failed',
        message:'实时调度检查失败',fix:'核对 chrt',path:'configs/robots/g1/wbc/mimiclite_v1_1.yaml'}]}});
    if(path.endsWith('/start'))starts.push(path);
    return route.fulfill({json:{ok:true}});
  });
  await page.goto('/');
  await expect(page.getByRole('button',{name:'启动前检查'})).toHaveCount(0);
  await page.getByRole('button',{name:'启动流程',exact:true}).click();
  await page.getByRole('textbox',{name:'任务名 task'}).fill('guard');
  await page.getByLabel('任务指令 instruction').fill('Stand upright.');
  await page.getByRole('button',{name:'确认并启动'}).click();
  const result=page.getByLabel('启动检查结果');
  await expect(result).toContainText('实时调度检查失败');
  await expect(page.getByLabel('任务与配置').getByRole('alert')).toHaveCount(0);
  expect(starts).toEqual([]);
});
