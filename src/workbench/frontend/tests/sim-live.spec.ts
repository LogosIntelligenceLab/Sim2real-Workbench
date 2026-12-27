import {test,expect} from '@playwright/test';
import {writeFileSync} from 'node:fs';

test('real Workbench simulation capture through browser controls',async({page,request})=>{
  test.skip(process.env.SIM2REAL_TEST_WORKBENCH_SIM!=='1','Opt-in isolated Workbench, MuJoCo and MCAP');
  test.setTimeout(360000);
  const id=`ui_sim_${Date.now()}`;
  const owned:Record<string,string>={};
  async function snapshot(){
    const response=await request.get('/api/status');
    expect(response.ok(),await response.text()).toBeTruthy();
    return response.json();
  }
  async function beginEpisode(){
    const [response]=await Promise.all([
      page.waitForResponse(r=>r.url().endsWith('/api/episodes/start')&&r.request().method()==='POST'),
      page.getByRole('button',{name:'开始本段',exact:true}).click(),
    ]);
    expect(response.ok(),await response.text()).toBeTruthy();
    await expect.poll(async()=>(await snapshot()).collection.status.state,{timeout:15000}).toBe('record');
  }
  async function remember(name:string){
    await expect.poll(async()=>{const m=(await snapshot()).modules[name];if(m.active&&m.owned)owned[name]=m.instance_id;return !!owned[name];},{timeout:15000}).toBeTruthy();
  }
  try {
    const initial=await snapshot();
    expect(Object.values(initial.modules).some((m:any)=>m.active)).toBeFalsy();
    await page.goto('/');
    if(initial.target!=='simulator')await page.getByRole('button',{name:'仿真',exact:true}).click();
    await page.getByRole('combobox',{name:'仿真场景'}).selectOption('scene_001');
    await page.getByRole('button',{name:'运行 MuJoCo 仿真',exact:true}).click();
    await remember('simulator');
    await expect.poll(async()=>!!(await snapshot()).modules.simulator.viewer_proxy_url,{timeout:30000}).toBeTruthy();
    await page.getByRole('button',{name:'运行 相机预览',exact:true}).click();
    await remember('camera');
    await expect.poll(async()=>!!(await snapshot()).modules.camera.viewer_proxy_url,{timeout:15000}).toBeTruthy();
    await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'模块',exact:true}).click();
    await page.getByRole('button',{name:'查看 采集器',exact:true}).click();
    await page.getByRole('button',{name:'运行 采集器',exact:true}).last().click();
    await page.getByRole('textbox',{name:'任务名 task'}).fill(id);
    await page.getByLabel('任务指令 instruction').fill('Walk forward.');
    await page.getByRole('spinbutton',{name:'目标录制段数'}).fill('3');
    await page.getByRole('button',{name:'验证并启动采集',exact:true}).click();
    await remember('collection');
    await expect.poll(async()=>(await snapshot()).collection.controllable,{timeout:20000}).toBeTruthy();
    await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'采集',exact:true}).click();
    // Software WebGL can hold the renderer while MuJoCo loads its first scene.
    const simulator=page.frameLocator('iframe[title="MuJoCo 仿真 可视化"]');
    const camera=page.frameLocator('iframe[title="相机预览 可视化"]').locator('img#camera');
    await Promise.all([
      expect(simulator.locator('canvas').first()).toBeVisible({timeout:45000}),
      expect.poll(()=>camera.evaluate((img:HTMLImageElement)=>img.naturalWidth),{timeout:45000}).toBeGreaterThan(0),
    ]);
    await page.getByRole('button',{name:'Reset 仿真',exact:true}).click();
    await beginEpisode();
    await expect(page.getByRole('button',{name:'Reset 仿真',exact:true})).toBeDisabled();
    await page.waitForTimeout(4000);
    const blocked=await request.post('/api/simulator/reset',{data:{request_id:'blocked-'+Date.now(),instance_id:owned.simulator}});
    expect(blocked.status()).toBe(409);
    await expect(simulator.getByRole('button',{name:'重置仿真',exact:true})).toBeDisabled();
    await expect(simulator.getByText('相机跟随',{exact:true})).toBeVisible();
    const image=await camera.elementHandle();
    const canvas=await simulator.locator('canvas').first().elementHandle();
    const attempt=(await snapshot()).collection.status.attempt_id;
    await page.getByLabel('语言',{exact:true}).selectOption('en');
    await expect(page.getByRole('button',{name:'Stop & save',exact:true})).toBeEnabled();
    await expect(page.frameLocator('iframe[src*="/viewers/simulator/"]').getByRole('button',{name:'Reset sim',exact:true})).toBeDisabled();
    await page.getByLabel('Language',{exact:true}).selectOption('zh-CN');
    expect(await image!.evaluate(el=>el.isConnected)).toBe(true);
    expect(await canvas!.evaluate(el=>el.isConnected)).toBe(true);
    expect((await snapshot()).collection.status.attempt_id).toBe(attempt);
    await page.screenshot({path:test.info().outputPath('live-recording.png'),fullPage:true});
    await page.getByRole('button',{name:'停止并保存',exact:true}).click();
    await expect.poll(async()=>(await snapshot()).collection.status.saved_count).toBe(1);
    await expect(page.getByRole('button',{name:'Reset 仿真',exact:true})).toBeEnabled();
    await page.getByRole('button',{name:'片段库',exact:true}).click();
    await page.getByRole('button',{name:'片段操作 episode_000000'}).click();
    await page.getByRole('button',{name:'校验 episode_000000'}).click();
    const row=page.locator('.episode-row').first();
    await expect(row.locator('summary')).toContainText('项必需信号');
    await row.locator('summary').click();
    await expect(row.getByText('/robot/reference',{exact:true})).toBeVisible();
    await expect(row.getByText('缺少可选信号')).toBeVisible();
    const reset=await request.post('/api/simulator/reset',{data:{request_id:'reset-'+Date.now(),instance_id:owned.simulator}});
    expect(reset.ok()).toBeTruthy();
    expect((await reset.json()).scene).toBe('scene_001');
    await beginEpisode();
    await page.waitForTimeout(2000);
    await page.getByRole('button',{name:'丢弃本段',exact:true}).click();
    await expect.poll(async()=>(await snapshot()).collection.status.state).toBe('idle');
    const first=(await snapshot()).collection;
    expect(first.status.saved_count).toBe(1);
    await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'模块',exact:true}).click();
    await page.getByRole('button',{name:'停止 采集器',exact:true}).first().click();
    await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'采集',exact:true}).click();
    await expect.poll(async()=>(await snapshot()).modules.collection.active).toBeFalsy();
    const resume=await request.post('/api/tasks/collection/start',{data:{
      request_id:'resume-'+Date.now(),target:'simulator',assembly:initial.assembly,scene:'scene_001',
      input_source:'vr',collections_dir:initial.collections_root,session:first.output.split('/').pop(),
      resume:true,num_episodes:3}});
    expect(resume.ok(),await resume.text()).toBeTruthy();
    delete owned.collection;
    await remember('collection');
    await expect.poll(async()=>(await snapshot()).collection.controllable).toBeTruthy();
    expect((await snapshot()).collection.status.saved_count).toBe(1);
    await beginEpisode();
    await page.waitForTimeout(4000);
    await page.getByRole('button',{name:'停止流程',exact:true}).click();
    await expect.poll(async()=>Object.values((await snapshot()).modules).some((m:any)=>m.active),{timeout:30000}).toBeFalsy();
    const final=await snapshot();
    expect(final.collection.status.saved_count).toBe(2);
    expect(final.collection.phase).toBe('finished');
    expect(final.collection.episodes).toHaveLength(2);
    expect(final.collection.output).toBe(first.output);
    for(const episode of final.collection.episodes){
      const response=await request.post('/api/episodes/verify',{data:{
        output:first.output,name:episode.name,start_id:episode.start_id}});
      expect(response.ok(),await response.text()).toBeTruthy();
      const report=await response.json();
      expect(report.counts['/sim/robot/state']).toBeGreaterThan(0);
      expect(report.missing_required).toContain('/robot/reference');
      expect(report.passed).toBeFalsy();
    }
    expect(final.modules.wbc.active).toBeFalsy();
    writeFileSync(test.info().outputPath('live.json'),JSON.stringify(final,null,2));
  } finally {
    // Only stop instances launched by this isolated server and test.
    const state=await snapshot();
    for(const name of ['collection','wbc','retarget','camera','simulator']){
      const entry=state.modules[name];
      if(entry?.active&&entry.owned&&entry.instance_id===owned[name]){
        await request.post(`/api/tasks/${name}/stop`,{data:{request_id:`cleanup-${name}`,instance_id:entry.instance_id}});
        await expect.poll(async()=>(await snapshot()).modules[name].active,{timeout:25000}).toBeFalsy();
      }
    }
  }
});
