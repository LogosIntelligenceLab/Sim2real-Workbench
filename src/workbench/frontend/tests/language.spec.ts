import {test,expect,type Page} from '@playwright/test';
import {readFileSync,readdirSync} from 'node:fs';

test('catalogs have identical keys and interpolation arguments',()=>{
  const folder='./src/i18n/';
  const files=readdirSync(folder+'en').sort();
  expect(files).toEqual(readdirSync(folder+'zh-CN').sort());
  for(const file of files){
    const shape=(locale:string)=>{
      const data=JSON.parse(readFileSync(folder+locale+'/'+file,'utf8'));
      return Object.fromEntries(Object.entries(data).map(([name,value])=>{
        expect(typeof value).toBe('string');
        return [name,(String(value).match(/{{\w+}}/g)||[]).sort()];
      }));
    };
    expect(shape('en'),file).toEqual(shape('zh-CN'));
  }
});

const state={
  target:'simulator',robot:'g1',assembly:'g1',robots:{g1:'G1'},hand_options:{g1:'无'},
  scenes:{empty:'空地'},scene:'empty',input_sources:{file:'文件 · 合成站姿'},input_source:'file',
  recorder_presets:{default:{label:'默认采集'}},recorder_preset:'default',sessions:[],
  collections_root:'/tmp/capture',collection:{},reference_source:'retarget',reference_mode:'retarget',
  reference_status:{mode:'retarget'},modules:{}
};
const picker=(page:Page)=>page.locator('.language-picker select');

test('language menu shows the current language and stays in the top row',async({page})=>{
  await page.route('**/api/status',route=>route.fulfill({json:state}));
  await page.route('**/api/language',route=>route.fulfill({json:{language:'zh-CN'}}));
  await page.goto('/');
  const menu=page.locator('.language-picker');
  await expect(picker(page).locator('option')).toHaveText(['简体中文','English']);
  for(const [language,label] of [['zh-CN','中文'],['en','English']]){
    await picker(page).selectOption(language);
    await expect(menu.locator('span')).toHaveText(label);
    await expect(menu.locator('span')).toBeVisible();
    await expect(menu.locator('svg')).toHaveCount(2);
    for(const width of [320,390,741,834,941,1280]){
      await page.setViewportSize({width,height:800});
      await expect(menu).toBeInViewport({ratio:1});
      const brand=await page.locator('.brand').boundingBox();
      const button=await menu.boundingBox();
      expect(Math.abs(brand!.y+brand!.height/2-button!.y-button!.height/2)).toBeLessThan(2);
      expect(await page.locator('.topbar').evaluate(el=>el.scrollWidth-el.clientWidth)).toBe(0);
    }
  }
});

test.describe('browser preference',()=>{
  test.use({locale:'en-US'});
  test('English on first use, translated profiles, manual preference persists',async({page})=>{
    await page.route('**/api/status',route=>route.fulfill({json:state}));
    await page.goto('/');
    await expect(page.getByLabel('Language',{exact:true})).toHaveValue('en');
    await expect(page.locator('.target-switch button')).toHaveText(['Sim','Real']);
    await expect(page.getByLabel('Hand assembly')).toContainText('None');
    await expect(page.getByLabel('Recording profile',{exact:true})).toContainText('Default recording');
    await expect(page.getByLabel('Simulation scene')).toContainText('Empty');
    await expect(page.getByRole('button',{name:'Start workflow',exact:true})).toBeEnabled();
    await expect(page.locator('main')).not.toContainText(/\p{Script=Han}/u);
    await page.getByRole('button',{name:'Select save folder'}).click();
    await page.getByLabel('Instruction',{exact:true}).fill('拿起杯子');
    const second=await page.context().newPage();
    await second.route('**/api/status',route=>route.fulfill({json:state}));
    await second.goto('/');
    await picker(second).selectOption('zh-CN');
    await expect(page.getByLabel('任务指令 instruction')).toHaveValue('拿起杯子');
    await page.keyboard.press('Escape');
    await expect(page.locator('html')).toHaveAttribute('lang','zh-CN');
    await page.reload();
    await expect(page.getByLabel('语言',{exact:true})).toHaveValue('zh-CN');
    await expect(page.getByRole('button',{name:'启动流程',exact:true})).toBeEnabled();
  });
});

test('all four viewers and a detached preview switch in place, including new telemetry',async({page,context})=>{
  const loads:string[]=[],writes:string[]=[];
  const pages:Record<string,string>={
    camera:'<img id="camera"><input placeholder="搜索相机 topic"><select aria-label="相机 topic"><option>/相机/test</option><option>/wrist</option></select><summary>相机预览 1/3 · 上限 10 FPS · 查看连接与设置</summary>',
    smpl:'<canvas></canvas><strong>诊断详情</strong><p>等待 PICO 输入…</p>',
    simulator:'<canvas></canvas><button>Reset sim</button>',
    reference:'<canvas></canvas><label>Track Root</label><textarea>等待 PICO 输入…</textarea>'
  };
  const modules=Object.fromEntries(Object.keys(pages).map(id=>[id==='reference'?'retarget':id,
    {active:true,status:'running',owned:true,instance_id:id,viewer_proxy_url:'/viewers/'+id+'/'}]));
  await context.route('**/api/**',route=>{
    if(route.request().method()!=='GET')writes.push(new URL(route.request().url()).pathname);
    return route.fulfill({json:{...state,modules}});
  });
  await context.route('**/viewers/**',route=>{
    const id=new URL(route.request().url()).pathname.split('/')[2];
    loads.push(id);
    return route.fulfill({contentType:'text/html',body:pages[id]});
  });
  await page.goto('/');
  await page.getByRole('button',{name:'四宫格'}).click();
  await page.locator('#viewer-3').selectOption('smpl');
  const frame=(id:string)=>page.frameLocator('iframe[src*="/viewers/'+id+'/"]');
  await expect(frame('reference').locator('label')).toHaveText('跟踪根节点');
  await expect(frame('simulator').locator('button')).toHaveText('重置仿真');
  await frame('camera').locator('select').selectOption('/wrist');
  await expect(frame('smpl').locator('strong')).toHaveText('诊断详情');
  const popupPromise=page.waitForEvent('popup');
  await page.getByRole('link',{name:'在新窗口打开 PICO SMPL'}).click();
  const popup=await popupPromise;
  await expect(popup.frameLocator('iframe').locator('strong')).toHaveText('诊断详情');
  const initial=loads.slice();
  await picker(page).selectOption('en');
  await expect(frame('smpl').locator('strong')).toHaveText('Diagnostics');
  await expect(popup.frameLocator('iframe').locator('strong')).toHaveText('Diagnostics');
  await expect(frame('camera').getByLabel('Camera topic')).toHaveValue('/wrist');
  await expect(frame('camera').locator('summary')).toContainText('Camera 1/3');
  await expect(frame('simulator').locator('button')).toHaveText('Reset sim');
  await expect(frame('reference').locator('label')).toHaveText('Track Root');
  await expect(frame('reference').locator('textarea')).toHaveValue('等待 PICO 输入…');
  await frame('smpl').locator('p').evaluate(el=>{el.textContent='ROS 接收：29.5 FPS';});
  await expect(frame('smpl').locator('p')).toHaveText('ROS input: 29.5 FPS');
  await picker(page).selectOption('zh-CN');
  await expect(frame('smpl').locator('p')).toHaveText('ROS 接收：29.5 FPS');
  await expect(frame('camera').locator('select')).toHaveValue('/wrist');
  expect(loads).toEqual(initial);
  await expect.poll(()=>writes).toEqual(['/api/language','/api/language']);
});

test('language changes keep the active episode and do not submit a command',async({page})=>{
  const writes:string[]=[];
  await page.route('**/api/**',route=>{
    if(route.request().method()!=='GET')writes.push(new URL(route.request().url()).pathname);
    return route.fulfill({json:{...state,modules:{
      collection:{status:'running',owned:true,active:true,instance_id:'session'},
      wbc:{status:'unavailable',active:false,reason:'fallback',reason_code:'controllerMissing'}},
      collection:{output:'/tmp/capture/demo',phase:'collecting',controllable:true,status:{
        state:'record',attempt_id:'attempt',episode_index:2,saved_count:2,num_episodes:10,elapsed_s:65
      }}}});
  });
  await page.goto('/');
  await expect(page.getByRole('button',{name:'停止并保存',exact:true})).toBeEnabled();
  await picker(page).selectOption('en');
  await expect(page.getByRole('button',{name:'Stop & save',exact:true})).toBeEnabled();
  await expect(page.getByLabel('Episode duration')).toHaveText('01:05');
  await page.getByTitle('View Controller',{exact:true}).click();
  await expect(page.getByText(/Controller executable or robot profile missing/)).toBeVisible();
  await picker(page).selectOption('zh-CN');
  await expect(page.getByRole('button',{name:'停止并保存',exact:true})).toBeEnabled();
  await expect.poll(()=>writes).toEqual(['/api/language','/api/language']);
});

test('Workbench restores the voice language and serializes rapid changes',async({page})=>{
  const writes:string[]=[];
  let saved='en';
  await page.route('**/api/status',route=>route.fulfill({json:state}));
  await page.route('**/api/language',async route=>{
    if(route.request().method()==='POST'){
      const {language}=route.request().postDataJSON();
      if(language==='zh-CN')await new Promise(resolve=>setTimeout(resolve,200));
      saved=language;
      writes.push(saved);
    }
    return route.fulfill({json:{language:saved}});
  });
  await page.goto('/');
  await expect(picker(page)).toHaveValue('en');
  await picker(page).selectOption('zh-CN');
  await picker(page).selectOption('en');
  await expect.poll(()=>writes).toEqual(['zh-CN','en']);
  await page.reload();
  await expect(picker(page)).toHaveValue('en');
});
