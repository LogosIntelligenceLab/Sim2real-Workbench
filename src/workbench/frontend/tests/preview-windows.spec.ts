import catalog from './catalog';
import {test,expect} from '@playwright/test';

const wrist='/camera/left_wrist/image_raw/compressed';
const overhead='/rig/overhead/image_raw/compressed';
const state={
  target:'simulator',assembly:'g1',scene:'empty',sessions:[],collections_root:'/tmp/capture',collection:{},
  modules:{camera:{status:'running',active:true,owned:true,instance_id:'camera-1',viewer_proxy_url:'/viewers/camera/'}}
};

test('topic selection belongs to the embedded camera viewer only',async({page})=>{
  const requests:string[]=[];
  await page.route('**/api/status',route=>route.fulfill({json:state}));
  await page.route('**/viewers/camera/**',route=>{
    requests.push(route.request().url());
    return route.fulfill({contentType:'text/html',body:'<select aria-label="相机话题"><option>手腕</option><option>头部</option></select>'});
  });
  await page.goto('/');
  const second=page.getByLabel('副画面来源');
  await expect(second).toHaveValue('camera');
  await expect(second.locator('optgroup')).toHaveCount(0);
  await expect(second.locator('option')).toHaveText(['MuJoCo 仿真','Reference Motion','PICO SMPL','相机预览']);
  const picker=page.frameLocator('iframe[title="相机预览 可视化"]').getByLabel('相机话题');
  await picker.selectOption({label:'头部'});
  await expect(picker).toHaveValue('头部');
  expect(requests.every(url=>url.endsWith('/viewers/camera/'))).toBeTruthy();
});

test('single view shows only its source menu in both languages',async({page})=>{
  await page.route('**/api/status',route=>route.fulfill({json:{...state,modules:{}}}));
  await page.route('**/api/language',route=>route.fulfill({json:{language:'zh-CN'}}));
  await page.goto('/');
  await page.getByRole('button',{name:'单画面',exact:true}).click();
  const stage=page.locator('.preview-stage');
  const source=stage.getByRole('combobox');
  await expect(source).toHaveCount(1);
  await expect(stage.getByRole('button',{name:/窗口 ?[0-9]/})).toHaveCount(0);
  await expect(stage.locator('.viewer-heading')).not.toContainText(/0[1-4]/);
  await expect(source.locator('option:checked')).toHaveText('MuJoCo 仿真');
  await source.selectOption('camera');
  await expect(source.locator('option:checked')).toHaveText('相机预览');
  await page.locator('.language-picker select').selectOption('en');
  await expect(source).toHaveAccessibleName('Main view source');
  await expect(source.locator('option:checked')).toHaveText('Camera preview');
  await expect(stage.getByRole('button',{name:/^(View|Window) [0-9]/})).toHaveCount(0);
  await page.setViewportSize({width:390,height:844});
  await expect(source).toHaveCount(1);
  await expect(source).toHaveValue('camera');
  await page.getByRole('button',{name:'Split',exact:true}).click();
  await expect(stage.getByRole('combobox')).toHaveCount(2);
  await expect(stage.getByRole('button',{name:'Make Camera preview the main view'})).toBeVisible();
});

test('library is visible and scrollable before clicking its shortcut',async({page})=>{
  await page.route('**/api/status',route=>route.fulfill({json:{...state,modules:{}}}));
  await page.goto('/');
  for(const width of [1340,390]){
    await page.setViewportSize({width,height:860});
    await page.locator('main').evaluate(el=>el.scrollTop=0);
    await expect(page.locator('.history-head h2')).toBeInViewport({ratio:1});
    await page.mouse.move(width/2,380);
    await page.mouse.wheel(0,650);
    await expect(page.locator('.history-panel .empty')).toBeInViewport({ratio:1});
  }
});

test.describe('touch layout',()=>{
  test.use({hasTouch:true});
  for(const [width,height] of [[320,658],[390,844],[740,370],[834,1112],[1024,768]]){
    test('reachable controls at '+width+' × '+height,async({page})=>{
      await page.setViewportSize({width,height});
      await page.route('**/api/status',route=>route.fulfill({json:state}));
      await page.route('**/viewers/camera/**',route=>route.fulfill({json:{topics:[]}}));
      await page.goto('/');
      await expect(page).toHaveTitle('Sim2real Workbench');
      await expect(page.locator('.brand')).toHaveText('Sim2real Workbench');
      await expect(page.locator('.brand span')).toBeVisible();
      await expect(page.getByText('仿真 · G1',{exact:true})).toBeVisible();
      await expect(page.locator('.collection-view')).toHaveCount(width<=700?1:2);
      for(const name of ['采集','模块','说明']){
        await page.getByRole('navigation').getByRole('button',{name,exact:true}).tap();
        if(name!=='说明')await expect(page.getByRole('button',{name:'启动流程',exact:true})).toBeInViewport({ratio:1});
        for(const selector of ['header.topbar','main','footer.recording-bar']){
          const item=page.locator(selector);
          if(await item.count())expect(await item.evaluate(el=>el.scrollWidth-el.clientWidth),name+' '+selector).toBeLessThanOrEqual(1);
        }
      }
    });
  }
});

test('multi-view layout swaps live Viser panes in place and restores choices',async({page})=>{
  const mutations:string[]=[];
  const live=(name:string)=>({status:'running',active:true,instance_id:name,viewer_proxy_url:'/viewers/'+name+'/'});
  await page.route('**/api/**',route=>{
    if(route.request().method()!=='GET')mutations.push(route.request().url());
    return route.fulfill({json:{...state,modules:{...state.modules,simulator:live('simulator'),retarget:live('reference')}}});
  });
  await page.route('**/viewers/**',route=>route.request().url().endsWith('topics.json')
    ?route.fulfill({json:{topics:[wrist,overhead]}})
    :route.fulfill({contentType:'text/html',body:'<canvas></canvas><div><button>GUI</button><span class="tabler-icon-cloud-check"></span></div>'}));
  await page.goto('/');
  const layout=(name:string)=>page.getByRole('button',{name,exact:true}).click();
  await layout('双画中画');
  const reference=page.locator('iframe[title="Reference Motion 可视化"]');
  await expect(page.locator('.collection-view')).toHaveCount(3);
  const frame=page.frameLocator('iframe[title="Reference Motion 可视化"]');
  await expect(page.getByRole('button',{name:/Viser 控件/})).toHaveCount(0);
  await expect(frame.getByText('GUI')).toBeVisible();
  await reference.evaluate(el=>{(el as HTMLIFrameElement).contentDocument!.body.dataset.pose='kept'});
  await page.locator('.home-modules button').filter({hasText:'动作参考'}).click();
  const details=page.getByRole('region',{name:'模块详情'});
  await expect(details.getByRole('tab',{name:'运行状态'})).toHaveAttribute('aria-selected','true');
  await details.getByRole('button',{name:'关闭模块详情'}).click();
  await layout('将 Reference Motion 设为主画面');
  await layout('一主两副');
  await expect(frame.getByText('GUI')).toBeVisible();
  await expect(page.locator('[data-position="0"] iframe')).toHaveAttribute('title','Reference Motion 可视化');
  expect(await reference.evaluate(el=>(el as HTMLIFrameElement).contentDocument!.body.dataset.pose)).toBe('kept');
  await layout('四宫格');
  await page.locator('#viewer-3').selectOption('camera');
  await page.reload();
  await expect(page.locator('.collection-view iframe')).toHaveCount(4);
  await expect(page.locator('#viewer-3')).toHaveValue('camera');
  await layout('单画面');
  await expect(page.locator('.collection-view iframe')).toHaveCount(1);
  await expect(page.getByLabel('主画面来源')).toHaveValue('reference');
  await expect(page.locator('.viewer-selector')).toHaveCount(1);
  expect(mutations).toEqual([]);
});

test('a live reference starts side by side and the full policy list remains accessible',async({page})=>{
  const writes:string[]=[];
  const active={...state,catalog,modules:{...state.modules,retarget:{active:true,status:'running',owned:true,instance_id:'ref-1'}},
    wbc_config:'mimiclite_v1_1.yaml',wbc_configs:[...Object.keys(catalog.policies),'custom.yaml']};
  await page.route('**/api/**',route=>{
    if(route.request().method()!=='GET')writes.push(route.request().url());
    return route.fulfill({json:active});
  });
  await page.goto('/');
  await expect(page.getByRole('button',{name:'双画面',exact:true})).toHaveAttribute('aria-pressed','true');
  const panes=page.locator('.collection-view');
  await expect(panes).toHaveCount(2);
  const [left,right]=await panes.evaluateAll(els=>els.map(el=>el.getBoundingClientRect().toJSON()));
  expect(right.left).toBeGreaterThanOrEqual(left.right);
  expect(right.top).toBe(left.top);
  expect(right.width).toBeCloseTo(left.width,0);
  const config=page.getByLabel('控制配置',{exact:true});
  await expect(config.locator('option')).toHaveText(['Anchor 1','Humaniom-WBC v1.0','MimicLite v1.1','ScaleBFM XL','SONIC v1.1','custom.yaml']);
  await page.getByRole('button',{name:'控制器说明'}).click();
  for(const name of ['MimicLite v1.1','SONIC v1.1','Anchor 1','ScaleBFM XL']){
    await expect(page.getByRole('link',{name,exact:true})).toHaveAttribute('href',/^https:\/\//);
  }
  await page.keyboard.press('Escape');
  await expect(config.locator('option[value="custom.yaml"]')).toHaveCount(1);
  await expect(config).toHaveValue('mimiclite_v1_1.yaml');
  expect(writes).toEqual([]);
});

test('short Hybrid layout leaves the entire control selector clickable',async({page})=>{
  const data={...state,catalog,modules:{},reference_mode:'retarget+planner',input_source:'vr',
    retarget_config:'tracking.json',hybrid_retarget_configs:['tracking.json'],
    planner_config:'walk.yaml',hybrid_planner_configs:['walk.yaml'],
    wbc_config:'mimiclite_v1_1.yaml',wbc_configs:Object.keys(catalog.policies),
    recorder_preset:'default',recorder_presets:{default:{label:'默认采集'}}};
  await page.route('**/api/**',route=>{
    if(new URL(route.request().url()).pathname==='/api/wbc/config')
      data.wbc_config=route.request().postDataJSON().config;
    return route.fulfill({json:data});
  });
  await page.setViewportSize({width:1024,height:650});
  await page.goto('/');
  const config=page.getByLabel('控制配置',{exact:true});
  await expect(config).toBeInViewport({ratio:1});
  expect(await config.evaluate(el=>{
    const r=el.getBoundingClientRect();
    return document.elementFromPoint(r.right-10,r.bottom-4)===el;
  })).toBe(true);
  await config.selectOption({label:'Humaniom-WBC v1.0'});
  await expect.poll(()=>data.wbc_config).toBe('humaniom.yaml');
});

test('episode list scrolls independently without shifting controls, header or preview',async({page})=>{
  const episodes=Array.from({length:30},(_,i)=>({name:'episode_'+String(i).padStart(6,'0'),start_id:String(i+1),duration_s:2.4}));
  await page.route('**/api/status',route=>route.fulfill({json:{...state,modules:{},
    collection:{output:'/tmp/capture/test',episodes,saved_count:episodes.length,phase:'finished'}}}));
  await page.setViewportSize({width:1360,height:820});
  await page.goto('/');
  const panel=page.locator('.inspector .collection-folder + .history-panel');
  await expect(panel.locator('.episode-row')).toHaveCount(30);
  await expect(panel.locator('.episode-number').first()).toHaveText('029');
  const positions=()=>page.locator('.center-stage, .collection-setup, .control-settings .group, .collection-folder, .history-head')
    .evaluateAll(els=>els.map(el=>el.getBoundingClientRect().toJSON()));
  const initial=await positions();
  const list=panel.getByRole('region',{name:'片段列表'});
  await list.hover();
  await page.mouse.wheel(0,2000);
  await expect(panel.locator('.episode-row').last()).toBeInViewport({ratio:1});
  await page.mouse.wheel(0,700);
  await expect(panel.locator('.history-head')).toBeInViewport({ratio:1});
  expect(await positions()).toEqual(initial);
  await panel.locator('.episode-more').last().click();
  const check=page.getByRole('button',{name:'校验 episode_000000'});
  await expect(check).toBeInViewport({ratio:1});
  await page.keyboard.press('Escape');
  await expect(check).toHaveCount(0);
  expect(await positions()).toEqual(initial);
  expect(await page.locator('main').evaluate(el=>el.scrollHeight-el.clientHeight)).toBeLessThanOrEqual(1);
  await page.getByRole('button',{name:'片段库',exact:true}).click();
  await expect(panel.locator('.episode-row').first()).toBeInViewport({ratio:1});
  expect(await positions()).toEqual(initial);
  await expect(list).toBeFocused();
});
