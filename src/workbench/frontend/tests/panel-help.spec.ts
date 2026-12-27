import {test,expect,type Page} from '@playwright/test';

async function setup(page:Page,hybrid=false){
  const requests:string[]=[];
  const active={active:true,status:'running',owned:true};
  const state={
    target:'simulator',assembly:'g1',capabilities:{pico_guide:true},scene:'empty',collection:{},sessions:[],collections_root:'/tmp/raw',
    reference_mode:'retarget',reference_source:'retarget',input_source:'vr',
    reference_status:{mode:'retarget',requested_mode:hybrid?'retarget+planner':'retarget',
      pico_buffer:{enabled:true,latest_frame:true,delay_ms:0,sample_input_age_ms:3.25},
      hybrid_upper_held:hybrid,hybrid_upper_hold_ticks:12,holding:!hybrid,holding_reason:'PICO 缓冲不足，保持最后身体与抓握目标'},
    modules:{retarget:active,wbc:{...active,command:['wbc','--config','mimiclite_v1_1.yaml']}},
    policy:{states:{velocity:{role:'velocity'},mimiclite:{role:'tracking'}}},
    wbc_config:'mimiclite_v1_1.yaml',wbc_control:{state:'passive',allowed:['fixstand'],states:['passive','fixstand','velocity']}
  };
  await page.route('**/api/**',route=>{
    if(route.request().method()!=='GET')requests.push(route.request().url());
    return route.fulfill({json:state});
  });
  await page.goto('/');
  await expect(page.getByRole('button',{name:hybrid?'上身保持中':'参考保持中',includeHidden:true})).toHaveCount(1);
  return requests;
}

test('Hybrid distinguishes a held upper body from stopped playback',async({page})=>{
  await setup(page,true);
  await expect(page.getByRole('button',{name:'参考保持中'})).toHaveCount(0);
  await page.getByRole('button',{name:'上身保持中'}).click();
  await expect(page.getByRole('tooltip')).toContainText('脚步仍由 Planner 推进');
  await expect(page.getByRole('tooltip')).toContainText('12 帧');
});

test('inspector explains locked settings and hold reasons without moving the controls',async({page})=>{
  const requests=await setup(page);
  const info=page.getByRole('button',{name:'动作参考说明'});
  const tip=page.getByRole('tooltip');
  const config=page.getByLabel('Retarget 配置',{exact:true});
  const before=await config.boundingBox();
  await expect(config).toBeDisabled();
  await expect(tip).toHaveCount(0);
  await info.hover();
  await expect(tip).toContainText('更换模型配置');
  await expect(tip).toContainText('最新有效帧');
  await expect(tip).toBeInViewport({ratio:1});
  expect(await config.boundingBox()).toEqual(before);
  await page.mouse.move(10,10);
  await expect(tip).toHaveCount(0);
  await info.focus();
  await expect(tip).toBeVisible();
  await page.keyboard.press('Escape');
  await expect(tip).toHaveCount(0);
  await page.getByRole('button',{name:'参考保持中'}).click();
  await expect(tip).toContainText('PICO 缓冲不足');
  await page.getByRole('heading',{name:'当前任务'}).click();
  await expect(tip).toHaveCount(0);
  expect(requests).toEqual([]);
});

test.describe('touch hints',()=>{
  test.use({hasTouch:true,viewport:{width:320,height:658}});
  test('tap toggles the detail and keeps it inside the viewport',async({page})=>{
    const requests=await setup(page);
    await page.getByRole('button',{name:/展开配置/}).tap();
    const hold=page.getByRole('button',{name:'参考保持中'});
    await hold.tap();
    await expect(page.getByRole('tooltip')).toContainText('PICO 缓冲不足');
    await hold.tap();
    const info=page.getByRole('button',{name:'控制器说明'});
    await info.tap();
    const tip=page.getByRole('tooltip');
    await expect(tip).toContainText('W/S');
    await expect(tip).toBeInViewport({ratio:1});
    await info.tap();
    await expect(tip).toHaveCount(0);
    await page.getByRole('button',{name:'采集流程说明'}).tap();
    await expect(tip).toContainText('启动流程');
    expect(requests).toEqual([]);
  });
});
