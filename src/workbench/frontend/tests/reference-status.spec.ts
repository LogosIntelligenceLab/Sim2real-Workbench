import {test,expect} from '@playwright/test';

for(const reason of ['candidate_error','retarget_error','planner_error'])test(`Reference reports ${reason} and clears recovered errors`,async({page})=>{
  const mode=reason==='planner_error'?'planner':'retarget';
  const reference={status:'running',active:true,owned:true,instance_id:'reference-status'};
  const state:any={target:'robot',assembly:'g1',reference_source:mode,
    reference_status:{mode,requested_mode:mode,holding:true,holding_reason:'等待有效参考',[reason]:'测试参考错误'},
    modules:{retarget:reference,planner:reference,camera:{status:'idle',active:false},wbc:{status:'idle',active:false},collection:{status:'idle',active:false}},
    capabilities:{export:true},conversion_dir:'/data/lerobot',collections_root:'/tmp/capture',sessions:[],collection:{}};
  await page.route('**/api/**',route=>route.fulfill({json:route.request().url().endsWith('/api/status')?state:[]}));
  await page.goto('/');
  const notice=page.getByLabel('Reference 状态',{exact:true});
  await expect(notice).not.toContainText('参考保持中');
  await expect(notice).toContainText('测试参考错误');
  const actions=page.getByRole('button',{name:'转换',exact:true});
  state.reference_status={mode,requested_mode:mode,holding:true,holding_reason:'人体输入已过期'};
  await expect(notice).toHaveCount(0);
  const bounds=await actions.boundingBox();
  for(const update of [{holding:false},{holding:true,paused:true}]){
    state.reference_status={mode,requested_mode:mode,...update};
    await page.waitForResponse(r=>r.url().endsWith('/api/status'));
    await expect(notice).toHaveCount(0);
    expect(await actions.boundingBox()).toEqual(bounds);
  }
  await actions.click();
  await expect(page.getByRole('dialog',{name:'转换'})).toBeVisible();
});
