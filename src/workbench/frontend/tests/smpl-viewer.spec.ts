import {test,expect} from '@playwright/test';

test('PICO SMPL preview starts only on request and is available in Modules',async({page})=>{
  const idle={status:'idle',active:false,owned:false};
  const state:any={target:'robot',modules:{retarget:idle,planner:idle,camera:idle,wbc:idle,
    collection:idle,export:idle,smpl:idle},collections_root:'/data/raw',sessions:[],collection:{}};
  const starts:string[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(route.request().method()==='POST'){
      starts.push(path);
      state.modules.smpl={status:'running',active:true,owned:true,instance_id:'smpl-one',viewer_proxy_url:'/viewers/smpl/'};
    }
    await route.fulfill({json:path==='/api/status'?state:[]});
  });
  await page.route('**/viewers/smpl/',route=>route.fulfill({contentType:'text/html',
    body:'<html><body><canvas width="300" height="200"></canvas><span class="tabler-icon-cloud-check">Connected</span></body></html>'}));
  await page.goto('/');
  await page.getByLabel('主画面来源').selectOption('smpl');
  await expect(page.getByText('PICO SMPL 未运行')).toBeVisible();
  expect(starts).toEqual([]);
  const run=page.getByRole('button',{name:'运行 PICO SMPL',exact:true});
  await expect(run).toHaveCSS('border-top-style','solid');
  await expect(run).toHaveCSS('border-top-width','1px');
  await expect(page.getByRole('button',{name:'采集日志'})).toHaveCount(0);
  await run.click();
  await expect(page.frameLocator('iframe[title="PICO SMPL 可视化"]').locator('canvas')).toBeVisible();
  expect(starts).toEqual(['/api/tasks/smpl/start']);
  await page.getByRole('navigation',{name:'工作台导航'}).getByRole('button',{name:'模块',exact:true}).click();
  await page.getByRole('button',{name:'查看 PICO SMPL'}).click();
  await expect(page.frameLocator('iframe[title="PICO SMPL 可视化"]').locator('canvas')).toBeVisible();
  await expect(page.getByRole('button',{name:'停止 PICO SMPL'}).first()).toBeEnabled();
});
