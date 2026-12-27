import {test,expect} from '@playwright/test';
test('Velocity WASD/QE work without activation; editing, blur and mode changes stop input',async({page})=>{
  const state:any={target:'simulator',assembly:'g1',modules:{},collections_root:'/tmp/capture',sessions:[],collection:{},
    wbc_control:{state:'velocity',stream_id:'test',keyboard_velocity:true,states:['velocity'],allowed:[]}};
  for(const task of ['simulator','planner','retarget','wbc','camera','collection','export'])state.modules[task]={status:'idle',active:task==='wbc',owned:false};
  const commands:any[]=[];
  await page.route('**/api/**',async route=>{
    if(route.request().url().endsWith('/api/wbc/velocity'))commands.push(route.request().postDataJSON());
    await route.fulfill({json:route.request().url().endsWith('/api/status')?state:{ok:true}});
  });
  await page.goto('/');
  const status=page.getByLabel('控制器状态控制').getByRole('status');
  await expect(status).toContainText('速度控制');
  await expect(page.getByRole('group',{name:'Velocity 方向键控制'})).toHaveCount(0);
  await page.keyboard.press('ArrowUp');expect(commands).toHaveLength(0);
  for(const [key,forward,left,yaw] of [['w',1,0,0],['s',-1,0,0],['a',0,1,0],['d',0,-1,0],['q',0,0,1],['e',0,0,-1]] as const){
    await page.keyboard.down(key);await expect.poll(()=>commands.at(-1)).toMatchObject({forward,left,yaw});
    await page.keyboard.up(key);await expect.poll(()=>commands.at(-1)).toMatchObject({forward:0,left:0,yaw:0});
  }
  await page.keyboard.down('w');await expect.poll(()=>commands.at(-1)?.forward).toBe(1);
  await page.keyboard.down('s');await expect.poll(()=>commands.at(-1)?.forward).toBe(0);
  await page.keyboard.up('s');await expect.poll(()=>commands.at(-1)?.forward).toBe(1);
  await page.evaluate(()=>window.dispatchEvent(new Event('blur')));
  await expect.poll(()=>commands.at(-1)).toMatchObject({forward:0,left:0,yaw:0});
  await page.keyboard.up('w');
  for(const tag of ['input','textarea','select','div']){
    await page.keyboard.down('w');await expect.poll(()=>commands.at(-1)?.forward).toBe(1);
    await page.evaluate(tag=>{const el=document.createElement(tag);el.id='test-editor';if(tag==='div')el.contentEditable='true';document.body.append(el);el.focus();},tag);
    await expect.poll(()=>commands.at(-1)).toMatchObject({forward:0,left:0,yaw:0});
    await page.keyboard.up('w');const before=commands.length;
    await page.keyboard.press('q');expect(commands.length).toBe(before);
    await page.evaluate(()=>document.getElementById('test-editor')?.remove());
  }
  await page.keyboard.down('e');await expect.poll(()=>commands.at(-1)?.yaw).toBe(-1);
  state.wbc_control.state='passive';await expect(status).toContainText('阻尼');
  await expect.poll(()=>commands.at(-1)).toMatchObject({forward:0,left:0,yaw:0});
  await page.keyboard.up('e');const before=commands.length;
  await page.keyboard.press('q');expect(commands.length).toBe(before);
});
