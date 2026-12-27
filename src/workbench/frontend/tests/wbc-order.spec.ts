import {test,expect} from '@playwright/test';

for(const tracking of ['mimiclite','custom_tracker'])test(`WBC controls keep display order with unordered live states (${tracking})`,async({page})=>{
 const state:any={target:'robot',assembly:'g1_revo2',modules:{wbc:{active:true,status:'running',owned:true}},collections_root:'/tmp/capture',collection:{},
  policy:{reference_state:tracking},
  wbc_control:{states:['fixstand',tracking,'passive','velocity'],state:'velocity',allowed:['passive',tracking],stream_id:'test-stream',keyboard_velocity:false}};
 const posts:any[]=[];
 await page.route('**/api/**',async route=>{
  if(route.request().method()==='POST')posts.push({path:new URL(route.request().url()).pathname,body:route.request().postDataJSON()});
  await route.fulfill({json:new URL(route.request().url()).pathname==='/api/status'?state:{ok:true}});
 });
 await page.goto('/');
 const panel=page.getByRole('region',{name:'控制器状态控制'});
 await expect(panel.getByRole('button')).toHaveText(['阻尼','站立准备','速度控制','参考跟踪']);
 await expect(panel.getByRole('button',{name:'站立准备',exact:true})).toBeDisabled();
 await expect(panel.getByRole('button',{name:'速度控制',exact:true})).toBeDisabled();
 await panel.getByRole('button',{name:'阻尼',exact:true}).click();
 await expect(panel.getByRole('button',{name:'参考跟踪',exact:true})).toBeEnabled();
 await panel.getByRole('button',{name:'参考跟踪',exact:true}).click();
 expect(posts).toHaveLength(2);
 expect(posts[0]).toMatchObject({path:'/api/wbc/mode',body:{state:'passive',expected_state:'velocity',stream_id:'test-stream'}});
 expect(posts[1]).toMatchObject({path:'/api/wbc/mode',body:{state:tracking,expected_state:'velocity',stream_id:'test-stream'}});
});

test('plugin roles drive controls without filename conventions',async({page})=>{
 const state={target:'simulator',assembly:'g1',modules:{wbc:{active:true,status:'running',owned:true}},
  wbc_configs:['local.yaml'],wbc_config:'local.yaml',collection:{},collections_root:'/tmp/capture',
  policy:{reference_state:'track',states:{track:{role:'tracking'},fixstand:{role:'stand'},passive:{role:'passive'}}},
  wbc_control:{state:'fixstand',allowed:['track'],stream_id:'test-stream',stand_complete:true}};
 const commands:any[]=[];
 await page.route('**/api/**',route=>{
  if(route.request().method()==='POST')commands.push(route.request().postDataJSON());
  return route.fulfill({json:state});
 });
 await page.goto('/');
 const panel=page.getByRole('region',{name:'控制器状态控制'});
 await expect(panel.getByRole('button')).toHaveText(['阻尼','站立准备','参考跟踪']);
 await panel.getByRole('button',{name:'参考跟踪',exact:true}).click();
 await expect.poll(()=>commands[0]).toMatchObject({state:'track',expected_state:'fixstand',stream_id:'test-stream'});
});

test('WBC waits quietly for its first status and only enables confirmed controls',async({page})=>{
  const state:any={target:'robot',modules:{wbc:{active:true,status:'running',owned:true}},
    collections_root:'/tmp/capture',collection:{},wbc_config:'local.yaml',wbc_configs:['local.yaml'],
    policy:{states:{passive:{role:'passive'},fixstand:{role:'stand'}}}};
  await page.route('**/api/**',route=>{
    expect(route.request().method()).toBe('GET');
    return route.fulfill({json:state});
  });
  await page.goto('/');
  const panel=page.getByRole('region',{name:'控制器状态控制'});
  const mode=panel.getByRole('status');
  const stand=panel.getByRole('button',{name:'站立准备',exact:true});
  await expect(mode).toHaveText('—');
  await expect(stand).toBeDisabled();
  await expect(page.getByText(/未收到控制器控制接口|等待控制接口/)).toHaveCount(0);
  const height=(await panel.boundingBox())!.height;
  state.wbc_control={state:'passive',allowed:['fixstand'],stream_id:'fixture'};
  await expect(mode).toHaveText('阻尼');
  await expect(stand).toBeEnabled();
  expect((await panel.boundingBox())!.height).toBe(height);
  delete state.wbc_control.state;
  await expect(mode).toHaveText('—');
  await expect(stand).toBeDisabled();
});
