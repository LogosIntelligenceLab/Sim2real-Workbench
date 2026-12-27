import {test,expect} from '@playwright/test';

test('episode time follows backend duration across reloads, save and next attempt',async({page})=>{
 const state:any={modules:{collection:{status:'running',active:true,owned:true,instance_id:'fixture'}},collections_root:'/tmp/capture',collection:{controllable:true,phase:'collecting',status:{state:'record',episode_index:1,attempt_id:'attempt-1',saved_count:1,num_episodes:50,elapsed_s:65}}};
 await page.route('**/api/**',route=>route.fulfill({json:new URL(route.request().url()).pathname==='/api/status'?state:{ok:true}}));
 await page.goto('/');
 const timer=page.getByLabel('本段录制时长',{exact:true});
 await expect(timer).toHaveText('01:05');
 state.collection.status.elapsed_s=68;
 await expect(timer).toHaveText('01:08');
 await page.reload();
 await expect(timer).toHaveText('01:08');
 Object.assign(state.collection.status,{state:'idle',attempt_id:null,elapsed_s:0});
 await expect(timer).toHaveText('00:00');
 Object.assign(state.collection.status,{state:'record',attempt_id:'attempt-2',elapsed_s:2});
 await expect(timer).toHaveText('00:02');
 delete state.collection.status.elapsed_s;
 await expect(timer).toHaveText('--:--');
 state.collection.status.elapsed_s=null;
 await page.reload();
 await expect(timer).toHaveText('--:--');
});
