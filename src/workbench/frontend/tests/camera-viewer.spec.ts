import {test,expect} from '@playwright/test';
import {readFileSync} from 'node:fs';

const html=readFileSync('../../hardware/camera/scripts/camera_viewer.html','utf8');
const head='/camera/head_rgb/image_raw/compressed';
const wrist='/camera/left_wrist_rgb/image_raw/compressed';
const overhead='/rig/overhead/image_raw/compressed';

test('camera controls stay local and language changes preserve the stream',async({page})=>{
  const streams:string[]=[];
  const status={instance_id:'one',ready:true,interval_ms:33.3,fps:30,preview_fps:9.8,preview_fps_limit:10,
    preview_clients_total:1,preview_client_limit:3,viewer_ip:'192.0.2.4',preview_paused:false,
    preview_clients:[{ip:'192.0.2.4',count:1}]};
  await page.route('**/api/**',route=>route.fulfill({json:{
    target:'robot',assembly:'robot',collections_root:'/tmp/capture',collection:{},sessions:[],
    modules:{camera:{status:'running',active:true,owned:true,instance_id:'one',viewer_proxy_url:'/viewers/camera/'}}
  }}));
  await page.route('**/viewers/camera/**',route=>{
    const url=new URL(route.request().url());
    if(url.pathname.endsWith('topics.json'))return route.fulfill({json:{topics:[head,wrist,overhead],default_topic:head,auto_select:true,
      labels:{[head]:{'zh-CN':'头部相机',en:'Head camera'},[wrist]:{'zh-CN':'左腕相机',en:'Left wrist'}}}});
    if(url.pathname.endsWith('status.json'))return route.fulfill({json:status});
    if(url.pathname.endsWith('stream.mjpg')){
      streams.push(url.searchParams.get('topic')!);
      return route.fulfill({contentType:'image/svg+xml',body:'<svg xmlns="http://www.w3.org/2000/svg" width="640" height="480"><rect width="100%" height="100%" fill="#41464b"/></svg>'});
    }
    return route.fulfill({contentType:'text/html',body:html});
  });
  await page.goto('/');
  const pane=page.locator('iframe[src*="/viewers/camera/"]').first();
  const camera=pane.contentFrame();
  await expect(camera.locator('#name')).toHaveText('头部相机');
  await pane.hover();
  await expect(camera.locator('#fps')).toHaveText('9.8 FPS');
  await expect(camera.locator('#viewers')).toBeHidden();
  await expect(camera.locator('#message')).toBeHidden();
  await camera.locator('#source').click();
  await expect(camera.locator('#topics')).toContainText(overhead);
  await camera.getByRole('button',{name:/左腕相机/}).click();
  await expect(camera.locator('#name')).toHaveText('左腕相机');
  await expect.poll(()=>streams.slice()).toEqual([head,wrist]);
  await camera.getByRole('button',{name:'预览设置'}).click();
  await expect(camera.locator('#rate')).toHaveText('30.0 FPS');
  await expect(camera.locator('#viewers')).toContainText('192.0.2.4');
  await page.locator('.language-picker select').selectOption('en');
  await expect(camera.locator('#settings-title')).toHaveText('Preview settings');
  await expect(camera.locator('#viewers')).toContainText('This device');
  await camera.getByRole('button',{name:'Close'}).click();
  await expect(camera.locator('#name')).toHaveText('Left wrist');
  await page.mouse.move(1,1);
  await expect(camera.locator('#toolbar')).toHaveCSS('opacity','0');
  await expect(page.locator('.viewer-connection')).toHaveCount(0);
  expect(streams).toEqual([head,wrist]);
  status.preview_paused=true;
  await expect(camera.getByRole('button',{name:'Resume'})).toBeVisible();
  await expect(page.locator('.viewer-connection')).toHaveCount(0);
});

test('independent camera slots allocate discovered topics and persist explicit duplicates',async({page})=>{
  const sources=['/rig/zoom','/rig/overview','/rig/floor','/rig/ceiling','/rig/spare'].map(id=>id+'/image_raw/compressed');
  let topics=sources.slice(0,1);
  const module={status:'running',active:true,owned:true,instance_id:'initial',viewer_proxy_url:'/viewers/camera/'};
  const state={target:'robot',assembly:'test',scene:'demo',collections_root:'/tmp',collection:{},sessions:[],modules:{camera:module}};
  const commands:string[]=[];
  let loads=0;
  await page.route('**/api/**',route=>{
    if(route.request().method()!=='GET')commands.push(route.request().url());
    return route.fulfill({json:state});
  });
  await page.route('**/viewers/camera/**',route=>{
    const url=new URL(route.request().url());
    if(url.pathname.endsWith('topics.json'))return route.fulfill({json:{topics,default_topic:'',auto_select:true}});
    if(url.pathname.endsWith('status.json'))return route.fulfill({json:{
      instance_id:module.instance_id,ready:true,interval_ms:33.3,fps:30,preview_fps:10,preview_fps_limit:10,
      preview_clients_total:4,preview_client_limit:8,preview_clients:[]
    }});
    if(url.pathname.endsWith('stream.mjpg'))return route.fulfill({contentType:'image/svg+xml',body:'<svg xmlns="http://www.w3.org/2000/svg" width="40" height="30"/>'});
    loads++;
    return route.fulfill({contentType:'text/html',body:html});
  });
  await page.goto('/');
  await page.getByRole('button',{name:'四宫格'}).click();
  for(const source of await page.locator('.viewer-selector select').all())await source.selectOption('camera');
  const pane=(n:number)=>page.locator('.collection-view').filter({has:page.locator('#viewer-'+n)}).locator('iframe');
  const selected=()=>Promise.all([0,1,2,3].map(n=>pane(n).contentFrame().locator('#source').getAttribute('title',{timeout:3000})));
  await expect.poll(selected).toEqual(Array(4).fill(sources[0]));
  topics=sources.slice(0,3);
  await expect.poll(async()=>new Set(await selected()).size).toBe(3);
  topics=sources;
  await expect.poll(async()=>new Set(await selected()).size).toBe(4);
  const original=await selected();
  await page.reload();
  await expect.poll(selected).toEqual(original);
  await pane(2).hover();
  const third=pane(2).contentFrame();
  await third.locator('#source').click();
  await third.locator('#topics button').filter({hasText:original[0]!}).click();
  const duplicate=[original[0],original[1],original[0],original[3]];
  await expect.poll(selected).toEqual(duplicate);
  await page.getByRole('button',{name:'单画面',exact:true}).click();
  await expect(page.locator('.collection-view')).toHaveCount(1);
  await page.getByRole('button',{name:'四宫格'}).click();
  await expect.poll(selected).toEqual(duplicate);
  const before=loads;
  module.instance_id='replacement';
  await expect.poll(()=>loads).toBeGreaterThanOrEqual(before+4);
  await expect.poll(selected).toEqual(duplicate);
  await page.reload();
  await expect.poll(selected).toEqual(duplicate);
  topics=sources.filter(topic=>topic!==duplicate[2]);
  await page.reload();
  await expect.poll(selected).toEqual(duplicate);
  await expect(third.locator('#notice')).toHaveText('等待画面…');
  topics=sources;
  await expect(third.locator('#notice')).toHaveText('');
  await expect.poll(selected).toEqual(duplicate);
  expect(commands).toEqual([]);
});
