import {test,expect} from '@playwright/test';

test('all robots stay selectable and active tasks lock switching',async({page})=>{
  const robots={g1:'G1',test_arm:'Test Arm',lab:'Lab',other_lab:'Lab Prototype'};
  const assemblies={...robots,g1_revo2:'G1 + Revo2',g1_pinch:'G1 + Pinch',lab_revo2:'Lab + Revo2'};
  const state:any={target:'simulator',robot:'test_arm',robots,assemblies,assembly:'test_arm',assembly_label:'Test Arm',reference_source:'retarget',reference_mode:'retarget',
    input_source:'vr',wbc_config:'',wbc_configs:[],
    retarget_config:'gmr.json',retarget_configs:['gmr.json'],
    planner_configs:[],capabilities:{planner:false,wbc:false,collection_full:false},
    modules:{},collections_root:'/tmp/capture',sessions:[],collection:{}};
  const selections:string[]=[];
  await page.route('**/api/**',async route=>{
    if(new URL(route.request().url()).pathname==='/api/target'){
      const body=route.request().postDataJSON();selections.push(body.assembly);
      state.assembly=body.assembly;state.assembly_label=state.assemblies[body.assembly];
      const robot=body.assembly==='lab_revo2'?'lab':body.assembly.startsWith('g1_')?'g1':body.assembly;
      state.robot=robot;
      state.hand_options=robot==='g1'?{g1:'无',g1_revo2:'Revo2',g1_pinch:'Pinch'}:robot==='lab'?{lab:'无',lab_revo2:'Revo2'}:{[robot]:'无'};
      state.wbc_config=robot==='g1'?'mimiclite_v1_1.yaml':'';state.wbc_configs=robot==='g1'?[state.wbc_config]:[];
      state.retarget_config='gmr.json';state.retarget_configs=[state.retarget_config];
      state.modules.wbc={active:false,owned:false,status:robot==='g1'?'idle':'unavailable'};
      state.modules.export={active:false,owned:false,status:robot==='g1'?'idle':'unavailable'};
      state.capabilities={hands:body.assembly!==robot,planner:robot==='g1',wbc:robot==='g1',collection_full:robot==='g1'};
    }
    await route.fulfill({json:new URL(route.request().url()).pathname==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const selector=page.getByLabel('机器人型号',{exact:true});
  await expect(selector).toHaveValue('test_arm');
  await expect(selector.locator('option')).toHaveText(Object.values(robots));
  const hand=page.getByLabel('手部装配',{exact:true});
  for(const robot of ['g1','g1_revo2','g1_pinch','lab','lab_revo2','other_lab','test_arm']){
    if(robot.startsWith('g1_')||robot==='lab_revo2'){
      await hand.selectOption(robot);
      await expect(hand).toHaveValue(robot);
      await expect(selector).toHaveValue(state.robot);
    }else{
      await selector.selectOption(robot);await expect(selector).toHaveValue(robot);
      if(robot==='g1'){
        await expect(hand.locator('option')).toHaveText(['无','Revo2','Pinch']);
        await expect(hand).toHaveValue('g1');
      }else if(robot==='lab'){
        await expect(hand.locator('option')).toHaveText(['无','Revo2']);
        await expect(hand).toHaveValue('lab');
      }else{
        await expect(hand).toBeDisabled();
        await expect(hand.locator('option')).toHaveText(['无']);
      }
    }
    await expect(selector.locator('option')).toHaveCount(Object.keys(robots).length);
    const start=page.getByRole('button',{name:'启动流程',exact:true});
    if(!state.capabilities.wbc){
      await expect(start).toBeDisabled();
      await page.setViewportSize({width:390,height:844});
      await expect(start).toBeVisible();
      await expect(start).toHaveText('缺少控制器');
      await start.hover();
      await expect(page.locator('#launch-reason')).toBeInViewport({ratio:1});
      await expect(page.locator('#launch-reason')).toContainText('尚未配置控制器');
      await page.setViewportSize({width:1280,height:960});
      await expect(page.getByLabel('任务与配置').getByText(/尚未配置控制器/)).toHaveCount(0);
      await expect(page.getByLabel('控制配置',{exact:true})).toBeDisabled();
      await expect(page.getByLabel('控制配置',{exact:true}).locator('option')).toHaveText(['暂无可用配置']);
    }else{
      await expect(start).toBeEnabled();
      await expect(page.getByLabel('控制配置',{exact:true})).toHaveValue(state.wbc_config);
    }
    await page.getByTitle('查看 控制器',{exact:true}).click();
    const detail=page.getByRole('region',{name:'模块详情'});
    if(!state.capabilities.wbc){
      await expect(detail.getByText(state.assembly_label+' 尚未配置控制器',{exact:true})).toBeVisible();
      await expect(detail.getByRole('button',{name:'运行 控制器'})).toHaveCount(0);
    }else{
      await expect(detail.getByRole('button',{name:'运行 控制器'})).toBeEnabled();
      await expect(detail.getByText(/身体.*连接 MuJoCo/)).toContainText(
        robot.startsWith('g1_')?'身体与手部连接':'身体连接');
    }
    await detail.getByRole('button',{name:'关闭模块详情'}).click();
  }
  expect(selections).toEqual(['g1','g1_revo2','g1_pinch','lab','lab_revo2','other_lab','test_arm']);
  state.modules.camera={active:true,status:'running',owned:true};
  await expect(selector).toBeDisabled();
});

test('preview-only installation keeps simulator and camera without missing module controls',async({page})=>{
  const idle={status:'idle',active:false,owned:false};
  const missing={status:'unavailable',active:false,owned:false,reason:'请先安装对应模块'};
  const state={target:'simulator',assembly:'g1',scope:'preview',
    capabilities:{planner:false,retarget:false,wbc:false,collection_full:false},
    modules:{simulator:idle,camera:idle,retarget:missing,planner:missing,wbc:missing,smpl:missing},
    collections_root:'/tmp/capture',sessions:[],collection:{}};
  await page.route('**/api/**',route=>route.fulfill({json:state}));
  await page.goto('/');
  await expect(page.getByRole('button',{name:'运行 MuJoCo 仿真'})).toBeEnabled();
  await expect(page.getByRole('button',{name:'运行 相机预览'})).toBeEnabled();
  await expect(page.getByLabel('参考方式',{exact:true})).toHaveCount(0);
  await expect(page.getByLabel('控制配置',{exact:true})).toBeDisabled();
  const window=page.getByLabel('主画面来源');
  await expect(window.locator('option[value="reference"]')).toBeDisabled();
  await expect(window.locator('option[value="smpl"]')).toBeDisabled();
  await page.getByTitle('查看 Reference Motion',{exact:true}).click();
  const details=page.getByRole('region',{name:'模块详情'});
  await expect(details.getByText('请先安装对应模块')).toBeVisible();
  await expect(details.getByRole('button',{name:'运行 Reference Motion'})).toHaveCount(0);
  await details.getByRole('button',{name:'全部模块'}).click();
  const modules=page.getByRole('region',{name:'模块管理'});
  await modules.getByRole('tab',{name:'可视化'}).click();
  await expect(modules.getByText('请先安装对应模块')).toBeVisible();
  await expect(modules.getByRole('button',{name:'运行 Reference Motion'})).toHaveCount(0);
});

test('external Planner and VLA work without Retarget, server fields or RTC',async({page})=>{
  const idle={status:'idle',active:false,owned:false};
  const state:any={target:'simulator',robots:{arm:'Lab Arm'},robot:'arm',assembly:'arm',
    hand_options:{arm:'无'},assembly_label:'Lab Arm',
    reference_source:'planner',reference_mode:'planner',planner_config:'local.yaml',planner_configs:['local.yaml'],
    vla_config:'camera.yaml',vla_configs:['camera.yaml','other.yaml'],
    capabilities:{reference:true,retarget:false,planner:true,vla:true,vla_settings:false,wbc:false},
    modules:{retarget:idle,planner:idle},collections_root:'/tmp/capture',sessions:[],collection:{}};
  const requests:any[]=[];
  await page.route('**/api/**',async route=>{
    const path=new URL(route.request().url()).pathname;
    if(path==='/api/reference/config'){
      const request=route.request().postDataJSON();
      requests.push(request);
      state.reference_mode=request.source;
      state.reference_source=request.source==='planner'?'planner':'retarget';
      if(request.vla_config)state.vla_config=request.vla_config;
    }
    await route.fulfill({json:path==='/api/status'?state:{ok:true}});
  });
  await page.goto('/');
  const mode=page.getByLabel('参考方式',{exact:true});
  await expect(mode).toHaveValue('planner');
  await expect(mode.locator('option[value="retarget"]')).toBeDisabled();
  await expect(page.getByLabel('Planner 配置',{exact:true})).toHaveValue('local.yaml');
  await expect(mode.locator('option[value="vla"]')).toHaveText('Inference · 模型推理');
  await mode.selectOption('vla');
  const config=page.getByLabel('上层策略',{exact:true});
  await expect(config).toHaveValue('camera.yaml');
  await config.selectOption('other.yaml');
  await expect(config).toHaveValue('other.yaml');
  expect(requests.at(-1)).toMatchObject({target:'simulator',assembly:'arm',source:'vla',vla_config:'other.yaml'});
  for(const name of ['Retarget 配置','人体输入','服务器 IP','启用 RTC','推理指令'])
    await expect(page.getByLabel(name,{exact:true})).toHaveCount(0);
});
