import {ProfileOptions,useProfileDisplay,type Catalog} from './ProfileOptions';
import {message as uiMessage} from './i18n/backend';
import {heightOptions,validRetargetHeight,type HeightMode} from './retargetHeight';
import {LanguagePicker} from './LanguagePicker';
import {useTranslation} from 'react-i18next';
import {EpisodeList,type Episode} from './EpisodeList';
import { useEffect, useRef, useState } from 'react';
import {PreflightResult,usePreflight} from './Preflight';
import { Icon } from './icons';
import {PanelHelp} from './PanelHelp';

import {Modules,useTaskNames,type Task,type Module} from './Modules';
import {PreviewWindows} from './PreviewWindows';
import {StatusBadge} from './StatusBadge';
import {SessionDialog,validateSessionDirectory,type SessionSettings,type SessionIntent} from './SessionDialog';
import {OperatorGuide} from './OperatorGuide';
import {ExportDialog,type ExportRequest} from './ExportDialog';
type VlaSettings = {host:string;port:number;instruction:string;enable_rtc:boolean;execution_steps:number;prefix_steps:number};
type WbcControl = {keyboard_velocity:boolean;stream_id:string;state:string;states:string[];allowed:string[];stand_complete:boolean};
type Handover = {request_id?:string;from?:string;to?:string;phase?:string;applied_ns?:number;applied_sequence?:number};
type Status = { robot?:string; robots?:Record<string,string>; hand_options?:Record<string,string>; assemblies?:Record<string,string>; assembly_label?:string; capabilities?:Partial<Record<Task|"collection_full"|"preflight"|"reference"|"vla"|"vla_settings"|"hands"|"voice"|"pico_guide",boolean>>; input_capabilities?:{controller?:boolean; web_controls?:boolean}; input_source?:string; input_sources?:Record<string,string>; retarget_only?:boolean; catalog?:Catalog; policy?:{reference_state?:string;states?:Record<string,{role:string}>}; preset?:string; scope?:string; wbc_control?:Partial<WbcControl>; reference_mode?:string; vla_config?:string; vla_configs?:string[]; vla_settings?:VlaSettings; reference_status?:{hybrid_upper_held?:boolean;hybrid_upper_hold_ticks?:number;pico_buffer?:{enabled:boolean;latest_frame?:boolean;delay_ms:number;sample_input_age_ms?:number};independent_human_input?:boolean;keyboard_velocity?:boolean;supported_modes?:string[];epoch?:number;handover_supported?:boolean;handover_ready?:boolean;handover?:Handover;control_source?:string;stream_id?:string;vla_reset_supported?:boolean;vla_reset_ready?:boolean;mode?:string;requested_mode?:string;paused?:boolean;holding?:boolean;holding_reason?:string;error?:string;candidate_error?:string;retarget_error?:string;planner_error?:string}; reference_source?:"retarget"|"planner"|""; retarget_config?:string; retarget_height_mode?:HeightMode; retarget_configs?:string[]; planner_config?:string; planner_configs?:string[]; hybrid_planner_configs?:string[]; hybrid_retarget_configs?:string[]; wbc_config?:string; wbc_configs?:string[]; conversion_dir?:string; scene?:string; scenes?:Record<string,string>; assembly?:string; collection_profile?:string; recorder_preset?:string; recorder_presets?:Record<string,{label:string}>; target?:'robot'|'simulator'; modules: Record<Task,Module>; collections_root:string; sessions:string[]; collection: { instance_id?:string;export_task?:import('./DirectoryPicker').ExportTask;saved_count?:number;output?:string; phase?:string; controllable?:boolean; status?:{ state:string; episode_index:number; attempt_id:string|null; saved_count:number; num_episodes:number; elapsed_s?:number|null; error?:string }; episodes?:Episode[] } };

const requestId = () => `${Date.now()}-${Math.random().toString(36).slice(2)}`;
const timeText = (seconds:number) => `${Math.floor(seconds/60).toString().padStart(2,'0')}:${Math.floor(seconds%60).toString().padStart(2,'0')}`;
const wbcStateOrder:Record<string,number>={passive:0,stand:1,velocity:2,tracking:3};
export default function App() {
  const {t}=useTranslation();
  const taskNames=useTaskNames();
  const wbcStateLabels:Record<string,string>={passive:t('controller.damping'),stand:t('controller.stand'),velocity:t('controller.velocity'),tracking:t('controller.tracking')};
  const [page,setPage] = useState<'collection'|'modules'|'guide'>('collection');
  const [selected,setSelected] = useState<Task>('retarget');
  const [compactControls,setCompactControls]=useState(true);
  const workspace=useRef<HTMLDivElement>(null);
  const historyPanel=useRef<HTMLElement>(null);
  const episodeScroller=useRef<HTMLDivElement>(null);
  const [inspectModule,setInspectModule]=useState(false);
  const [data,setData] = useState<Status|null>(null);
  const [online,setOnline] = useState(false);
  const [saving,setSaving]=useState(false);
  const [pendingPath,setPendingPath] = useState('');
  const busy=!!pendingPath;
  type Failure={detail:string; workflow?:'startError'|'stopError'; task?:Task};
  const [failure,setFailure]=useState<Failure>({detail:''});
  const setError=(detail:string)=>setFailure({detail});
  const detail=uiMessage(failure.detail);
  const error=failure.workflow&&failure.task
    ?t('workbench.'+failure.workflow,{task:taskNames[failure.task],message:detail}):detail;
  const [vlaDraft,setVlaDraft] = useState<VlaSettings>({host:'',port:10093,instruction:'',enable_rtc:true,execution_steps:15,prefix_steps:6});
  const [vlaDirty,setVlaDirty] = useState(false);
  function editInference(patch:Partial<VlaSettings>){
    setVlaDraft(current=>({...current,...patch}));
    setVlaDirty(true);
  }
  useEffect(()=>{setVlaDirty(false);},[data?.target,data?.assembly,data?.vla_config]);
  useEffect(()=>{if(data?.vla_settings?.host&&!vlaDirty)setVlaDraft({...data.vla_settings,enable_rtc:data.vla_settings.enable_rtc??true,execution_steps:data.vla_settings.execution_steps??15,prefix_steps:data.vla_settings.prefix_steps??6});},[data?.vla_settings?.host,data?.vla_settings?.port,data?.vla_settings?.instruction,data?.vla_settings?.enable_rtc,data?.vla_settings?.execution_steps,data?.vla_settings?.prefix_steps,vlaDirty]);
  const [plannedSession,setPlannedSession]=useState<SessionSettings|null>(null);
  const [sessionDialog,setSessionDialog]=useState<{intent:SessionIntent;error?:string}|null>(null);
  const [exportOpen,setExportOpen] = useState(false);
  const [historyRevision,setHistoryRevision]=useState(0);
  const [history,setHistory]=useState<{output:string;collection_id?:string;export_task?:import('./DirectoryPicker').ExportTask;phase?:string;num_episodes?:number;episodes?:Status['collection']['episodes'];error?:string}|null>(null);
  const [deleteTarget,setDeleteTarget]=useState<{request_id:string;output:string;instance_id?:string;collection_id?:string;name:string;start_id:string}|null>(null);
  const deleteDialog=useRef<HTMLDialogElement>(null);
  useEffect(()=>{if(deleteTarget)deleteDialog.current?.showModal();},[deleteTarget]);
  const [height,setHeight] = useState('');
  const [startingAll,setStartingAll] = useState(false);
  const [interruption,setInterruption]=useState<{task:Task;value:SessionSettings}|null>(null);
  const [stoppingAll,setStoppingAll] = useState<Task|null>(null);
  const [stopNotice,setStopNotice] = useState(false);
  useEffect(()=>{
    if(!stopNotice)return;
    const timeout=setTimeout(()=>setStopNotice(false),4200);
    return ()=>clearTimeout(timeout);
  },[stopNotice]);
  const batchPending = useRef(false);
  const [logTask,setLogTask] = useState<Task|null>(null);
  const [logs,setLogs] = useState<string[]>([]);
  const [retry,setRetry] = useState<{path:string;body:Record<string,unknown>}|null>(null);
  const pending = useRef(false);
  useEffect(() => {
    let cancelled=false; let timer:ReturnType<typeof setTimeout>;
    async function refresh() {
      let delay=1000;
      try {
        const response=await fetch('/api/status',{cache:'no-store',signal:AbortSignal.timeout(5000)});
        if(!response.ok)throw new Error(t('workbench.offline'));
        const result=await response.json();
        if(result.modules?.collection?.active||['waiting','transitioning'].includes(result.reference_status?.handover?.phase))delay=200;
        if(!cancelled){setData(result);setOnline(true);}
        if(logTask){const r=await fetch(`/api/logs/${logTask}`,{cache:'no-store',signal:AbortSignal.timeout(5000)});if(r.ok&&!cancelled)setLogs(await r.json());}
      } catch {if(!cancelled)setOnline(false);}
      finally {if(!cancelled)timer=setTimeout(refresh,delay);}
    }
    void refresh(); return () => {cancelled=true;clearTimeout(timer);};
  },[logTask]);

  async function send(path:string,body:Record<string,unknown>) {
    if(pending.current)return false;
    pending.current=true;setPendingPath(path);setSaving(path==='/api/episodes/save');setError('');
    try {
      const response=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body),signal:AbortSignal.timeout(40000)});
      const result=await response.json();
      if(!response.ok||result.ok===false){
        setRetry(result.detail?.pending?{path,body}:null);
        setError(typeof result.detail==='string'?result.detail:result.detail?.error||result.error||JSON.stringify(result.detail));
      } else setRetry(null);
      const current=await fetch('/api/status',{cache:'no-store',signal:AbortSignal.timeout(5000)}).catch(()=>null);if(current?.ok)setData(await current.json());
      return response.ok&&result.ok!==false;
    } catch {setRetry({path,body});setError(t('workbench.retryUnknown'));return false;}
    finally {if(path==='/api/episodes/delete-saved')setHistoryRevision(n=>n+1);pending.current=false;setPendingPath('');setSaving(false);}
  }
  const runtimeTarget=data?.target||'robot';
  const isSim=runtimeTarget==='simulator';
  const assembly=data?.assembly??'';
  const assemblyName=data?.assembly_label??assembly.toUpperCase();
  const robot=data?.robots?data.robot:assembly;
  const robots=data?.robots??data?.assemblies??{};
  const handOptions=Object.entries(data?.hand_options??{});
  const vlaTargetSupported=!!data?.capabilities?.vla;
  const vlaConfigs=data?.vla_configs??[];
  const vlaConfig=data?.vla_config??'';
  const editableVla=data?.capabilities?.vla_settings!==false;
  const hasVelocity=Object.values(data?.policy?.states??{}).some(state=>state.role==='velocity');
  const scene=data?.scene||'empty';
  const {policies={},retarget:retargetProfiles={},planner={},inference={}}:Catalog=data?.catalog??{};
  const profileDisplay=useProfileDisplay();
  const recorderPreset=data?.recorder_preset;
  const recorderPresets=data?.recorder_presets;
  const wbcConfig=data?.wbc_config??'';
  const wbcConfigs=data?.wbc_configs??[];
  const featured=wbcConfigs.filter(name=>policies[name]?.url);
  const wbc=data?.modules.wbc;
  const wbcControl=data?.wbc_control;
  const selectedTrackingState=data?.policy?.reference_state;
  const stateRole=(state:string)=>data?.policy?.states?.[state]?.role??
    (state===selectedTrackingState?'tracking':state==='fixstand'?'stand':state);
  const stateLabel=(state:string)=>wbcStateLabels[stateRole(state)]??state;
  const stateOrder=(state:string)=>wbcStateOrder[stateRole(state)]??4;
  const configuredStates=data?.policy?.states?Object.keys(data.policy.states):[];
  const wbcStates=[...((wbc?.active?wbcControl?.states:undefined)??configuredStates)]
    .sort((a,b)=>stateOrder(a)-stateOrder(b));
  const referenceKeyboard=data?.reference_status;
  const hybridKeyboard=!!(data?.modules.retarget?.active&&referenceKeyboard?.keyboard_velocity&&
    referenceKeyboard?.mode==='retarget+planner'&&referenceKeyboard?.requested_mode==='retarget+planner'&&!referenceKeyboard?.paused&&
    (!wbc?.active||(selectedTrackingState&&wbcControl?.state===selectedTrackingState)));
  useEffect(()=>{
    if(!online||(!hybridKeyboard&&(!wbc?.active||wbcControl?.state!=='velocity'||!wbcControl?.keyboard_velocity)))return;
    const keys=new Set<string>();let counter=0;let stopped=false;
    const transmit=()=>{
      const forward=Number(keys.has('KeyW'))-Number(keys.has('KeyS'));
      const left=Number(keys.has('KeyA'))-Number(keys.has('KeyD'));
      const yaw=Number(keys.has('KeyQ'))-Number(keys.has('KeyE'));
      void fetch(hybridKeyboard?'/api/reference/velocity':'/api/wbc/velocity',{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify({target:runtimeTarget,assembly,stream_id:hybridKeyboard?referenceKeyboard?.stream_id:wbcControl?.stream_id,
          ...(hybridKeyboard?{epoch:referenceKeyboard?.epoch}:{}),
          sequence:Date.now()*1000+(counter++%1000),forward,left,yaw}),signal:AbortSignal.timeout(500)})
        .then(async r=>{if(!r.ok&&!stopped){keys.clear();setError(t('workbench.keyboardRejected'));}})
        .catch(()=>{keys.clear();});
    };
    const clear=()=>{keys.clear();transmit();};
    const editing=(target:EventTarget|null)=>target instanceof HTMLElement&&
      !!target.closest('input,textarea,select,[contenteditable]:not([contenteditable="false"])');
    const focus=(e:FocusEvent)=>{if(editing(e.target)&&keys.size)clear();};
    const down=(e:KeyboardEvent)=>{
      if(document.hidden||document.querySelector('dialog[open]')||editing(e.target)||e.repeat||e.altKey||e.ctrlKey||e.metaKey||!['KeyW','KeyS','KeyA','KeyD','KeyQ','KeyE'].includes(e.code))return;
      e.preventDefault();if(!keys.has(e.code)){keys.add(e.code);transmit();}
    };
    const up=(e:KeyboardEvent)=>{if(keys.delete(e.code)){e.preventDefault();transmit();}};
    const visibility=()=>{if(document.hidden)clear();};
    const timer=setInterval(()=>{if(keys.size)transmit();},100);
    window.addEventListener('keydown',down);window.addEventListener('keyup',up);
    window.addEventListener('blur',clear);document.addEventListener('visibilitychange',visibility);document.addEventListener('focusin',focus);
    return ()=>{stopped=true;clearInterval(timer);clear();window.removeEventListener('keydown',down);
      window.removeEventListener('keyup',up);window.removeEventListener('blur',clear);
      document.removeEventListener('visibilitychange',visibility);document.removeEventListener('focusin',focus);};
  },[online,wbc?.active,wbcControl?.state,wbcControl?.stream_id,wbcControl?.keyboard_velocity,hybridKeyboard,referenceKeyboard?.stream_id,referenceKeyboard?.epoch,runtimeTarget,assembly,page]);
  const configIndex=wbc?.command?.indexOf('--config')??-1;
  const activeWbcConfig=wbc?.owned&&configIndex>=0?wbc.command?.[configIndex+1]?.split('/').pop():undefined;
  const selection=runtimeTarget+':'+assembly+':'+scene;
  const referenceSource=data?.reference_source||'retarget';
  const inputSources=Object.entries(data?.input_sources??{});
  const inputSource=data?.input_source||inputSources[0]?.[0]||'';
  const webControls=!!data?.input_capabilities?.web_controls;
  const usesController=!data?.input_capabilities||!!data.input_capabilities.controller;
  const retargetConfig=data?.retarget_config??'';
  const hybridRetargets=data?.hybrid_retarget_configs;
  const plannerConfig=data?.planner_config??'';
  const plannerConfigs=data?.planner_configs??[];
  const hybridConfigs=data?.hybrid_planner_configs??[];
  const referenceMode=data?.reference_mode||referenceSource;
  const preflight=usePreflight({target:runtimeTarget,assembly,scene,wbc_config:wbcConfig,recorder_preset:recorderPreset,
    input_source:inputSource,reference_mode:referenceMode,retarget_config:retargetConfig,planner_config:plannerConfig,
    ...(data?.vla_config!==undefined?{vla_config:vlaConfig}:{})});
  const referenceActive=!!(data?.modules.retarget?.active||data?.modules.planner?.active);
  const referenceInitializing=referenceActive&&!data?.reference_status?.mode;
  const referenceStatus=data?.reference_status;
  const picoBuffer=referenceActive?referenceStatus?.pico_buffer:undefined;
  const modeLabels:Record<string,string>={retarget:'Retarget',planner:'Planner','retarget+planner':'Hybrid',vla:'Inference'};
  const selectedReferenceMode=referenceActive?(referenceStatus?.requested_mode||referenceMode):referenceMode;
  const currentReferenceMode=referenceActive&&referenceStatus?.mode||selectedReferenceMode;
  const inferenceMode=selectedReferenceMode==='vla';
  const inferenceNeedsSave=inferenceMode&&editableVla&&(vlaDirty||!data?.vla_settings?.host);
  const hybridMode=selectedReferenceMode==='retarget+planner';
  const plannerMode=selectedReferenceMode==='planner'||hybridMode;
  const humanInputMode=['retarget','retarget+planner'].includes(selectedReferenceMode);
  const retargetConfigs=(hybridMode?hybridRetargets:undefined)??data?.retarget_configs??[];
  const availablePlans=hybridMode?hybridConfigs:plannerConfigs;
  const supportsMode=(mode:string)=>!referenceActive||
    (referenceStatus?.supported_modes?.includes(mode)??(mode!=='planner'&&mode!=='retarget+planner'));
  const canRetarget=data?.capabilities?.retarget!==false;
  const referenceAvailable=data?.capabilities?.reference??canRetarget;
  const canPlan=referenceAvailable&&!data?.retarget_only;
  const canUsePlanner=canPlan&&data?.capabilities?.planner!==false&&plannerConfigs.length>0&&supportsMode('planner')&&
    (!referenceActive||plannerConfigs.includes(plannerConfig));
  const canUseHybrid=canPlan&&data?.capabilities?.planner!==false&&hybridConfigs.length>0&&supportsMode('retarget+planner')&&
    (!hybridRetargets||hybridRetargets.length>0)&&
    (!referenceActive||(hybridConfigs.includes(plannerConfig)&&(!hybridRetargets||hybridRetargets.includes(retargetConfig))));
  const canUseVla=canPlan&&(vlaTargetSupported||(!referenceActive&&vlaConfigs.length>0))&&supportsMode('vla');
  const modelInputUnavailable=referenceActive&&canRetarget&&!usesController&&!referenceStatus?.independent_human_input;
  const handover=referenceStatus?.handover;
  const handoverContext=referenceActive&&!isSim&&editableVla&&vlaTargetSupported&&['vla','retarget'].includes(referenceStatus?.mode||'');
  const handoverReady=referenceActive&&referenceStatus?.handover_supported&&referenceStatus?.handover_ready&&!referenceStatus?.paused;
  const handoverUnavailable=!referenceStatus?.handover_supported?t('reference.unsupported')
    :referenceStatus?.paused?t('reference.paused')
    :!referenceStatus?.handover_ready?t('reference.waiting'):'';
  const handoverLabels:Record<string,string>={vla:t('reference.inference'),retarget:t('reference.teleop')};
  const reason=referenceStatus?.holding_reason;
  const holdingReason=inferenceMode&&reason==='invalidated'?t('reference.noInput'):
    inferenceMode&&reason==='waiting_for_inference'?t('reference.inferencePending'):uiMessage(reason);
  const handoverNotice=handover?.phase==='waiting'?t('reference.waitingFor', {value:handoverLabels[handover.to||'']||t('reference.source'), value1:holdingReason||t('reference.noInput')})
    :handover?.phase==='transitioning'?t('reference.transition')
    :handover?.phase==='applied'?t('reference.applied', {value:handoverLabels[handover.to||'']||t('reference.source')})
    :handover?.phase==='superseded'?t('reference.superseded'):'';
  async function changeReferenceMode(source:string) {
    if(source===selectedReferenceMode)return;
    if(handoverContext&&(source==='vla'||source==='retarget')){
      if(!handoverReady){setError(handoverUnavailable);return;}
      await send('/api/reference/handover',{request_id:requestId(),target:runtimeTarget,assembly,
        stream_id:referenceStatus?.stream_id,expected_epoch:referenceStatus?.epoch,expected_mode:referenceStatus?.mode,source});
    }else{
      const plans=source==='retarget+planner'?hybridConfigs:plannerConfigs;
      const config=(source==='planner'||source==='retarget+planner')&&!plans.includes(plannerConfig)?plans[0]:plannerConfig;
      const selectVla=source==='vla'&&!vlaTargetSupported?{vla_config:vlaConfigs[0]}:{};
      await send('/api/reference/config',{target:runtimeTarget,assembly,source,config,...selectVla});
    }
  }
  const referenceModes=[referenceStatus?.mode,referenceStatus?.requested_mode];
  const referenceLocked=['retarget','planner','wbc','collection'].some(task=>data?.modules[task as Task]?.active);
  const referenceError=referenceActive?[...new Set([referenceStatus?.error,referenceStatus?.candidate_error,
    referenceModes.some(mode=>mode==='retarget'||mode==='retarget+planner')?referenceStatus?.retarget_error:undefined,
    referenceModes.some(mode=>mode==='planner'||mode==='retarget+planner')?referenceStatus?.planner_error:undefined].filter(Boolean))].map(value=>uiMessage(value)).join(' · '):'';
  const workflow:Task[]=[referenceSource,'camera','wbc','collection'];
  if(isSim)workflow.unshift('simulator');
  useEffect(()=>setInterruption(null),[selection,wbcConfig,recorderPreset,inputSource,referenceMode,retargetConfig,plannerConfig]);
  const previousTarget=useRef<string|null>(null);
  useEffect(()=>{
    if(!data)return;
    if(previousTarget.current!==selection){
      setCompactControls(true);setInspectModule(false);
      setSelected(isSim?'simulator':'retarget');
      setPlannedSession(null);
      setSessionDialog(null);setExportOpen(false);setLogTask(null);setDeleteTarget(null);
      setHistory(null);
      previousTarget.current=selection;
    }
  },[selection,data]);
  const capture=data?.collection;
  const status=capture?.status;
  const elapsedSeconds=status?.elapsed_s;
  const elapsedText=typeof elapsedSeconds==='number'&&Number.isFinite(elapsedSeconds)?timeText(Math.max(0,elapsedSeconds))
    :['record','saving','recovery'].includes(status?.state||'')?'--:--':'00:00';
  const collector=data?.modules.collection;
  const live=!!collector?.active;
  // A pending task takes precedence until the recorder reports the actual output.
  const output=capture?.output;
  useEffect(()=>{
    if(live&&output)setPlannedSession(null);
  },[live,output]);
  const settings:SessionSettings=plannedSession&&!live?{...plannedSession,height}:{
    root:output?output.slice(0,output.lastIndexOf('/'))||'/':data?.collections_root??'',
    session:output?.split('/').pop()||'',
    count:status?.num_episodes||50,
    resume:!!output&&capture?.phase==='finished',
    height,instruction:'',
  };
  const disabled=!online||busy||!!startingAll||!!stoppingAll||!!retry;
  const canStopAll=([...workflow,'retarget','planner','smpl'] as Task[]).some(task=>data?.modules[task]?.active&&data?.modules[task]?.owned);
  const targetLocked=Object.values(data?.modules||{}).some(m=>m?.active);
  const externalModules=Object.values(data?.modules||{}).filter(m=>m.active&&!m.owned);
  const heightMode=humanInputMode?(data?.retarget_height_mode??'optional'):'none';
  const validHeight=validRetargetHeight(heightMode,height);
  const retarget=data?.modules.retarget;
  const heightIndex=retarget?.command?.indexOf('--actual-human-height')??-1;
  const activeHeight=heightIndex>=0?retarget?.command?.[heightIndex+1]:undefined;
  const allActive=workflow.every(task=>data?.modules[task as Task]?.active);
  const recording=live&&status?.state==='record';
  const waiting=status?.state==='idle';
  const ready=!!capture?.controllable;
  const canStart=live&&ready&&waiting;
  const saved=capture?.saved_count??status?.saved_count??0;
  const listPath=settings.session?`${settings.root.replace(/\/$/,'')}/${settings.session}`:'';
  const lookupRequired=!!listPath&&listPath!==capture?.output;
  useEffect(()=>{
    if(!lookupRequired)return;
    const controller=new AbortController();
    let timer:ReturnType<typeof setTimeout>;
    async function refreshHistory(){
      try {
        const response=await fetch(`/api/collection/history?path=${encodeURIComponent(listPath)}`,{cache:'no-store',signal:controller.signal});
        const result=await response.json();
        if(!response.ok||result.output!==listPath)throw new Error(result.detail||t('recording.folderError'));
        if(!controller.signal.aborted)setHistory(result);
      } catch(reason){
        if(!controller.signal.aborted)setHistory({output:listPath,error:reason instanceof Error?reason.message:t('recording.folderError')});
      } finally {if(!controller.signal.aborted)timer=setTimeout(refreshHistory,5000);}
    }
    setHistory(null);void refreshHistory();
    return ()=>{controller.abort();clearTimeout(timer);};
  },[lookupRequired,listPath,historyRevision]);
  const viewed=lookupRequired&&history?.output===listPath?history:null;
  const rows=lookupRequired?viewed?.episodes:capture?.episodes;
  const identity=lookupRequired?{collection_id:viewed?.collection_id}:{instance_id:capture?.instance_id};
  const canDelete=!disabled&&!data?.modules.export?.active&&(lookupRequired?
    !!viewed?.collection_id&&['finished','done','stopped'].includes(viewed.phase||''):
    !!capture?.instance_id&&!!capture.output&&(live?ready&&waiting:capture.phase==='finished'));
  const deleteStillMatches=canDelete&&!!deleteTarget&&deleteTarget.output===listPath&&
    deleteTarget.instance_id===identity.instance_id&&deleteTarget.collection_id===identity.collection_id&&
    rows?.some(e=>e.name===deleteTarget.name&&e.start_id===deleteTarget.start_id);
  const target=settings.count;
  const progressSaved=lookupRequired?viewed?.episodes?.length:saved;
  const progressPercent=progressSaved!=null&&target?Math.min(100,100*progressSaved/target):null;
  const sameOutput=!!capture?.output&&listPath===capture.output;
  const phase=!live&&!sameOutput?(settings.resume?t('recording.resume'):t('common.notStarted')):!live?(collector?.status==='failed'||collector?.status==='lost'?t('recording.exited'):capture?.output?t('recording.finished'):t('common.notStarted')):collector?.status==='external'?t('recording.external'):capture?.phase==='validating'?t('recording.verifying'):saving||status?.state==='saving'?t('recording.saving'):recording?t('recording.recording'):ready?t('recording.ready'):t('common.preparing');
  function startBody(task:Task,value=settings){return {request_id:requestId(),target:runtimeTarget,assembly,scene,input_source:inputSource,session:value.session,num_episodes:value.count,resume:value.resume,...(task==='wbc'?{wbc_config:wbcConfig}:{}),...((task==='planner'||(task==='retarget'&&hybridMode))?{planner_config:plannerConfig}:{}),...(task==='collection'?{recorder_preset:recorderPreset,collections_dir:value.root,...(!value.resume?{instruction:value.instruction}:{})}:{}),...(inferenceMode&&task==='retarget'&&vlaConfig?{vla_config:vlaConfig}:{}),...(task==='retarget'?{retarget_config:retargetConfig,...heightOptions(heightMode,value.height)}:{})};}
  function showHistory(){
    setCompactControls(true);
    requestAnimationFrame(()=>{
      episodeScroller.current?.scrollTo({top:0});
      historyPanel.current?.scrollIntoView({block:'nearest'});
      episodeScroller.current?.focus({preventScroll:true});
    });
  }
  function startExport(request:ExportRequest){
    return send('/api/tasks/export/start',{request_id:requestId(),target:runtimeTarget,assembly,scene,...request});
  }
  function startTask(task:Task){
    if(task==='export'){setError('');setExportOpen(true);return;}
    if(task==='collection'){setSessionDialog({intent:'collector'});return;}
    if(task==='retarget'&&!validHeight){setError(t(height.trim()?'workbench.heightRange':'workbench.heightRequired'));return;}
    void send(`/api/tasks/${task}/start`,startBody(task));
  }
  const taskConfigured=live||!!(settings.root&&settings.session&&(settings.resume||settings.instruction.trim()));
  function launchWorkflow(){
    if(!taskConfigured||!validHeight){
      setSessionDialog({intent:'workflow'});
      return;
    }
    void startAll(settings);
  }
  async function startAll(value:SessionSettings,directoryChecked=false){
    if(pending.current||batchPending.current||disabled)return;
    if((inferenceMode&&!vlaTargetSupported)||inferenceNeedsSave){setError(t('workbench.saveInference'));return;}
    batchPending.current=true;setStartingAll(true);setError('');setStopNotice(false);setLogTask(null);
    const completed:Task[]=[];
    let selectionChanged=false;
    let task:Task=workflow[0];
    async function checkProgress(){
      const current=await readStatus();
      if((current.target&&current.target!==runtimeTarget)||(current.assembly&&current.assembly!==assembly)||
         (isSim&&current.scene&&current.scene!==scene)||
         (current.wbc_config!==undefined&&current.wbc_config!==wbcConfig)||
         current.recorder_preset!==recorderPreset||
         (current.input_source&&current.input_source!==inputSource)||
         (current.retarget_config&&current.retarget_config!==retargetConfig)||
         (current.planner_config!==undefined&&current.planner_config!==plannerConfig)||
         (current.vla_config!==undefined&&current.vla_config!==vlaConfig)||
         (inferenceMode?current.reference_mode!=='vla'&&current.reference_status?.requested_mode!=='vla':
           current.reference_mode&&current.reference_mode!==referenceMode)){
        selectionChanged=true;
        throw new Error(t('workbench.targetChanged'));
      }
      const dropped=completed.find(key=>!current.modules[key]?.active||
        !['running','external'].includes(current.modules[key].status));
      if(dropped){
        task=dropped;
        throw new Error(t('workbench.earlyExit'));
      }
      return current.modules[task];
    }
    try {
      if(!live&&!directoryChecked){
        try {
          await validateSessionDirectory(value);
        } catch(reason){
          setSessionDialog({intent:'workflow',error:reason instanceof Error?reason.message:t('workbench.validationFailed')});
          return;
        }
      }
      if(data?.capabilities?.preflight && !wbc?.active && !(await preflight.check(heightOptions(heightMode,value.height))))return;
      setInterruption(null);
      for(task of workflow){
        let entry=await checkProgress();
        if(entry?.status==='stopping')throw new Error(t('workbench.moduleStopping'));
        if(!entry?.active){
          if(!await send('/api/tasks/'+task+'/start',startBody(task,value))){
            setInterruption({task,value});
            setFailure(current=>({...current,task,workflow:'startError'}));
            return;
          }
          entry=await checkProgress();
        }
        const deadline=Date.now()+20000;
        while(!entry?.active||!['running','external'].includes(entry.status)){
          if(entry&&['failed','exited','stopped','stopping','lost'].includes(entry.status))
            throw new Error(t('workbench.moduleExited'));
          if(Date.now()>=deadline)throw new Error(t('workbench.moduleStarting'));
          await new Promise(resolve=>setTimeout(resolve,500));
          entry=await checkProgress();
        }
        completed.push(task);
      }
    } catch(exc){
      if(!selectionChanged)setInterruption({task,value});
      setFailure({task,workflow:'startError',detail:exc instanceof Error?exc.message:t('workbench.connectionFailed')});
    } finally {batchPending.current=false;setStartingAll(false);}
  }
  function saveSession(value:SessionSettings){
    setInterruption(null);setDeleteTarget(null);
    if(!live)setPlannedSession(value);
    setHeight(value.height);
    const intent=sessionDialog?.intent;setSessionDialog(null);
    if(intent==='workflow')void startAll(value,true);
    if(intent==='collector')void send('/api/tasks/collection/start',startBody('collection',value));
  }
  async function readStatus(){
    // Saving and closing a bag can delay the next confirmed status.
    const response=await fetch('/api/status',{cache:'no-store',signal:AbortSignal.timeout(15000)})
      .catch(()=>{throw new Error(t('workbench.unknownStatus'));});
    if(!response.ok)throw new Error(t('workbench.verifyStatus'));
    const current:Status=await response.json();setData(current);return current;
  }
  async function waitForStop(task:Task,instance:string){
    const deadline=Date.now()+(task==='collection'?120000:20000);
    while(Date.now()<deadline){
      const current=await readStatus();const entry=current.modules[task];
      if(!entry?.active){
        if(task==='collection'&&current.collection.phase!=='finished')throw new Error(t('workbench.recorderExited'));
        return;
      }
      if(entry.instance_id!==instance)throw new Error(t('workbench.instanceChanged'));
      if(!entry.owned)throw new Error(t('workbench.externalControl'));
      await new Promise(resolve=>setTimeout(resolve,500));
    }
    throw new Error(task==='collection'?t('workbench.finalizing'):t('workbench.stillActive'));
  }
  async function stopAll(){
    if(pending.current||batchPending.current||disabled)return;
    setInterruption(null);batchPending.current=true;setStoppingAll('collection');setError('');setStopNotice(false);
    let task:Task='collection';
    try {
      const initial=await readStatus();
      if(initial.modules.collection?.active&&!initial.modules.collection.owned)throw new Error(t('workbench.externalRecorder'));
      for(task of (isSim?['collection','wbc','planner','retarget','camera','smpl','simulator']:['collection','wbc','planner','retarget','camera','smpl']) as Task[]){
        const planned=initial.modules[task];
        if(!planned?.active||!planned.owned)continue;
        setStoppingAll(task);
        const current=await readStatus();const entry=current.modules[task];
        if(!entry?.active){
          if(task==='collection'&&current.collection.phase!=='finished')throw new Error(t('workbench.recorderExited'));
          continue;
        }
        if(!entry.owned||!entry.instance_id||entry.instance_id!==planned.instance_id)throw new Error(t('workbench.instanceChanged'));
        if(entry.status!=='stopping'&&!(task==='collection'&&['validating','finished'].includes(current.collection.phase||''))){
          let path=`/api/tasks/${task}/stop`;
          let body:Record<string,unknown>={request_id:requestId(),instance_id:entry.instance_id};
          if(task==='collection'&&current.collection.controllable&&current.collection.status){
            const status=current.collection.status;
            if(status.state==='record'&&!status.attempt_id)throw new Error(t('workbench.unknownEpisode'));
            path='/api/episodes/stop';
            body={...body,episode_index:status.episode_index,attempt_id:status.attempt_id};
          } else if(task==='collection'&&current.collection.phase==='collecting')throw new Error(t('workbench.busy'));
          if(!await send(path,body)){
            setFailure(current=>({...current,task,workflow:'stopError'}));
            return;
          }
        }
        await waitForStop(task,entry.instance_id);
      }
      setStopNotice(true);
    } catch(exc){setFailure({task,workflow:'stopError',detail:exc instanceof Error?exc.message:t('workbench.connectionFailed')});}
    finally {batchPending.current=false;setStoppingAll(null);}
  }
  function finish(){if(ready)episode('stop');else if(collector?.instance_id)void send('/api/tasks/collection/stop',{request_id:requestId(),instance_id:collector.instance_id});}
  function episode(action:string){if(!status||!collector?.instance_id)return;void send(`/api/episodes/${action}`,{request_id:requestId(),instance_id:collector.instance_id,episode_index:status.episode_index,attempt_id:status.attempt_id});}

  function stopTask(task:Task){if(task==='collection'){finish();return;}const m=data?.modules[task];if(m?.instance_id)void send(`/api/tasks/${task}/stop`,{request_id:requestId(),instance_id:m.instance_id});}
  function navigate(next:typeof page){
    setPage(next);setLogTask(null);setCompactControls(true);setInspectModule(false);
    workspace.current?.parentElement?.scrollTo({top:0});
  }
  function chooseModule(task:Task){setSelected(task);navigate('modules');}


  const wbcUnavailable=data?.capabilities?.wbc===false||wbc?.status==='unavailable'||data?.wbc_configs?.length===0;
  const blocked=wbcUnavailable||data?.capabilities?.collection_full===false;
  const missingModules=workflow.filter(task=>data?.modules[task]?.status==='unavailable').map(task=>taskNames[task]);
  const blockedReason=data?.scope==='preview'&&!referenceAvailable?t('workbench.previewOnly'):wbcUnavailable
    ? t('workbench.noController', {assemblyName})
    : missingModules.length?t('workbench.unavailableModules',{modules:missingModules.join(' · ')})
    : t('workbench.limited');
  const referencePaused=referenceActive&&referenceStatus?.paused;
  const referenceHeld=referenceActive&&referenceStatus?.holding;
  const launchReason=!online?t('workbench.offline'):
    retry?t('workbench.retryUnknown'):
    preflight.checking?t('workbench.checkingWorkflow'):
    stoppingAll?t('recording.stopping',{value:taskNames[stoppingAll]}):
    startingAll?t('workbench.starting'):
    busy?t('workbench.requestPending'):
    allActive?t('workbench.active'):
    blocked?blockedReason:
    inferenceMode&&!vlaTargetSupported?t('workbench.unsupportedInference'):
    inferenceNeedsSave?t('workbench.saveFirst'):'';
  const launchButton=<div className="launch-control" tabIndex={launchReason?0:undefined}
      aria-describedby={launchReason?'launch-reason':undefined}>
    <button className="button primary launch" aria-busy={startingAll} aria-label={wbcUnavailable?t('common.start'):undefined}
      disabled={!!launchReason} aria-describedby={launchReason?'launch-reason':undefined}
      title={launchReason?undefined:t('workbench.startHelp')} onClick={launchWorkflow}>
      <Icon name={startingAll?'refresh':'play'}/><span>{wbcUnavailable?t('workbench.missing'):startingAll?t('workbench.starting'):allActive?t('workbench.active'):t('common.start')}</span>
    </button>
    {launchReason&&<div id="launch-reason" role="tooltip">{launchReason}</div>}
  </div>;
  const home=page==='collection';
  useEffect(()=>{
    if(!inspectModule)return;
    const close=(e:KeyboardEvent)=>{if(e.key==='Escape'&&!document.querySelector('dialog[open]'))setInspectModule(false);};
    window.addEventListener('keydown',close);
    return ()=>window.removeEventListener('keydown',close);
  },[inspectModule]);
  const selectAssembly=(id:string)=>void send('/api/target',{request_id:requestId(),target:runtimeTarget,assembly:id});
  const targetName=(isSim?t('common.sim'):t('common.hardware'))+' · '+assemblyName;
  const moduleLabels:Record<Task,string>={simulator:t('workbench.simulator'),camera:t('workbench.cameraModule'),retarget:t('workbench.referenceShort'),planner:t('workbench.referenceShort'),wbc:taskNames.wbc,collection:t('common.recorder'),smpl:'SMPL',export:t('common.convert')};
  const moduleViews={...data?.modules};
  const action=/^\/api\/tasks\/([^/]+)\/(start|stop)$/.exec(pendingPath);
  if(action){
    const task=action[1] as Task;
    const entry=moduleViews[task];
    if(entry)moduleViews[task]={...entry,pendingAction:action[2]==='start'?'start':'stop'};
  }
  const moduleBrowser=<Modules compact={inspectModule} robot={assemblyName} hands={!!data?.capabilities?.hands} target={runtimeTarget} referenceSource={referenceSource} modules={moduleViews} selected={selected} onSelect={setSelected} onStart={startTask} onStop={stopTask} onCollection={()=>navigate('collection')} disabled={disabled} validating={capture?.phase==='validating'}/>;
  return <div className="app-shell">
    <header className="topbar">
      <nav aria-label={t('workbench.navigation')}>
        <button className="brand" aria-label={t('workbench.capture')} title={t('workbench.home')} onClick={()=>navigate('collection')}>
          <Icon name="robot" size={35}/>Sim2real <span>Workbench</span>
        </button>
        <div className="topbar-right glass">
          <span className={'connection-indicator'+(online?' connected':'')} role="img" aria-label={online?t('workbench.connected'):t('workbench.connecting')} title={online?t('workbench.connected'):t('workbench.connecting')}/>
          <select aria-label={t('workbench.robot')} value={robot??''} disabled={disabled||targetLocked||!!data?.preset} onChange={e=>selectAssembly(e.target.value)}>
            {Object.entries(robots).map(([id,label])=><option key={id} value={id}>{uiMessage(label)}</option>)}
          </select>
          <label>{t('workbench.hand')}<select aria-label={t('workbench.assembly')} value={assembly} disabled={handOptions.length<2||disabled||targetLocked||!!data?.preset} onChange={e=>selectAssembly(e.target.value)}>
            {!handOptions.length&&<option value={assembly}>{t('workbench.none')}</option>}
            {handOptions.map(([id,label])=><option key={id} value={id}>{uiMessage(label)}</option>)}
          </select></label>
          <div className="target-switch" role="group" aria-label={t('workbench.target')} title={targetLocked?t('workbench.stopFirst'):t('workbench.selectTarget')}>{(['simulator','robot'] as const).map(value=><button key={value} aria-pressed={runtimeTarget===value} disabled={disabled||targetLocked||!!data?.preset||(value==='simulator'&&data?.capabilities?.simulator===false)} onClick={()=>void send('/api/target',{request_id:requestId(),target:value,assembly})}>{value==='simulator'?t('common.sim'):t('common.hardware')}</button>)}</div>
          {isSim&&<><label>{t('workbench.scene')}<select aria-label={t('workbench.simScene')} value={scene} disabled={disabled||targetLocked} onChange={e=>void send('/api/target',{request_id:requestId(),target:runtimeTarget,assembly,scene:e.target.value})}>{Object.entries(data?.scenes||{empty:t('workbench.empty'),scene_001:'scene_001'}).map(([key,label])=><option key={key} value={key}>{uiMessage(label)}</option>)}</select></label><button className="icon-button reset" aria-label={t('workbench.reset')} title={t('workbench.reset')} disabled={disabled||!data?.modules.simulator?.owned||!data?.modules.simulator?.active||(live&&status?.state!=='idle')} onClick={()=>void send('/api/simulator/reset',{request_id:requestId(),instance_id:data?.modules.simulator?.instance_id})}><Icon name="refresh" size={16}/></button></>}
        </div>
        <div className="tools glass">
          <LanguagePicker/>
          <button className="icon-button" aria-label={t('common.modules')} title={t('workbench.manage')} aria-pressed={page==='modules'} onClick={()=>navigate(page==='modules'?'collection':'modules')}><Icon name="grid"/></button>
          <button className="icon-button" aria-label={t('workbench.help')} title={t('workbench.guide')} aria-pressed={page==='guide'} onClick={()=>navigate(page==='guide'?'collection':'guide')}><Icon name="help"/></button>
        </div>
      </nav>
    </header>
    <main>
      {error&&<div className="notice error" role="alert"><Icon name="warning"/><span>{error}</span>{retry?<button className="button secondary" disabled={busy||!online} onClick={()=>void send(retry.path,retry.body)}>{t('workbench.retry')}</button>:<button className="icon-button" aria-label={t('workbench.dismiss')} onClick={()=>setError('')}><Icon name="close"/></button>}</div>}
      {home&&<PreflightResult report={preflight.report} failure={preflight.failure}/>}
      {home&&referenceError&&<div className="notice error" role="alert" aria-label={t('workbench.referenceStatus')}>
        <Icon name="warning"/><span>{referenceError}</span>
      </div>}
      {home&&sameOutput&&status?.error&&<div className="notice error" role="alert">{t('workbench.recorderError')}{uiMessage(status.error)}</div>}
      {home&&viewed?.error&&<div className="notice error" role="alert">{t('workbench.libraryError')}{uiMessage(viewed.error)}</div>}
      {interruption&&page==='collection'&&<div className="recovery-actions">
        <strong>{taskNames[interruption.task]}{t('workbench.interrupted')}</strong>
        <button className="button secondary" onClick={()=>{if(logTask!==interruption.task)setLogs([]);setLogTask(interruption.task);}}>{t('workbench.viewLogs')}</button>
        <button className="button primary" disabled={!!launchReason}
          onClick={()=>void startAll(interruption.value)}>{t('workbench.continue')}</button>
      </div>}
      {logTask&&<section className="panel logs"><div className="panel-heading"><h2><Icon name="terminal"/>{taskNames[logTask]}{t('workbench.logs')}</h2><button className="icon-button" aria-label={t('workbench.closeLogs')} onClick={()=>setLogTask(null)}><Icon name="close"/></button></div><pre>{logs.join('\n')||t('workbench.emptyLogs')}</pre></section>}
      <div className={'desk'+(home?'':' detail')} ref={workspace}>
        <section className="center-stage" aria-label={home?t('workbench.preview'):page==='modules'?t('workbench.moduleManager'):t('workbench.guide')}>
          {home&&data&&<PreviewWindows key={selection} scope={selection} isSim={isSim} modules={moduleViews} referenceSource={referenceSource}
            disabled={disabled} onStart={startTask}/>}
          {!home&&<div className="detail-sheet glass">
            <div className="panel-heading"><h2>{page==='modules'?t('workbench.moduleManager'):t('workbench.guide')}</h2>
              <button className="icon-button" aria-label={t('workbench.home')} onClick={()=>navigate('collection')}><Icon name="close"/></button>
            </div>
            {page==='modules'&&moduleBrowser}
      {page==='guide'&&<OperatorGuide
        referenceName={taskNames.retarget}
        onController={()=>chooseModule('wbc')}
        onReference={()=>chooseModule('retarget')}
        onCollection={()=>navigate('collection')}/>}
          </div>}
          {home&&inspectModule&&<section className="module-sheet glass" aria-label={t('workbench.details')}>
            <div className="panel-heading">
              <button className="text-button" onClick={()=>chooseModule(selected)}>{t('workbench.allModules')}<Icon name="chevron" size={13}/></button>
              <button className="icon-button" aria-label={t('workbench.closeDetails')} onClick={()=>setInspectModule(false)}><Icon name="close"/></button>
            </div>
            {moduleBrowser}
          </section>}
          {home&&<div className="home-modules glass">{workflow.map(task=>
            <button key={task} aria-expanded={inspectModule&&selected===task}
              onClick={()=>{setInspectModule(!inspectModule||selected!==task);setSelected(task);setLogTask(null);}} title={t('workbench.view')+taskNames[task]}>
              <Icon name={task==='simulator'?'cube':task==='camera'?'camera':task==='wbc'?'wave':task==='collection'?'record':'human'} size={21}/>
              <span>{moduleLabels[task]}<StatusBadge active={data?.modules[task]?.active}/></span>
            </button>)}</div>}
          {externalModules.length>0&&<p className="muted small">{t('workbench.externalModules')}{(Object.entries(data?.modules||{}) as [Task,Module][]).filter(([,m])=>m.active&&!m.owned).map(([task])=>taskNames[task]).join(t('common.separator'))}{t('common.period')}</p>}
        </section>
        <aside className={'operation-panel glass'+(compactControls?' collapsed':'')} aria-label={t('common.sidebar')}>
          <header className="inspector-heading">
            <h2>{t('workbench.currentTask')}</h2>
            <button className="config-toggle" aria-expanded={!compactControls} onClick={()=>setCompactControls(!compactControls)}>
            <Icon name="settings"/>{compactControls?t('workbench.expand'):t('workbench.collapse')}<span>{referenceAvailable?modeLabels[currentReferenceMode]:t('workbench.previewMode')}</span><Icon name="chevron" size={15}/>
            </button>
            <span className={'target-label'+(isSim?'':' hardware')}>{targetName}</span>
          </header>
          <div className="inspector" role="region" aria-label={t('workbench.session')}>
            <section className="collection-setup">
              <div className="task-title">
                <button title={listPath||t('workbench.setup')} aria-label={t('workbench.folder')} disabled={disabled} onClick={()=>setSessionDialog({intent:'settings'})}>
                  <span>{settings.session||t('workbench.setup')}</span><Icon name="pen" size={15}/>
                </button>
                <strong>{progressSaved??'—'}<small>{target?t('workbench.targetCount', {target}):t('workbench.episodes')}</small></strong>
              </div>
            {progressPercent!==null&&<div className="progress" role="progressbar" aria-label={t('workbench.progress')} aria-valuenow={progressSaved} aria-valuemin={0} aria-valuemax={Math.max(target,progressSaved!)}><div style={{width:`${progressPercent}%`}}/></div>}
            </section>
            <div className="control-settings">
            {referenceAvailable&&<section className="group">
              <div className="group-title">
                <h2><Icon name="human"/>{t('workbench.reference')}</h2>
                <PanelHelp label={t('reference.help')} icon={referenceLocked?'lock':'info'}>
                  {referenceLocked&&<p>{t('reference.unlock')}</p>}
                  {canUsePlanner&&<p>{t('reference.localPlanner')}</p>}
                  {humanInputMode&&<p>{t('reference.autoSave')}</p>}
                  {canUseVla&&<p>{editableVla?t('reference.modelSource'):t('reference.vlaSource')}</p>}
                  {humanInputMode&&picoBuffer?.enabled&&<p>{t('reference.sampling')}{picoBuffer.latest_frame?t('reference.latest'):t('reference.interpolation', {delay_ms:picoBuffer.delay_ms})}{t('common.period')}
                    {picoBuffer.sample_input_age_ms!==undefined&&t('reference.sampleAge', {value:picoBuffer.sample_input_age_ms.toFixed(1)})}</p>}
                  {hybridMode&&<p>{t('reference.hybridControls')}</p>}
                  {data?.retarget_only?<p>{t('reference.retargetOnly')}</p>:humanInputMode&&webControls
                    ?<p>{t('reference.webControls')}</p>
                    :usesController&&referenceAvailable&&<p>{t('reference.sticks')}</p>}
                  {handoverContext&&<p role="status" aria-label={t('reference.handoverStatus')}>{t('reference.current')}{handoverLabels[referenceStatus?.mode||'']||referenceMode}{(handoverUnavailable||handoverNotice)&&' · '+(handoverUnavailable||handoverNotice)}</p>}
                </PanelHelp>
                {hybridMode&&referenceActive&&referenceStatus?.hybrid_upper_held&&!referencePaused&&!referenceHeld&&!referenceError&&
                  <PanelHelp label={t('reference.upperHeld')} icon="pause" badge={t('reference.upperHold')}>
                    <p>{t('reference.holdReason')}</p>
                    {referenceStatus.hybrid_upper_hold_ticks!==undefined&&<p>{t('reference.holdCount')}{referenceStatus.hybrid_upper_hold_ticks}{t('reference.frames')}</p>}
                  </PanelHelp>}
                {(referencePaused||referenceHeld)&&!referenceError&&
                  <PanelHelp label={referencePaused?t('reference.pausedLabel'):t('reference.heldLabel')} icon="pause" badge={referencePaused?t('reference.pause'):t('reference.hold')}>
                    <p>{referencePaused?t('reference.resumeHint'):holdingReason||t('reference.awaitInput')}</p>
                  </PanelHelp>}
              </div>
              <div className="config-row">
                <label>{t('reference.mode')}
                  <select aria-label={t('reference.mode')} value={selectedReferenceMode} disabled={disabled||referenceInitializing||data?.retarget_only} onChange={e=>void changeReferenceMode(e.target.value)}>
                    <option value="retarget" disabled={!canRetarget||!supportsMode('retarget')||(handoverContext&&!handoverReady&&selectedReferenceMode!=='retarget')}>{t('reference.retarget')}</option>
                    <option value="planner" disabled={!canUsePlanner||modelInputUnavailable}>{t('reference.planner')}</option>
                    <option value="retarget+planner" disabled={!canUseHybrid}>{t('reference.hybrid')}</option>
                    <option value="vla" disabled={!canUseVla||modelInputUnavailable||(handoverContext&&!handoverReady&&!inferenceMode)}>{t('reference.inferenceMode')}</option>
                  </select>
                </label>
          {humanInputMode&&inputSources.length>1&&<label>{t('reference.inputLabel')}<select aria-label={t('reference.input')} value={inputSource} disabled={disabled||referenceLocked} onChange={e=>void send('/api/input-source',{target:runtimeTarget,assembly,source:e.target.value})}>{inputSources.map(([id,label])=><option key={id} value={id}>{uiMessage(label)}</option>)}</select></label>}
          {humanInputMode&&<label>{t('reference.retargetLabel')}<select aria-label={t('reference.retargetConfig')} title={profileDisplay.title(retargetProfiles,retargetConfig)} value={retargetConfig} disabled={disabled||referenceLocked} onChange={e=>void send('/api/retarget/config',{target:runtimeTarget,assembly,config:e.target.value})}>
          {!retargetConfigs.includes(retargetConfig)&&<option value={retargetConfig}>{retargetConfig?retargetConfig+t('reference.unavailable'):t('reference.selectProfile')}</option>}
          <ProfileOptions names={retargetConfigs} profiles={retargetProfiles}/>
        </select></label>}
        {inferenceMode&&vlaConfigs.length>0&&<label>{t('reference.highLevelPolicy')}<select aria-label={t('reference.highLevelPolicy')} title={profileDisplay.title(inference,vlaConfig)} value={vlaConfig} disabled={disabled||referenceLocked} onChange={e=>void send('/api/reference/config',{target:runtimeTarget,assembly,source:'vla',vla_config:e.target.value})}>
          {!vlaConfigs.includes(vlaConfig)&&<option value={vlaConfig}>{vlaConfig}{t('reference.unavailable')}</option>}
          <ProfileOptions names={vlaConfigs} profiles={inference}/>
        </select></label>}
        {plannerMode&&<label>{t('reference.plannerLabel')}<select aria-label={t('reference.plannerConfig')} title={profileDisplay.title(planner,plannerConfig)} value={plannerConfig} disabled={disabled||referenceLocked} onChange={e=>void send('/api/reference/config',{target:runtimeTarget,assembly,source:hybridMode?'retarget+planner':'planner',config:e.target.value})}>{!availablePlans.includes(plannerConfig)&&<option value={plannerConfig}>{plannerConfig}{t('reference.unavailable')}</option>}<ProfileOptions names={availablePlans} profiles={planner}/></select></label>}
              </div>
      {heightMode!=='none'&&<div className="height-setting">
        <label htmlFor="startup-height">{t('reference.height')}</label>
        <PanelHelp label={t('reference.heightInfo')}><p>{t(heightMode==='required'?'workbench.heightRequired':'reference.autoHeight')}</p></PanelHelp>
        <input id="startup-height" aria-invalid={!validHeight} type="number" required={heightMode==='required'} placeholder={t(heightMode==='required'?'reference.required':'reference.automatic')} min={1} max={2.4} step={0.01} value={height} disabled={disabled} onChange={event=>setHeight(event.target.value)}/>
      </div>}
      {humanInputMode&&webControls&&<div className="scene-controls reference-controls">{(['pause','resume','ground','reset'] as const).map(action=><button key={action} className="button secondary" disabled={disabled||!referenceActive} onClick={()=>void send('/api/reference/control',{target:runtimeTarget,action})}>{{pause:t('reference.pauseButton'),resume:t('reference.resumeButton'),ground:t('reference.ground'),reset:t('reference.recalibrate')}[action]}</button>)}</div>}
      {inferenceMode&&editableVla&&<section className="inference-settings" aria-label={t('reference.settings')}>
        <div className="inference-server">
          <label>{t('reference.serverIp')}
            <input value={vlaDraft.host} placeholder="127.0.0.1" disabled={disabled||referenceActive} onChange={e=>editInference({host:e.target.value})}/>
          </label>
          <label>{t('reference.port')}
            <input aria-label={t('reference.serverPort')} type="number" min="1" max="65535" value={vlaDraft.port} disabled={disabled||referenceActive} onChange={e=>editInference({port:Number(e.target.value)})}/>
          </label>
        </div>
        <div className="rtc-controls">
          <div className="rtc-toggle">
            <div>
              <label htmlFor="enable-rtc">RTC</label>
              <PanelHelp label={t('reference.rtcInfo')} icon={referenceActive?'lock':'info'}>
                <p>{t('reference.rtcHint')}</p>
                <p>{t('reference.prefix')}{Math.round(vlaDraft.prefix_steps/30*1000)}{t('reference.chunk')}</p>
              </PanelHelp>
            </div>
            <input id="enable-rtc" type="checkbox" aria-label={t('reference.enableRtc')} checked={vlaDraft.enable_rtc} disabled={disabled||referenceActive} onChange={e=>editInference({enable_rtc:e.target.checked})}/>
          </div>
          <label>{t('reference.prefixSteps')}
            <input aria-label={t('reference.rtcPrefix')} type="number" min="0" max="4095" value={vlaDraft.prefix_steps} disabled={disabled||referenceActive||!vlaDraft.enable_rtc} onChange={e=>editInference({prefix_steps:Number(e.target.value)})}/>
          </label>
          <label>{t('reference.steps')}
            <input aria-label={t('reference.executionSteps')} type="number" min="1" max={4096-vlaDraft.prefix_steps} value={vlaDraft.execution_steps} disabled={disabled||referenceActive||!vlaDraft.enable_rtc} onChange={e=>editInference({execution_steps:Number(e.target.value)})}/>
          </label>
        </div>
        <div>
          <div className="inference-actions">
            <label htmlFor="inference-instruction">{t('reference.instruction')}</label>
            {vlaDirty&&<button className="button secondary" disabled={disabled} onClick={()=>setVlaDirty(false)}>{t('reference.cancelEdit')}</button>}
            <button className="button primary" disabled={disabled||!vlaDirty||!vlaDraft.host.trim()||!Number.isInteger(vlaDraft.port)||vlaDraft.port<1||vlaDraft.port>65535} onClick={async()=>{if(await send('/api/reference/vla',{target:runtimeTarget,assembly,...vlaDraft,vla_config:vlaConfig})){setVlaDirty(false);}}}>{t('reference.save')}{referenceActive?t('reference.apply'):''}</button>
          </div>
          <textarea id="inference-instruction" rows={2} value={vlaDraft.instruction} disabled={disabled} onChange={e=>editInference({instruction:e.target.value})}/>
        </div>
      </section>}
            </section>}
            <section className="group">
              <div className="group-title">
                <h2><Icon name="wave"/>{t('common.controller')}</h2>
                <PanelHelp label={t('controller.help')} icon={wbc?.active?'lock':'info'}>
                  {featured.length>0&&<>
                    <p>{t('controller.preset')}</p>
                    <p>{t('controller.weights')}{featured.map((name,index)=>
                      <span key={name}>{index>0&&' · '}<a href={policies[name].url} target="_blank" rel="noreferrer">{profileDisplay.label(policies,name)}</a></span>)}</p>
                  </>}
                  {wbc?.active&&<p>{wbc.owned?t('controller.loaded', {value:activeWbcConfig||t('controller.seeCommand')}):t('controller.externalController')}</p>}
                  {wbc?.active&&wbcControl?.state==='fixstand'&&!wbcControl.stand_complete&&<p>{t('controller.standing')}</p>}
                  <p>{wbcUnavailable?t('controller.install'):!data?.capabilities?.pico_guide?t('controller.instructions'):!hasVelocity?t('controller.standTracking'):t('controller.velocityHelp')}</p>
                </PanelHelp>
              </div>
              <div className="config-row">
                <label>{t('controller.profile')}
                  <select aria-label={t('controller.profile')} title={profileDisplay.title(policies,wbcConfig)} value={wbcConfig} disabled={wbcUnavailable||disabled||!!wbc?.active}
                    onChange={e=>void send('/api/wbc/config',{target:runtimeTarget,assembly,config:e.target.value})}>
                    {!wbcConfigs.includes(wbcConfig)&&<option value={wbcConfig}>{wbcConfig?wbcConfig+t('controller.missing'):wbcConfigs.length?t('reference.selectProfile'):t('controller.noProfiles')}</option>}
                    <ProfileOptions names={wbcConfigs} profiles={policies}/>
                  </select>
                </label>
              </div>
      {!wbcUnavailable&&<section className={'wbc-mode-controls'+(wbc?.active?'':' inactive')} aria-label={t('controller.controls')}>
        <span className="mode-badge badge" role="status">{wbc?.active?(wbcControl?.state?stateLabel(wbcControl.state):'—'):t('modules.inactive')}</span>
        <div className="scene-controls">
          {wbcStates.map(state=><button key={state} className={`button ${state==='passive'?'danger':'secondary'}`} disabled={disabled||!wbc?.active||!wbcControl?.state||!wbcControl.allowed?.includes(state)} onClick={()=>void send('/api/wbc/mode',{request_id:requestId(),target:runtimeTarget,assembly,stream_id:wbcControl?.stream_id,expected_state:wbcControl?.state,state})}>{stateLabel(state)}</button>)}
        </div>
      </section>}
            </section>
            </div>
            <section className="group collection-folder">
              <header>
                <div className="group-title">
                  <h2><Icon name="folder"/>{t('recording.heading')}</h2>
                  <PanelHelp label={t('recording.help')}>
                    <p>{t('recording.steps')}</p>
                    {recorderPresets&&<p>{t('recording.profileHelp')}</p>}
                    {isSim&&<p>{t('recording.sceneHelp')}</p>}
                  </PanelHelp>
                </div>
                <span className={'badge '+(recording?'recording':'')}>{phase}</span></header>
              {recorderPresets&&recorderPreset&&<div className="config-row">
                <label>{t('recording.profile')}
                  <select aria-label={t('recording.profile')} value={recorderPreset} disabled={disabled||live}
                    onChange={e=>void send('/api/collection/config',{target:runtimeTarget,assembly,config:e.target.value})}>
                    {!recorderPresets[recorderPreset]&&<option value={recorderPreset} disabled>{t('recording.removed')}</option>}
                    {Object.entries(recorderPresets).map(([id,preset])=><option key={id} value={id}>{uiMessage(preset.label)}</option>)}
                  </select>
                </label>
              </div>}
            </section>
            <section className="group history-panel" ref={historyPanel} aria-label={t('recording.library')}>
              <EpisodeList key={listPath} scrollRef={episodeScroller} output={listPath} rows={rows??[]} count={progressSaved} canDelete={canDelete}
                onDelete={e=>setDeleteTarget({request_id:requestId(),output:listPath,...identity,name:e.name,start_id:e.start_id!})}
                action={data?.capabilities?.export&&<button type="button" className="button secondary small" disabled={disabled}
                  onClick={()=>startTask('export')}><Icon name="external" size={14}/>{data.modules.export?.active?t('recording.converting'):t('common.convert')}</button>}>
                {!viewed?.error&&(!lookupRequired||viewed)&&!rows?.length&&<div className="empty">{t('recording.empty')}</div>}
              </EpisodeList>
            </section>
          </div>
        </aside>
      </div>
      {stopNotice&&<div className="stop-notice glass" role="status"><Icon name="check" size={16}/>{t('workbench.stopped')}</div>}
    </main>

    <footer className={`recording-bar ${recording?'is-recording':''}`} aria-label={t('recording.controls')}>
      <div className="dock-side">
        <button className="glass" aria-label={t('recording.library')} onClick={showHistory}>
          <Icon name="folder"/><span>{t('recording.library')}</span><b>{progressSaved??'—'}</b>
        </button>
      </div>
      <div className="transport glass">
        <span className="recording-timer" aria-label={t('recording.duration')} title={elapsedText==='--:--'?t('recording.noStartTime'):t('recording.duration')}>{elapsedText}</span>
        {recording
          ? <button className="icon-button discard" title={t('recording.discardNow')} aria-label={t('common.discard')}
              disabled={disabled||!ready||!collector?.instance_id||!status?.attempt_id}
              onClick={()=>episode('discard')}><Icon name="trash" size={17}/></button>
          : <span className="transport-divider" aria-hidden="true"/>}
        {recording
          ? <button className="button" disabled={disabled||!ready} onClick={()=>episode('save')}><Icon name="save" size={15}/>{saving?t('recording.savingProgress'):t('common.stopSave')}</button>
          : <button className="button record-button" disabled={disabled||!canStart} onClick={()=>episode('start')}><Icon name="record" size={15}/>{t('common.record')}</button>}
      </div>
      <div className="dock-side">
        {launchButton}
        <button className="button glass stop" aria-busy={!!stoppingAll} disabled={disabled||!canStopAll} onClick={()=>void stopAll()}><Icon name={stoppingAll?'refresh':'stop'}/><span>{stoppingAll?stoppingAll==='collection'?t('recording.finishing'):t('recording.stopping', {value:taskNames[stoppingAll]}):t('common.stop')}</span></button>
      </div>
    </footer>

    {sessionDialog&&<SessionDialog initial={settings} intent={sessionDialog.intent} initialError={sessionDialog.error} heightMode={heightMode} collectorActive={live} retargetActive={!!retarget?.active} activeHeight={activeHeight} disabled={disabled} onClose={()=>setSessionDialog(null)} onSave={saveSession}/>}
    {exportOpen&&<ExportDialog initial={listPath||capture?.output||''} root={data?.collections_root} sessions={data?.sessions}
      job={data?.modules.export} onStop={()=>stopTask('export')} browseFrom={settings.root||data?.collections_root||'/'} destination={data?.conversion_dir} disabled={disabled} error={error} onClose={()=>setExportOpen(false)} onStart={startExport}/>}
    {deleteTarget&&<dialog ref={deleteDialog} className="session-dialog delete-dialog" aria-labelledby="delete-title" aria-describedby="delete-note" onCancel={()=>setDeleteTarget(null)} onClose={()=>setDeleteTarget(null)}>
      <h2 id="delete-title">{t('recording.deleteTitle')}</h2>
      <dl><dt>Episode</dt><dd><code>{deleteTarget.name}</code></dd><dt>{t('recording.directory')}</dt><dd><code>{deleteTarget.output}</code></dd></dl>
      <p id="delete-note" className="muted">{t('recording.deleteInfo')}</p>
      <footer><button type="button" className="button secondary" autoFocus onClick={()=>setDeleteTarget(null)}>{t('common.cancel')}</button><button type="button" className="button danger" disabled={!deleteStillMatches} onClick={async()=>{await send('/api/episodes/delete-saved',deleteTarget);setDeleteTarget(null);}}>{t('recording.delete')}</button></footer>
    </dialog>}
  </div>;
}
