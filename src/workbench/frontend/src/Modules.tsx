import {message as uiMessage} from './i18n/backend';
import {useTranslation} from 'react-i18next';
// Module browser follows Robot Policy Deploy's list/detail layout.
import {useEffect,useState} from 'react';
import {Icon} from './icons';
import {Viewer} from './Viewer';
import {StatusBadge} from './StatusBadge';
export type Task = 'retarget'|'planner'|'wbc'|'collection'|'camera'|'simulator'|'export'|'smpl';
export type Module = {status:string;pendingAction?:'start'|'stop';reason?:string;reason_code?:string;viewer_code?:string;active:boolean;owned:boolean;instance_id?:string;exit_code?:number;pid?:number;pids?:number[];command?:string[];viewer_proxy_url?:string;viewer_message?:string;result?:{name?:string;phase?:string;stage?:string;completed?:number;total?:number;dataset?:string;archive?:string;error?:string;validation?:{episodes:number;frames:number}}};
export function useTaskNames():Record<Task,string>{
  const {t}=useTranslation();
  return {retarget:'Reference Motion',wbc:t('common.controller'),collection:t('common.recorder'),camera:t('common.camera'),smpl:'PICO SMPL',simulator:t('modules.simulator'),export:t('common.convert'),planner:'Reference Motion'};
}

const commandText=(args:string[])=>args.map(arg=>/^[\w./:=@+-]+$/.test(arg)?arg:"'"+arg.replaceAll("'","'\\''")+"'").join(' ');
export function Modules({robot,hands,compact=false,target='robot',referenceSource='retarget',modules,selected:requested,onSelect,onStart,onStop,onCollection,disabled,validating}:{robot:string;hands:boolean;compact?:boolean;target?:'robot'|'simulator';referenceSource?:'retarget'|'planner';modules:Partial<Record<Task,Module>>;selected:Task;onSelect:(task:Task)=>void;onStart:(task:Task)=>void;onStop:(task:Task)=>void;onCollection:()=>void;disabled:boolean;validating:boolean}) {
  const {t}=useTranslation();
  const taskNames=useTaskNames();
  const descriptions:Record<Task,string>={smpl:t('modules.smplDescription'),planner:t('modules.plannerDescription'),simulator:t('modules.simDescription'),retarget:t('modules.retargetDescription'),wbc:t('modules.controllerDescription'),collection:t('modules.recorderDescription'),camera:t('modules.cameraDescription'),export:t('modules.exportDescription')};
  const selected=requested==='retarget'||requested==='planner'?referenceSource:requested;
  const [tab,setTab]=useState(compact?'status':'viewer');const [logs,setLogs]=useState<string[]>([]);
  const m=modules[selected];const visual=selected==='retarget'||selected==='planner'||selected==='camera'||selected==='smpl'||selected==='simulator';
  let description=descriptions[selected];
  if(m?.status==='unavailable'){
    description=uiMessage(m.reason,m.reason_code)||(selected==='wbc'?t('modules.noController', {robot}):t('modules.unsupported', {robot, value:taskNames[selected]}));
  }else if(target==='simulator'&&selected==='wbc'){
    description=t('modules.simTarget', {robot, value:hands?t('modules.fullBody'):t('modules.body')});
  }else if(target==='simulator'&&selected==='collection'){
    description=t('modules.simRecorder');
  }
  const currentTab=tab==='viewer'&&!visual?'status':tab;
  useEffect(()=>{let alive=true;let timer:ReturnType<typeof setTimeout>;setLogs([]);async function refresh(){try{const r=await fetch(`/api/logs/${selected}`,{signal:AbortSignal.timeout(5000)});if(alive&&r.ok)setLogs(await r.json());}catch{if(alive)setLogs([t('modules.logError')]);}finally{if(alive)timer=setTimeout(refresh,1500);}}if(currentTab==='logs')void refresh();return()=>{alive=false;clearTimeout(timer);};},[selected,currentTab]);
  const buttons=(task:Task)=>{
    const entry=modules[task];
    if(entry?.status==='unavailable')return null;
    const starting=entry?.pendingAction==='start'||entry?.status==='starting';
    const stopping=entry?.pendingAction==='stop'||entry?.status==='stopping';
    const startLabel=starting?t('modules.starting'):entry?.active?t('modules.active'):task==='collection'?t('modules.prepare'):t('modules.run');
    return <>
      <button className="button secondary small" aria-label={t('modules.stopTask', {value:taskNames[task]})}
        aria-busy={stopping} disabled={disabled||!entry?.active||!entry.owned||stopping||task==='collection'&&validating} onClick={()=>onStop(task)}>
        <Icon name={stopping?'refresh':'stop'} size={16}/>{t(stopping?'modules.stopping':'modules.stop')}
      </button>
      {entry?.status!=='external'&&<button className="button primary small" aria-label={t('modules.runTask', {value:taskNames[task]})}
        aria-busy={starting} disabled={disabled||entry?.active||starting||stopping} onClick={()=>onStart(task)}>
        <Icon name={starting?'refresh':'play'} size={16}/>{startLabel}
      </button>}
    </>;
  };
  return <div className={compact?'module-popover':'modules-page'}>{!compact&&<section className="module-list" aria-label={t('modules.run')}>{(Object.keys(taskNames) as Task[]).filter(task=>task!=='planner'&&(task!=='simulator'||target==='simulator')).map(task=>task==='retarget'?referenceSource:task).map(task=><article className={`module-row ${selected===task?'selected':''}`} key={task}><button className="module-select" aria-label={t('modules.viewTask', {value:taskNames[task]})} aria-pressed={selected===task} onClick={()=>{onSelect(task);setTab('viewer');}}><Icon name={task==='wbc'?'robot':task==='collection'?'record':task==='camera'?'camera':'retarget'}/><span>{taskNames[task]}</span><StatusBadge active={modules[task]?.active}/></button><div className="module-row-actions">{buttons(task)}</div></article>)}</section>}
    <section className="module-detail"><header className="module-detail-heading"><div><h2>{taskNames[selected]}</h2><StatusBadge active={m?.active}/></div><div className="page-actions">{buttons(selected)}</div></header>{m?.status==='external'&&<p className="external-note">{t('modules.externalHint')}</p>}
      <div className="tabs" role="tablist" aria-label={t('modules.tabs')}>{[...(!compact&&visual?[['viewer',t('modules.viewer')]]:[]),['status',t('modules.status')],['logs',t('modules.logs')],['command',t('modules.command')]].map(([key,title])=><button role="tab" aria-selected={currentTab===key} className={currentTab===key?'active':''} key={key} onClick={()=>setTab(key)}>{title}</button>)}</div>
      {currentTab==='viewer'&&<Viewer starting={m?.pendingAction==='start'} task={{id:selected,label:taskNames[selected],instance_id:m?.instance_id,status:m?.status||'idle',active:!!m?.active,viewer_proxy_url:m?.viewer_proxy_url,message:uiMessage(m?.reason??m?.viewer_message,m?.reason_code??m?.viewer_code)}} disabled={disabled} onStart={()=>onStart(selected)}/>}
      {currentTab==='status'&&<div className="module-status"><p>{description}</p><dl><div><dt>{t('modules.owner')}</dt><dd>{m?.active?(m.owned?t('modules.workbench'):t('modules.external')):t('modules.inactive')}</dd></div><div><dt>PID</dt><dd>{m?.pid||m?.pids?.join(', ')||'—'}</dd></div><div><dt>{t('modules.exitCode')}</dt><dd>{m?.exit_code??'—'}</dd></div></dl>{selected==='collection'&&<button className="button secondary" onClick={onCollection}>{t('modules.openRecorder')}</button>}</div>}
      {currentTab==='status'&&selected==='export'&&<ExportResult task={m}/>}
      {currentTab==='logs'&&(m?.active&&!m.owned?<p className="external-note">{t('modules.externalLogs')}</p>:<pre>{logs.join('\n')||t('workbench.emptyLogs')}</pre>)}
      {currentTab==='command'&&<><p className="muted">{m?.active?t('modules.current'):t('modules.last')}</p><pre>source .env{'\n'}{commandText(m?.command||[])||t('modules.noCommand')}</pre></>}
    </section></div>;
}

export function ExportResult({task}:{task?:Module}){
  const {t}=useTranslation();
  const exportPhases:Record<string,string>={converting:t('modules.converting'),done:t('modules.done'),failed:t('modules.failed'),stopped:t('modules.stopped')};
  const result=task?.result;
  if(!task||!result?.phase)return null;
  const interrupted=['lost','failed','stopped'].includes(task.status)&&
    !['done','failed','stopped'].includes(result.phase);
  const phase=interrupted?t('modules.interrupted'):exportPhases[result.phase]||result.phase;
  const paths=[['LeRobot',result.dataset],[t('modules.report'),result.archive]];
  return <div className="export-result">
    <div role="status"><strong>{result.name||result.dataset?.split('/').pop()||'LeRobot'}</strong><span>{phase}</span>
      {result.validation&&<span>{result.validation.episodes}{t('modules.episodes')}{result.validation.frames}{t('modules.frames')}</span>}
    </div>
    {result.phase==='converting'&&!interrupted&&!!result.total&&<div className="conversion-progress">
      <span>{t(result.stage==='validating'?'conversion.validating':result.stage==='encoding'?'conversion.encoding':'conversion.selecting')}</span>
      <span>{result.completed??0} / {result.total} · {Math.floor(100*(result.completed??0)/result.total)}%</span>
      <progress aria-label={t('conversion.progress')} value={result.completed??0} max={result.total}/>
    </div>}
    {result.error&&<p className="warning-text" role="alert">{uiMessage(result.error)}</p>}
    {result.phase==='done'&&result.dataset&&<code>{result.dataset}</code>}
    {result.phase!=='converting'&&result.archive&&<details>
      <summary>{result.phase==='done'?t('modules.path'):t('modules.destination')}</summary>
      {paths.map(([label,path])=>path&&(result.phase!=='done'||path!==result.dataset)&&<div key={label}>{label} <code>{path}</code></div>)}
    </details>}
  </div>;
}
