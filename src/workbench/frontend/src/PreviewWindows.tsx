import {message as uiMessage} from './i18n/backend';
import {useTranslation} from 'react-i18next';
import {useEffect, useState} from 'react';
import {Icon} from './icons';
import {type Module, type Task, useTaskNames} from './Modules';
import {Viewer} from './Viewer';

type ViewSource='simulator'|'reference'|'smpl'|'camera';

type Layout='single'|'pip'|'doublePip'|'split'|'triple'|'grid';
const layouts:Record<Layout,{label:string;count:number;path:string}>={
  single:{label:'preview.single',count:1,path:''},
  pip:{label:'preview.inset',count:2,path:'M13 11h6v5h-6z'},
  doublePip:{label:'preview.twoInsets',count:3,path:'M14 7h5v4h-5zM14 13h5v4h-5z'},
  split:{label:'preview.split',count:2,path:'M12 4v16'},
  triple:{label:'preview.main',count:3,path:'M14 4v16m0-8h8'},
  grid:{label:'preview.grid',count:4,path:'M12 4v16M2 12h20'}
};

type Preferences={order:number[];layout:Layout;choices:ViewSource[]};
function readPreferences(key:string,defaults:Preferences):Preferences {
  try {
    const p=JSON.parse(localStorage.getItem(key)||'null');
    if(p && Object.hasOwn(layouts,p.layout) && Array.isArray(p.order) &&
      [...p.order].sort().join(',')==='0,1,2,3' && p.order.every(Number.isInteger) &&
      Array.isArray(p.choices) && p.choices.length===4 && p.choices.every((v:unknown)=>
        typeof v==='string' && (defaults.choices.includes(v as ViewSource)||v==='camera'||v==='smpl'||v.startsWith('camera:/')))){
      return {...p,choices:p.choices.map((v:string)=>v.startsWith('camera:')?'camera':v)};
    }
  } catch { /* The preview also works without browser storage. */ }
  return defaults;
}

export function PreviewWindows({isSim,modules,referenceSource,scope,disabled,onStart}:{
  isSim:boolean; modules?:Partial<Record<Task,Module>>; referenceSource:'retarget'|'planner';
  scope:string; disabled:boolean; onStart:(task:Task)=>void;
}){
  const {t}=useTranslation();
  const taskNames=useTaskNames();
  const storageKey='sim2real.preview.v1.'+scope;
  const [prefs,setPrefs]=useState<Preferences>(()=>readPreferences(storageKey,{
    layout:'split',
    choices:isSim?['simulator','camera','reference','camera']:['reference','camera','smpl','camera'],
    order:[0,1,2,3]
  }));
  const [narrow,setNarrow]=useState(()=>matchMedia('(max-width: 700px)').matches);
  const [compactLayout,setCompactLayout]=useState<Layout>('single');
  const [expanded,setExpanded]=useState(false);
  useEffect(()=>{
    const query=matchMedia('(max-width: 700px)');
    const update=()=>setNarrow(query.matches);
    const escape=(event:KeyboardEvent)=>{if(event.key==='Escape')setExpanded(false);};
    query.addEventListener('change',update);
    window.addEventListener('keydown',escape);
    return ()=>{query.removeEventListener('change',update);window.removeEventListener('keydown',escape);};
  },[]);
  const layout=narrow?compactLayout:prefs.layout;
  const count=layouts[layout].count;
  function change(patch:Partial<Preferences>){
    const next={...prefs,...patch};
    setPrefs(next);
    try{localStorage.setItem(storageKey,JSON.stringify(next));}catch{ /* private browsing */ }
  }
  function promote(index:number){
    // Move the view with CSS. Reordering or remounting a viewer iframe resets its camera.
    const order=[...prefs.order];
    const position=order.indexOf(index);
    [order[0],order[position]]=[index,order[0]];
    change({order});
  }
  return <div className={'preview-stage'+(expanded?' expanded':'')}>
    <header className="preview-toolbar">
      <h2>{t('workbench.preview')}</h2>
      <div role="group" aria-label={t('preview.layout')} className="preview-layout">
        {(Object.keys(layouts) as Layout[]).map(key=>
          <button key={key} title={t(layouts[key].label)} aria-label={t(layouts[key].label)} aria-pressed={layout===key}
            onClick={()=>narrow?setCompactLayout(key):change({layout:key})}>
            <svg width="21" height="21" viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.6" aria-hidden="true">
              <rect x="2" y="4" width="20" height="16" rx="3"/><path d={layouts[key].path}/>
            </svg>
          </button>)}
      </div>
      <button className="icon-button" aria-label={expanded?t('preview.exitFocus'):t('preview.focus')} title={t('preview.focus')} onClick={()=>setExpanded(!expanded)}><Icon name={expanded?'close':'expand'}/></button>
    </header>
    <div className={'collection-views '+layout}>
      {prefs.choices.map((choice,index)=>{
        const pos=prefs.order.indexOf(index);
        if(pos>=count)return null;
        const task=choice==='reference'?referenceSource:choice==='smpl'||choice==='simulator'?choice:'camera';
        const m=modules?.[task];
        return <section className="collection-view" data-position={pos} style={{order:pos}} key={index}>
          <Viewer viewId={scope+':'+index} starting={m?.pendingAction==='start'} selector={<div className="viewer-selector">
            <select id={'viewer-'+index} aria-label={t(pos===0?'preview.mainSource':'preview.sideSource')} value={choice}
              onChange={e=>change({choices:prefs.choices.map((v,i)=>i===index?e.target.value as ViewSource:v)})}>
              {isSim&&<option value="simulator">{taskNames.simulator}</option>}
              <option value="reference" disabled={modules?.[referenceSource]?.status==='unavailable'}>{taskNames[referenceSource]}</option>
              <option value="smpl" disabled={modules?.smpl?.status==='unavailable'}>{taskNames.smpl}</option>
              <option value="camera">{taskNames.camera}</option>
            </select>
            {pos>0&&<button className="icon-button" aria-label={t('preview.promote',{label:taskNames[task]})} title={t('preview.swap')} onClick={()=>promote(index)}><Icon name="retarget" size={16}/></button>}
          </div>} task={{id:task,label:taskNames[task],instance_id:m?.instance_id,active:!!m?.active,
            status:m?.status||'idle',viewer_proxy_url:m?.viewer_proxy_url,message:uiMessage(m?.reason??m?.viewer_message,m?.reason_code??m?.viewer_code)}}
            disabled={disabled} onStart={()=>onStart(task)}/>
        </section>;
      })}
    </div>
  </div>;
}
