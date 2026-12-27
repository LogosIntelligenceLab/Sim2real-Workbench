import {message as uiMessage} from './i18n/backend';
import {useTranslation} from 'react-i18next';
import {useEffect,useId,useRef,useState,type ReactNode,type Ref} from 'react';
import {Icon} from './icons';
import {PanelHelp} from './PanelHelp';

export type Episode = {
  name:string; start_id?:string; complete:boolean; phase:string;
  invalid:boolean; duration_s:number; error?:string;
};
type Report = {
  name:string; start_id:string; passed:boolean; missing_required:string[];
  missing_optional:string[]; mismatched:string[]; counts:Record<string,number>;
};
const identity=(row:Episode)=>row.name+'-'+row.start_id;
const readable=(row:Episode)=>!!row.start_id&&row.start_id!=='0';

function Signals({report}:{report:Report}){
  const {t}=useTranslation();
  return <>
    {([[t('episodes.required'),report.missing_required],[t('episodes.optional'),report.missing_optional],
        [t('episodes.mismatch'),report.mismatched]] as const).map(([label,names])=>names.length>0&&
      <div key={label}><strong>{label}</strong>{names.map(name=><code key={name}>{name}</code>)}</div>)}
    <div><strong>{t('episodes.counts')}</strong>{Object.entries(report.counts).map(([topic,count])=>
      <code key={topic}>{topic} · {count}</code>)}</div>
  </>;
}

function EpisodeActions({name,children}:{name:string;children:ReactNode}){
  const {t}=useTranslation();
  const id=useId();
  const menu=useRef<HTMLDivElement>(null);
  const trigger=useRef<HTMLButtonElement>(null);
  useEffect(()=>{
    const box=menu.current!,button=trigger.current!;
    let top=0;
    // A scroll that brought the button into view can finish after the click.
    const dismiss=()=>{
      if(button.getBoundingClientRect().top!==top)box.hidePopover();
    };
    const close=()=>box.hidePopover();
    const detach=()=>{
      window.removeEventListener('scroll',dismiss,true);
      window.removeEventListener('resize',close);
    };
    const toggle=()=>{
      if(!box.matches(':popover-open')){detach();return;}
      const rect=button.getBoundingClientRect();
      top=rect.top;
      const below=rect.bottom+4;
      box.style.right=Math.max(8,window.innerWidth-rect.right)+'px';
      box.style.top=(below+box.offsetHeight<=window.innerHeight-4?below:Math.max(4,top-box.offsetHeight-4))+'px';
      window.addEventListener('scroll',dismiss,true);
      window.addEventListener('resize',close);
    };
    box.addEventListener('toggle',toggle);
    return ()=>{detach();box.removeEventListener('toggle',toggle);};
  },[]);
  return <>
    <button type="button" ref={trigger} className="icon-button episode-more" aria-label={t('episodes.actions', {name})} {...{popovertarget:id}}>
      <svg width="18" height="18" viewBox="0 0 18 18" fill="currentColor" aria-hidden="true">
        {[3,9,15].map(x=><circle key={x} cx={x} cy="9" r="1.5"/>)}
      </svg>
    </button>
    <div id={id} ref={menu} className="episode-actions" {...{popover:'auto'}}
      onClick={e=>{if((e.target as Element).closest('button'))menu.current?.hidePopover();}}>
      {children}
    </div>
  </>;
}

export function EpisodeList({output,rows,count,canDelete,onDelete,action,children,scrollRef}:{
  scrollRef:Ref<HTMLDivElement>; count?:number; action?:ReactNode; children?:ReactNode;
  output:string; rows:Episode[]; canDelete:boolean; onDelete:(row:Episode)=>void;
}){
  const {t}=useTranslation();
  const [results,setResults]=useState<Record<string,Report|string>>({});
  const [scan,setScan]=useState<{key:string;step:number;total:number}>();
  const controller=useRef<AbortController>();
  useEffect(()=>()=>controller.current?.abort(),[]);

  async function verify(queue:Episode[]){
    const abort=new AbortController();
    controller.current=abort;
    for(const [i,row] of queue.entries()){
      if(abort.signal.aborted)return;
      const {name,start_id}=row;
      const key=identity(row);
      setScan({key,step:i+1,total:queue.length});
      try{
        const response=await fetch('/api/episodes/verify',{method:'POST',signal:abort.signal,
          headers:{'Content-Type':'application/json'},body:JSON.stringify({output,name,start_id})});
        const result=await response.json();
        if(!response.ok)throw new Error(result.detail?.replace(/^task preparation failed: /,'')||t('episodes.readError'));
        if(result.name!==name||result.start_id!==start_id)throw new Error(t('episodes.changed'));
        setResults(current=>({...current,[key]:result}));
      }catch(error){
        if(abort.signal.aborted)return;
        setResults(current=>({...current,[key]:error instanceof Error?error.message:t('episodes.failed')}));
      }
    }
    setScan(undefined);
  }

  const queue=rows.filter(readable);
  return <>
    <header className="history-head">
      <h2><Icon name="layers"/>{t('episodes.heading')}{count!=null&&<span>{count}{t('episodes.count')}</span>}</h2>
      <PanelHelp label={t('episodes.help')}>
        {output&&<code>{output}</code>}
        <p>{t('episodes.hint')}</p>
      </PanelHelp>
      <div className="library-tools">
        {!!rows.length&&<button className="button secondary small" disabled={!!scan||!queue.length}
          onClick={()=>void verify(queue)}>{t('episodes.all')}</button>}
        {action}
      </div>
    </header>
    {scan&&<div className="episode-checks" role="status">{t('episodes.progress')}{scan.step} / {scan.total}</div>}
    <div ref={scrollRef} className="episode-list" tabIndex={0} role="region" aria-label={t('episodes.list')}>
    {children}
    {rows.slice().reverse().map(row=>{
      const key=identity(row),checking=scan?.key===key;
      const result=checking?undefined:results[key];
      const report=typeof result==='object'?result:undefined;
      const error=typeof result==='string'?result:row.error;
      const failed=error||row.start_id==='0'||row.invalid||report?.passed===false;
      const label=checking?t('episodes.verifying'):row.start_id==='0'?t('episodes.missing'):error?t('episodes.invalid'):row.invalid?t('episodes.error'):
        !report?t('episodes.saved'):report.passed?t('episodes.passed'):report.missing_required.length?
          t('episodes.requiredCount', {length:report.missing_required.length}):t('episodes.mismatch');
      return <article className="episode-row" key={key}>
        <details>
          <summary>
            <span className="episode-number" title={row.name}><Icon name="chevron" size={13}/>{row.name.replace(/^episode_0*(?=\d{3,}$)/,'')}</span>
            <span className="episode-time">{row.duration_s>0?row.duration_s.toFixed(1)+t('episodes.seconds'):'—'}</span>
            <span className={failed?'result bad':report?'result good':'result'}>
              {failed?<Icon name="warning" size={14}/>:report&&<Icon name="check" size={14}/>}{label}
            </span>
          </summary>
          {!!report?.missing_optional.length&&<small>{t('episodes.missingPrefix')}{report.missing_optional.length}{t('episodes.optionalCount')}</small>}
          <code>{output}/episodes/{row.name}</code>
          {!readable(row)&&<p>{t('episodes.noId')}</p>}
          {error&&<p className="warning-text">{uiMessage(error)}</p>}
          {report&&<Signals report={report}/>}
        </details>
        <EpisodeActions name={row.name}>
          <button aria-label={t('episodes.verifyNamed', {name:row.name})} disabled={!!scan||!readable(row)}
            onClick={()=>void verify([row])}><Icon name="signal" size={15}/>{result?t('episodes.recheck'):t('episodes.verify')}</button>
          <button className="delete-episode" aria-label={t('episodes.deleteNamed', {name:row.name})} disabled={!canDelete||!!scan||!readable(row)}
            onClick={()=>onDelete(row)}><Icon name="trash" size={15}/>{t('episodes.delete')}</button>
        </EpisodeActions>
      </article>;
    })}
    </div>
  </>;
}
