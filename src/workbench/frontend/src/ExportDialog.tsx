import {useEffect,useRef,useState} from 'react';
import {useTranslation} from 'react-i18next';
import {message as uiMessage} from './i18n/backend';
import {DirectoryBrowser,DirectoryField,type ExportTask} from './DirectoryPicker';
import {Icon} from './icons';
import {ExportResult,type Module} from './Modules';
import './conversion.css';

type Episode = {name:string;duration_s?:number};
type Recording = {output:string;phase?:string;interrupted?:boolean;export_task?:ExportTask;episodes:Episode[]};
type Catalog = {default:string;profiles:Record<string,Record<string,string>>};
export type ExportRequest = ExportTask & {
  raw_root:string;output_dir:string;profile:string;episodes:string[];prompt?:string;
};
type Props = {
  initial:string;browseFrom:string;root?:string;sessions?:string[];destination?:string;
  job?:Module;disabled:boolean;error:string;onClose:()=>void;onStop:()=>void;
  onStart:(request:ExportRequest)=>Promise<boolean>;
};

async function get<T>(url:string,signal:AbortSignal):Promise<T>{
  const response=await fetch(url,{signal,cache:'no-store'});
  const data=await response.json();
  if(!response.ok)throw new Error(data.detail||'');
  return data;
}

function EpisodeSelection({rows,selected,setSelected}:{
  rows:Episode[];selected:Set<string>;setSelected:(next:Set<string>)=>void;
}){
  const {t}=useTranslation();
  const all=selected.size===rows.length;
  return <div className="conversion-episodes">
    <label className="conversion-all">
      <input type="checkbox" checked={all} ref={el=>{if(el)el.indeterminate=!all&&!!selected.size;}}
        onChange={()=>setSelected(new Set(all?[]:rows.map(row=>row.name)))}/>
      {t('conversion.all')} <span>{t('conversion.count',{count:selected.size,total:rows.length})}</span>
    </label>
    <div className="conversion-rows">
      {rows.map(row=><label key={row.name}>
        <input type="checkbox" checked={selected.has(row.name)} onChange={event=>{
          const next=new Set(selected);
          if(event.target.checked)next.add(row.name);else next.delete(row.name);
          setSelected(next);
        }}/>
        <code>{row.name}</code>
        {!!row.duration_s&&row.duration_s>0&&<span>{Math.floor(row.duration_s/60)}:{String(Math.floor(row.duration_s%60)).padStart(2,'0')}</span>}
      </label>)}
    </div>
  </div>;
}

function ExportForm({recording,catalog,output,setOutput,disabled,error,onClose,onStart}:{
  recording:Recording;catalog:Catalog;output:string;setOutput:(dir:string)=>void;
}&Pick<Props,'disabled'|'error'|'onClose'|'onStart'>){
  const {t,i18n}=useTranslation();
  const {output:source,export_task:record,episodes}=recording;
  const [profile,setProfile]=useState(catalog.default);
  const [selected,setSelected]=useState(()=>new Set(episodes.map(row=>row.name)));
  const [prompt,setPrompt]=useState(record?.instruction??'');
  const [name,setName]=useState(record?.dataset_name??source.split('/').pop()??'');
  const instruction=record?.instruction??prompt.trim();
  const override=prompt.trim()&&prompt.trim()!==instruction?prompt.trim():undefined;
  const valid=selected.size>0&&!!output&&!!instruction&&!!catalog.profiles[profile]&&
    /^[A-Za-z0-9][A-Za-z0-9_-]*_[0-9]{8}$/.test(name)&&name.length<=96;
  return <form onSubmit={event=>{
    event.preventDefault();
    if(!valid||disabled)return;
    void onStart({raw_root:source,output_dir:output,dataset_name:name,instruction,profile,
      episodes:episodes.filter(row=>selected.has(row.name)).map(row=>row.name),prompt:override});
  }}>
    <EpisodeSelection rows={episodes} selected={selected} setSelected={setSelected}/>
    <label>{t('conversion.profile')}
      <select value={profile} disabled={disabled} onChange={e=>setProfile(e.target.value)}>
        {Object.entries(catalog.profiles).map(([id,labels])=>
          <option key={id} value={id}>{labels[i18n.language]||labels.en}</option>)}
      </select>
    </label>
    {!record&&<label>{t('conversion.name')}
      <input required value={name} maxLength={96} placeholder="task_YYYYMMDD" onChange={e=>setName(e.target.value)}/>
    </label>}
    <div className="conversion-prompt">
      <label htmlFor="conversion-prompt">{t(record?'conversion.prompt':'conversion.requiredPrompt')}</label>
      {record&&prompt!==instruction&&<button type="button" onClick={()=>setPrompt(instruction)}>{t('conversion.reset')}</button>}
    </div>
    <textarea id="conversion-prompt" rows={2} required={!record} maxLength={2000} value={prompt}
      placeholder={record?.instruction||t('common.example')} disabled={disabled} onChange={e=>setPrompt(e.target.value)}/>
    <DirectoryField label={t('conversion.destination')} value={output} display={output&&output.replace(/\/$/,'')+'/'+name}
      browseFrom={output.slice(0,output.lastIndexOf('/'))||'/'} disabled={disabled} onChange={folder=>setOutput(folder.path)}/>
    {error&&<div className="banner error" role="alert">{uiMessage(error)}</div>}
    <footer>
      <button type="button" className="button secondary" onClick={onClose}>{t('common.cancel')}</button>
      <button className="button primary" disabled={disabled||!valid}>{t('conversion.start')}</button>
    </footer>
  </form>;
}

export function ExportDialog({initial,browseFrom,root,sessions,destination,disabled,error,job,onClose,onStart,onStop}:Props){
  const {t}=useTranslation();
  const dialog=useRef<HTMLDialogElement>(null);
  const [source,setSource]=useState(initial);
  const [output,setOutput]=useState(destination??'');
  const [browse,setBrowse]=useState(false);
  const [catalog,setCatalog]=useState<Catalog>();
  const [recording,setRecording]=useState<Recording>();
  const [loadError,setLoadError]=useState('');
  const [started,setStarted]=useState(!!job?.active);
  useEffect(()=>{if(job?.active)setStarted(true);},[job?.active]);
  const paths=[...new Set([initial,source,...(root?(sessions??[]).map(name=>root.replace(/\/$/,'')+'/'+name):[])].filter(Boolean))];
  useEffect(()=>{dialog.current?.showModal();},[]);
  useEffect(()=>{
    if(!source||started)return;
    const controller=new AbortController();
    const {signal}=controller;
    setLoadError('');setRecording(undefined);
    Promise.all([get<Catalog>('/api/conversion/profiles',signal),
      get<Recording>('/api/collection/history?path='+encodeURIComponent(source),signal)])
      .then(([choices,entry])=>{
        if(signal.aborted)return;
        if(!choices.profiles?.[choices.default]||entry.output!==source||!Array.isArray(entry.episodes))throw new Error('');
        setCatalog(choices);setRecording(entry);
      }).catch(reason=>{if(!signal.aborted)setLoadError(reason.message||t('conversion.readError'));});
    return ()=>controller.abort();
  },[source,started,t]);
  const loaded=recording?.output===source&&catalog;
  const finished=['finished','done','stopped'].includes(recording?.phase??'')||recording?.interrupted===true;
  const active=!!job?.active;
  const showJob=started||active;
  return <dialog ref={dialog} className="conversion-dialog" aria-labelledby="export-title" onCancel={onClose}>
    <header><h2 id="export-title">{t('common.convert')}</h2>
      <button type="button" className="conversion-close" aria-label={t('conversion.close')} onClick={onClose}><Icon name="close" size={18}/></button>
    </header>
    {showJob?<div className="conversion-job">
      {job?.result?.phase?<ExportResult task={job}/>:<p role="status">{t(active?'common.preparing':'modules.interrupted')}</p>}
      {error&&<p role="alert">{uiMessage(error)}</p>}
      <footer>
        {active&&job?.owned&&<button className="button secondary" disabled={disabled} onClick={onStop}>{t('conversion.stop')}</button>}
        {!active&&<button className="button secondary" onClick={()=>setStarted(false)}>{t('conversion.again')}</button>}
        <button className="button primary" onClick={onClose}>{t(active?'conversion.background':'conversion.close')}</button>
      </footer>
    </div>:<>
      <label htmlFor="conversion-source">{t('conversion.session')}</label>
      <div className="conversion-source">
        <select id="conversion-source" disabled={disabled} value={source} title={source} onChange={e=>setSource(e.target.value)}>
          {!source&&<option value="">{t('conversion.choose')}</option>}
          {paths.map(path=><option key={path} value={path} title={path}>{path.split('/').pop()}</option>)}
        </select>
        <button className="button secondary" disabled={disabled} aria-label={t('folders.selectLabel',{label:t('conversion.input')})}
          onClick={()=>setBrowse(true)}><Icon name="folder" size={16}/>{t('conversion.browse')}</button>
      </div>
      {browse&&<DirectoryBrowser initialPath={source||browseFrom} fallbackPath={browseFrom} resumeOnly
        onClose={()=>setBrowse(false)} onSelect={entry=>{setSource(entry.path);setBrowse(false);}}/>}
      {loadError?<p role="alert">{uiMessage(loadError)}</p>:loaded&&recording?
        !finished||!recording.episodes.length?<p className="muted">{t(!finished&&recording.phase?'conversion.unfinished':'conversion.empty')}</p>:
        <ExportForm key={source} recording={recording} catalog={loaded} output={output} setOutput={setOutput}
          disabled={disabled} error={error.replace(/^task preparation failed:\s*(?:\[ERROR\]\s*)?/, '').trim()} onClose={onClose}
          onStart={async request=>{const ok=await onStart(request);if(ok)setStarted(true);return ok;}}/>:
        source&&<p className="muted">{t('conversion.loading')}</p>}
    </>}
  </dialog>;
}
