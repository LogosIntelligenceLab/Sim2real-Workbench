import {validRetargetHeight,type HeightMode} from './retargetHeight';
import {message as uiMessage} from './i18n/backend';
import {useTranslation} from 'react-i18next';
import {t} from 'i18next';
import {useEffect,useRef,useState} from 'react';
import {DirectoryField,destinationPath,newDirectory} from './DirectoryPicker';
import {Icon} from './icons';

export type SessionSettings={root:string;session:string;count:number;resume:boolean;height:string;instruction:string};
export type SessionIntent='settings'|'collector'|'workflow';
export async function validateSessionDirectory({root,session,resume,count}:SessionSettings){
  const query=new URLSearchParams({collections_dir:root,session,resume:String(resume)});
  const response=await fetch(`/api/collection/validate?${query}`,{cache:'no-store',signal:AbortSignal.timeout(10000)});
  const result=await response.json();
  if(!response.ok)throw new Error(typeof result.detail==='string'?result.detail:t('session.validation'));
  if(resume&&result.saved_count>=count)throw new Error(t('session.increase', {saved_count:result.saved_count}));
}

export function SessionDialog({initial,intent,initialError='',heightMode,collectorActive,retargetActive,activeHeight,disabled:unavailable,onClose,onSave}:{
  initial:SessionSettings;intent:SessionIntent;initialError?:string;heightMode:HeightMode;collectorActive:boolean;retargetActive:boolean;activeHeight?:string;disabled:boolean;
  onClose:()=>void;onSave:(settings:SessionSettings)=>void;
}) {
  const {t}=useTranslation();
  const dialog=useRef<HTMLDialogElement>(null);
  const mounted=useRef(true);
  const submitting=useRef(false);
  const [validating,setValidating]=useState(false);
  const [error,setError]=useState(initialError);
  const disabled=unavailable||validating;
  const [resume,setResume]=useState(initial.resume);
  const [destination,setDestination]=useState({parent:initial.root,name:initial.session});
  const [task,setTask]=useState(initial.instruction?initial.session.replace(/_[0-9]{8}$/,''):'');
  const [date]=useState(()=>initial.instruction&&/_[0-9]{8}$/.test(initial.session)?initial.session.slice(-8):new Date().toLocaleDateString('sv-SE',{timeZone:'Asia/Shanghai'}).replaceAll('-',''));
  const [instruction,setInstruction]=useState(initial.instruction);
  const isNew=!resume&&!collectorActive;
  const datasetName=task?task+'_'+date:'';
  const [count,setCount]=useState(String(initial.count));
  const [height,setHeight]=useState(initial.height);
  useEffect(()=>{mounted.current=true;dialog.current?.showModal();return()=>{mounted.current=false;};},[]);
  const path=destinationPath(isNew?{...destination,name:datasetName}:destination);
  const validHeight=validRetargetHeight(heightMode,height);
  const validCount=Number.isInteger(Number(count))&&Number(count)>=1&&Number(count)<=10000;
  const validPath=isNew?!!destination.parent&&/^[A-Za-z0-9][A-Za-z0-9_-]{0,86}$/.test(task)&&!!instruction.trim()&&!instruction.includes('\0'):!!destination.name;
  async function submit(){
    if(disabled||submitting.current||!validHeight||!validCount||!validPath)return;
    const value={root:path.slice(0,path.lastIndexOf('/'))||'/',session:path.split('/').at(-1)!,count:Number(count),resume,height,instruction:isNew?instruction.trim():''};
    submitting.current=true;setValidating(true);setError('');
    try {
      if(!collectorActive)await validateSessionDirectory(value);
      if(mounted.current)onSave(value);
    } catch(reason){if(mounted.current)setError(reason instanceof Error?reason.message:t('workbench.validationFailed'));}
    finally {submitting.current=false;if(mounted.current)setValidating(false);}
  }
  return <dialog ref={dialog} className="session-dialog path-dialog" aria-labelledby="session-title" onCancel={onClose} onClose={onClose}>
    <form onSubmit={event=>{event.preventDefault();void submit();}}>
      <header><div className="dialog-icon"><Icon name="folder" size={24}/></div><button className="icon-button" type="button" aria-label={t('session.close')} onClick={onClose}><Icon name="close"/></button></header>
      <h2 id="session-title">{intent==='workflow'?t('session.workflow'):intent==='collector'?t('session.collector'):t('session.settings')}</h2>
      <p className="muted">{collectorActive?t('session.running'):resume?t('session.resumeHint'):t('session.newHint')}</p>
      <label className="checkbox-label"><input type="checkbox" checked={resume} disabled={collectorActive||disabled} onChange={e=>{if(e.target.checked&&datasetName)setDestination({...destination,name:datasetName});setResume(e.target.checked);}}/>{t('session.resume')}</label>
      {resume||collectorActive?<DirectoryField label={t('session.folder')} value={path} browseFrom={destination.parent} resumeOnly={resume&&!collectorActive} disabled={collectorActive||disabled} onChange={d=>setDestination({...newDirectory(d.path),parent:d.parent||'/'})}/>:<>
        <DirectoryField label={t('session.parent')} value={destination.parent} disabled={disabled} onChange={d=>setDestination({...destination,parent:d.path})}/>
        <label>{t('common.task')}<input required maxLength={87} placeholder={t('common.taskExample')} value={task} disabled={disabled} onChange={e=>setTask(e.target.value)}/></label>
        <p className="form-note">{t('session.rule')}</p>
        <label>{t('common.instruction')}<textarea required rows={3} maxLength={2000} value={instruction} disabled={disabled} onChange={e=>setInstruction(e.target.value)}/></label>
        <p className="destination-preview">{t('conversion.saveTo')}<code>{datasetName?path:destinationPath({...destination,name:t('session.namePrefix')+date})}</code></p>
      </>}
      {resume&&<p className="muted">{t('session.countHint')}</p>}
      <label>{t('session.count')}<input required type="number" min={1} max={10000} step={1} value={count} disabled={collectorActive||disabled} onChange={e=>setCount(e.target.value)}/></label>
      {heightMode!=='none'&&<><label>{t('session.height')}<input required={heightMode==='required'} placeholder={t(heightMode==='required'?'reference.required':'reference.automatic')} type="number" min={1} max={2.4} step={.01} value={height} disabled={disabled} aria-invalid={!validHeight} aria-describedby="height-help" onChange={e=>setHeight(e.target.value)}/></label>
      <p id="height-help" className="muted">{retargetActive&&(activeHeight||heightMode==='optional')?t('session.activeHeight', {value:activeHeight?t('session.meters', {activeHeight}):t('session.auto')}):t(heightMode==='required'?'workbench.heightRequired':'session.autoHint')}</p>
      {!validHeight&&height.trim()&&<p className="form-note">{t('session.heightRange')}</p>}</>}
      {error&&<p className="banner error" role="alert">{uiMessage(error)}</p>}
      <footer><button type="button" className="button secondary" onClick={onClose}>{t('common.cancel')}</button><button type="submit" className="button primary" disabled={disabled||!validPath||!validCount||!validHeight||collectorActive&&intent==='collector'}>{intent==='workflow'?t('session.confirm'):intent==='collector'?t('session.validate'):t('session.save')}</button></footer>
    </form>
  </dialog>;
}
