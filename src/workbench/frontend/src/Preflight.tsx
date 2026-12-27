import {message as uiMessage} from './i18n/backend';
import {useTranslation} from 'react-i18next';
import {useEffect, useRef, useState} from 'react';

type Selection = {
  target:string; assembly:string; scene:string; wbc_config:string; reference_mode:string;
  input_source:string; retarget_config:string; planner_config:string; vla_config?:string; recorder_preset?:string;
};
type Report = Selection & {
  scope?:string; assembly_label?:string; ready:boolean; robot:string; asset:string; reference_policy?:string;
  realtime?:'available'|'failed'|'unchecked'|'not_required';
  policies:{name:string;type:string;policy_config:string}[];
  issues:{code:string;message:string;fix:string;path:string}[];
};

export function usePreflight(selection:Selection) {
  const {t}=useTranslation();
  const key=JSON.stringify(selection);
  const [report,setReport]=useState<Report|null>(null);
  const [checking,setChecking]=useState(false);
  const [failure,setFailure]=useState('');
  const current=useRef(key);
  useEffect(()=>{
    current.current=key;
    setReport(null);
    setFailure('');
  },[key]);

  async function check(options:{height?:number|null}) {
    setChecking(true);
    setFailure('');
    setReport(null);
    try {
      const response=await fetch('/api/preflight',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(options),signal:AbortSignal.timeout(70000)});
      const result=await response.json();
      if(!response.ok)throw new Error(result.detail||t('checks.failed'));
      if(current.current!==key||Object.entries(selection).some(([field,value])=>result[field]!==value))
        throw new Error(t('checks.changed'));
      setReport(result);
      return result.ready===true;
    } catch(error) {
      setFailure(error instanceof Error?error.message:t('checks.retry'));
      return false;
    } finally {setChecking(false);}
  }

  return {check,checking,report,failure};
}

export function PreflightResult({report,failure}:Pick<ReturnType<typeof usePreflight>,'report'|'failure'>) {
  const {t}=useTranslation();
  const panel=useRef<HTMLDivElement>(null);
  useEffect(()=>{
    if(failure||(report&&!report.ready))panel.current?.scrollIntoView({block:'nearest'});
  },[failure,report]);
  if(failure)return <div ref={panel} className="banner error" role="alert">{uiMessage(failure)}</div>;
  if(!report||report.ready)return null;
  return <div ref={panel} className="preflight warning" aria-label={t('checks.result')} role="alert">
    <strong>{t('checks.issues')}{report.issues.length}{t('checks.items')}</strong>
    <ul>{report.issues.map((item,i)=><li key={i}>
      <strong>{uiMessage(item.message)}</strong> · {uiMessage(item.fix)}<br/><code>{item.path}</code>
    </li>)}</ul>
    <details><summary>{t('checks.json')}</summary><pre>{JSON.stringify(report,null,2)}</pre></details>
  </div>;
}
