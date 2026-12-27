import {message as uiMessage} from './i18n/backend';
import {useTranslation} from 'react-i18next';
// Adapted from Robot Policy Deploy Workbench (MIT).
import { useEffect, useRef, useState } from 'react';
import {useViewerLanguage} from './i18n/viewers';
import { Icon } from './icons';
import {StatusBadge} from './StatusBadge';
export type ViewerTask = {id:string;label:string;status:string;active:boolean;instance_id?:string;viewer_proxy_url?:string;message?:string};
function viewerUrl(value: string) {
  try {
    const url = new URL(value, location.origin);
    if (url.origin !== location.origin || !url.pathname.startsWith('/viewers/')) return null;
    url.searchParams.delete('darkMode');
    // Keep embedded connections on the same-origin viewer proxy.
    url.searchParams.delete('websocket');
    return url.href;
  } catch { return null; }
}

export function Viewer({ task, onStart, disabled, starting=false, selector, viewId }: { viewId?:string; starting?:boolean; selector?:React.ReactNode; task?: ViewerTask; onStart?: (id: string) => void; disabled: boolean }) {
  const {t}=useTranslation();
  const [frameKey, setFrameKey] = useState(0);
  const frame = useRef<HTMLIFrameElement>(null);
  const [frameStatus, setFrameStatus] = useState<string | null>('preview.loading');
  const [detail,setDetail]=useState('');
  const url = task?.viewer_proxy_url && task.active ? viewerUrl(task.viewer_proxy_url) : null;
  // Retarget and Planner are modes of one process and share its viewer connection.
  const frameIdentity = task?.instance_id ?? url;
  useViewerLanguage(frame,url,frameIdentity+':'+frameKey);
  useEffect(() => {
    if (!url) return;
    setFrameStatus('preview.loading');
    const started = Date.now();
    const inspect = () => {
      const doc = frame.current?.contentDocument;
      if (!doc?.body) return;
      // Self-contained viewers handle waiting, errors and retries in their own UI.
      if (doc.documentElement.hasAttribute('data-viewer-managed')) {
        setFrameStatus(null);
        return;
      }
      const text = doc.body.innerText;
      try {
        const detail = JSON.parse(text).detail;
        if (typeof detail === 'string') { setDetail(uiMessage(detail));setFrameStatus('preview.connectionError'); return; }
      } catch { /* A normal viewer document is HTML, not an API error. */ }
      const canvas = doc.querySelector('canvas');
      const image = doc.querySelector('img');
      const cameraReady = image && image.naturalWidth > 0 && image.naturalHeight > 0;
      const cameraNotice = doc.querySelector('#notice')?.textContent?.trim();
      const cameraRetry = doc.querySelector<HTMLButtonElement>('#retry');
      if (/DISCONNECTED|已断开连接/.test(text) || canvas && /Connecting\.\.\.|Inactive|正在连接…|未激活/.test(text)) {
        setFrameStatus('preview.disconnected');
      } else if (canvas && canvas.width > 0 && canvas.height > 0) {
        setFrameStatus(null);
      } else if (image && cameraNotice && cameraRetry && !cameraRetry.hidden) {
        setDetail(cameraNotice);setFrameStatus('camera');
      } else if (image && /WAITING|等待图像/.test(text)) {
        setFrameStatus('preview.waiting');
      } else if (cameraReady) {
        setFrameStatus(null);
      } else if (Date.now() - started > 15000) {
        setFrameStatus('preview.timeout');
      }
    };
    const timer = setInterval(inspect, 1000);
    inspect();
    return () => clearInterval(timer);
  }, [url, frameKey, frameIdentity]);
  return <section className="viewer-card">
    <header className="viewer-heading">
      <div>{selector??<><Icon name={task ? task.id==='camera'?'camera':'retarget' : 'robot'} /><span>{task?.label ?? t('preview.workspace')}</span></>}{task && <StatusBadge active={task.active}/>}</div>
      <div className="viewer-tools">
        {url && <><button className="icon-button" aria-label={t('preview.reload', {label:task?.label})} onClick={() => setFrameKey((key) => key + 1)}><Icon name="refresh" size={15} /></button><a className="icon-button" href={'/?viewer='+encodeURIComponent(url)} target="_blank" rel="noreferrer" aria-label={t('preview.open', {label:task?.label})}><Icon name="external" size={15} /></a></>}
      </div>
    </header>
    {url ? <><iframe ref={frame} data-view-id={viewId} key={`${frameIdentity}-${url}-${frameKey}`} src={url} title={t('preview.title', {label:task?.label})} allow="fullscreen" className="viewer-frame" onError={() => setFrameStatus('preview.failed')} />{frameStatus && <div className="viewer-connection" role="status">{frameStatus==='camera'?detail:t(frameStatus,{detail})}</div>}</> :
      <div className="viewer-empty">
        <div className="empty-symbol"><Icon name={task?.id==='camera'?'camera':task?.id==='simulator'?'robot':'human'} size={34}/></div>
        <h3>{task && task.active ? t('preview.unavailable') : t('preview.inactive', {value:task?.label ?? 'Viewer'})}</h3>
        <p>{task?.message || (task && task.active ? t('preview.pending') : onStart ? t('preview.startPreview') : t('preview.startModule'))}</p>
        {task && onStart && !task.active && !['starting','stopping','unavailable'].includes(task.status) && <button className="button secondary" aria-busy={starting} disabled={disabled} onClick={() => onStart(task.id)}><Icon name={starting?'refresh':'play'} size={15} />{t('preview.run')}{task.label}</button>}
        <span className="viewer-caption">{task ? task.id === 'retarget'||task.id === 'planner' ? t('preview.reference') : /robot|state/.test(task.id) ? t('preview.actual') : '' : ''}</span>
      </div>}
  </section>;
}

// The popup shares the same locale preference without starting another Workbench session.
export function ViewerWindow({source}:{source:string}){
  const frame=useRef<HTMLIFrameElement>(null);
  const url=viewerUrl(source);
  useViewerLanguage(frame,url);
  return url?<iframe ref={frame} title="Viewer" src={url} allow="fullscreen" className="standalone-viewer"/>:null;
}
