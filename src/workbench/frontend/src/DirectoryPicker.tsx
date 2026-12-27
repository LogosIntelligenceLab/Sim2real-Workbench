import {message as uiMessage} from './i18n/backend';
import {t} from 'i18next';
import {useTranslation} from 'react-i18next';
import { useEffect, useRef, useState } from 'react';
import { createPortal } from 'react-dom';
const operationId = () => `${Date.now()}-${Math.random().toString(36).slice(2)}`;
async function api<T>(path:string, body?:unknown):Promise<T> {
  const response = await fetch(`/api${path}`, {method:body?'POST':'GET', headers:body?{'Content-Type':'application/json'}:undefined, body:body?JSON.stringify(body):undefined, signal:AbortSignal.timeout(10000)});
  const result = await response.json();
  if(!response.ok)throw new Error(typeof result.detail==='string'?result.detail:t('folders.failed'));
  return result;
}
import { Icon } from './icons';
export type ExportTask = {dataset_name:string;instruction:string};
export type DirectoryListing = {export_task?:ExportTask|null;path:string;parent:string|null;project:string;home:string;writable:boolean;empty:boolean;is_collection?:boolean;sessions?:string[];dirs:{name:string;path:string}[]};

export interface NewDirectory {
  parent: string;
  name: string;
  request_id: string;
}

export function newDirectory(previous = ''): NewDirectory {
  return { parent: previous.slice(0, previous.lastIndexOf('/')), name: previous.split('/').at(-1) ?? '', request_id: operationId() };
}

export function destinationPath(destination: Pick<NewDirectory, 'parent'|'name'>) {
  return `${destination.parent.replace(/\/$/, '')}/${destination.name.trim()}`;
}

export function validDestination(destination: Pick<NewDirectory,'parent'|'name'>) {
  const name = destination.name.trim();
  return !!destination.parent && !!name && !['.', '..'].includes(name) && name.length <= 96 && /^[A-Za-z0-9][A-Za-z0-9_.-]*$/.test(name);
}

export function DirectoryBrowser({ initialPath, fallbackPath, resumeOnly=false, onClose, onSelect }: {
  resumeOnly?: boolean;
  initialPath?: string;
  fallbackPath?: string;
  onClose: () => void;
  onSelect: (directory: DirectoryListing) => void;
}) {
  const {t}=useTranslation();
  const dialog = useRef<HTMLDialogElement>(null);
  const mounted = useRef(true);
  const [directory, setDirectory] = useState<DirectoryListing | null>(null);
  const [selected, setSelected] = useState<DirectoryListing | null>(null);
  const list = useRef<HTMLDivElement>(null);
  const target = selected ?? directory;
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [creating, setCreating] = useState(false);
  const [name, setName] = useState('');

  async function load(path?: string, fallback?: string): Promise<void> {
    setLoading(true);
    setError(null);
    setCreating(false);
    setSelected(null);
    setName('');
    try {
      const result = await api<DirectoryListing>(`/directories${path ? `?path=${encodeURIComponent(path)}` : ''}`);
      if (mounted.current) setDirectory(result);
    } catch (reason) {
      if (mounted.current && fallback && fallback !== path) return await load(fallback);
      if (mounted.current) setError(reason instanceof Error ? reason.message : t('folders.readError'));
    } finally { if (mounted.current) setLoading(false); }
  }
  useEffect(() => {
    mounted.current = true;
    dialog.current?.showModal();
    void load(initialPath, fallbackPath);
    return () => { mounted.current = false; };
  }, []);

  async function pick(path: string) {
    setError(null);
    setSelected(null);
    if (path === selected?.path) return;
    setLoading(true);
    try {
      const entry = await api<DirectoryListing>(`/directories?path=${encodeURIComponent(path)}`);
      if (mounted.current) setSelected(entry);
    } catch (reason) {
      if (mounted.current) setError(reason instanceof Error ? reason.message : t('folders.readError'));
    } finally { if (mounted.current) setLoading(false); }
  }

  const newName = name.trim();
  const duplicate = directory?.dirs.some(entry => entry.name === newName);
  const validName = directory && validDestination({parent:directory.path, name:newName});
  async function createFolder() {
    if (!directory || !validName || duplicate || loading) return;
    setLoading(true);
    setError(null);
    try {
      const result = await api<DirectoryListing>('/directories', {
        request_id: operationId(), parent: directory.path, name: newName
      });
      if (!mounted.current) return;
      // The POST returns the new child. Keep browsing its parent until the user opens a folder.
      setDirectory({...directory, empty:false, dirs:[
        {name:newName, path:result.path}, ...directory.dirs.filter(item => item.path !== result.path)
      ]});
      setSelected(result);
      setCreating(false);
      setName('');
      if (list.current) list.current.scrollTop = 0;
    } catch (reason) {
      if (mounted.current) setError(reason instanceof Error ? reason.message : t('folders.createError'));
    } finally { if (mounted.current) setLoading(false); }
  }

  return createPortal(<dialog ref={dialog} className="session-dialog directory-dialog" aria-labelledby="directory-title" onCancel={(event) => { event.stopPropagation(); onClose(); }} onClose={(event) => { event.stopPropagation(); onClose(); }}>
    <header><div><h2 id="directory-title">{t('folders.choose')}</h2><p className="muted">{resumeOnly?t('folders.resume'):t('folders.browse')}</p></div><button type="button" className="icon-button" aria-label={t('folders.close')} onClick={onClose}><Icon name="close" /></button></header>
    <div className="directory-shortcuts"><button type="button" className="button secondary small" disabled={loading} onClick={() => void load(directory?.project)}>{t('folders.project')}</button><button type="button" className="button secondary small" disabled={loading || !directory?.home} onClick={() => void load(directory?.home)}>{t('folders.home')}</button><button type="button" className="button secondary small" disabled={loading || !directory?.parent} onClick={() => void load(directory?.parent ?? undefined)}>{t('folders.parent')}</button></div>
    <div className="directory-location"><Icon name="folder" size={19} /><code aria-label={t('folders.current')}>{directory?.path ?? t('folders.loading')}</code>{directory && !directory.writable && <span>{t('folders.readonly')}</span>}</div>
    {error && <div className="banner error" role="alert">{uiMessage(error)}</div>}
    <div ref={list} className="directory-list" aria-label={t('folders.list')} aria-busy={loading}>
      {!directory && loading ? <p role="status" className="muted">{t('folders.reading')}</p> :
        directory?.dirs.length ? directory.dirs.map(entry => {
          const chosen = selected?.path === entry.path;
          const open = () => void load(entry.path);
          const content = <>
            <Icon name={chosen?'check':'folder'} size={19}/>
            <span>{entry.name}{resumeOnly&&directory.sessions?.includes(entry.name)&&<small className="muted">{t('folders.existing')}</small>}</span>
          </>;
          const openLabel = t('folders.open',{name:entry.name});
          if (resumeOnly) return <button key={entry.path} type="button" className="directory-entry"
            aria-label={openLabel} disabled={loading} onClick={open}>{content}<Icon name="chevron" size={15}/></button>;
          return <div className="directory-row" key={entry.path}>
            <button type="button" className="directory-entry" aria-pressed={chosen} disabled={loading||creating}
              onClick={()=>void pick(entry.path)} onDoubleClick={open}>{content}</button>
            <button type="button" className="directory-open" aria-label={openLabel} title={openLabel}
              disabled={loading||creating} onClick={open}><Icon name="chevron" size={16}/></button>
          </div>;
        }) : directory&&<p className="muted">{t(resumeOnly?'folders.noChildren':'folders.useCurrent')}</p>}
    </div>
    {resumeOnly&&directory&&<p className="directory-note">{t(directory.is_collection?'folders.recording':'folders.openSession')}</p>}
    {selected&&<p className="directory-note" role="status">{t('folders.selected')} <strong>{selected.path.split('/').pop()}</strong>
      {!selected.writable&&' · '+t('folders.readonly')}</p>}
    {creating&&<>
      <form className="directory-create" onSubmit={event=>{event.preventDefault();event.stopPropagation();void createFolder();}}>
        <label>{t('folders.newName')}<input autoFocus required maxLength={96} value={name}
          onChange={event=>{setName(event.target.value);setError(null);}} disabled={loading}/></label>
        <button type="button" className="button secondary small" disabled={loading}
          onClick={()=>{setCreating(false);setName('');setError(null);}}>{t('folders.cancel')}</button>
        <button type="submit" className="button primary small" disabled={loading||!validName||duplicate}>{t('folders.create')}</button>
      </form>
      {newName&&(!validName||duplicate)&&<p role="alert" className="directory-note">{t(duplicate?'folders.duplicate':'folders.rule')}</p>}
    </>}
    <footer>
      {!resumeOnly&&!creating&&<button type="button" className="button secondary" disabled={loading||!directory?.writable}
        onClick={()=>{setCreating(true);setSelected(null);setError(null);}}>{t('folders.new')}</button>}
      <div>
        <button type="button" className="button secondary" onClick={onClose}>{t('common.cancel')}</button>
        <button type="button" className="button primary" disabled={creating||loading||!target||!!error||
          (resumeOnly?!target.is_collection:!target.writable)} onClick={()=>{if(target)onSelect(target);}}>{t('folders.select')}</button>
      </div>
    </footer>
  </dialog>, document.body);
}

export function DirectoryField({ label, value, display, browseFrom, resumeOnly=false, onChange, disabled }: {
  browseFrom?: string;
  resumeOnly?: boolean;
  label: string;
  value: string;
  display?: string;
  onChange: (directory: DirectoryListing) => void;
  disabled: boolean;
}) {
  const {t}=useTranslation();
  const [open, setOpen] = useState(false);
  return <div className="directory-field"><span className="directory-field-label">{label}</span><div><Icon name="folder" size={18} /><code title={display}>{display?<bdi dir="ltr">{display}</bdi>:value||t('folders.none')}</code><button type="button" className="button secondary small" aria-label={t('folders.selectLabel', {label})} disabled={disabled} onClick={() => setOpen(true)}>{value ? t('folders.change') : t('folders.chooseFolder')}</button></div>{open && <DirectoryBrowser initialPath={value || browseFrom || undefined} fallbackPath={browseFrom} resumeOnly={resumeOnly} onClose={() => setOpen(false)} onSelect={(directory) => { onChange(directory); setOpen(false); }} />}</div>;
}

export function NewDirectoryField({ label, value, onChange, disabled }: {
  label: string;
  value: NewDirectory;
  onChange: (value: NewDirectory) => void;
  disabled: boolean;
}) {
  const {t}=useTranslation();
  return <div className="new-directory-field">
    <DirectoryField label={t('folders.parentLabel', {label})} value={value.parent} disabled={disabled} onChange={(directory) => onChange({ ...value, parent: directory.path, request_id: operationId() })} />
    <label>{label}{t('folders.name')}<input required maxLength={96} value={value.name} disabled={disabled} placeholder={t('folders.enter')} onChange={(event) => onChange({ ...value, name: event.target.value, request_id: operationId() })} /></label>
    {value.name && !validDestination(value) && value.parent && <p className="form-note">{t('folders.rule')}</p>}
    <p className="destination-preview">{validDestination(value) ? <>{t('folders.willCreate')}<code>{destinationPath(value)}</code></> : t('folders.autoCreate')}</p>
  </div>;
}
