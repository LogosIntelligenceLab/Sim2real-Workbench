import {useEffect, useId, useRef, useState, type ReactNode} from 'react';
import {Icon, type IconName} from './icons';

// Native popovers escape the scrolling inspector and handle outside clicks,
// Escape and closing the previous popover without a modal backdrop.
export function PanelHelp({label,icon='info',badge,children}:{
  label:string; icon?:IconName; badge?:string; children:ReactNode;
}){
  const id=useId();
  const trigger=useRef<HTMLButtonElement>(null);
  const popup=useRef<HTMLDivElement>(null);
  const pinned=useRef(false);
  const timer=useRef<number>();
  const [open,setOpen]=useState(false);

  function position(){
    const button=trigger.current, box=popup.current;
    if(!button||!box)return;
    const rect=button.getBoundingClientRect();
    const gap=8;
    const left=rect.left+rect.width/2-box.offsetWidth/2;
    box.style.left=Math.max(gap,Math.min(left,window.innerWidth-box.offsetWidth-gap))+'px';
    const top=rect.bottom+gap+box.offsetHeight<=window.innerHeight-gap
      ?rect.bottom+gap:rect.top-box.offsetHeight-gap;
    box.style.top=Math.max(gap,top)+'px';
  }

  useEffect(()=>{
    const box=popup.current!;
    const toggle=()=>{
      const visible=box.matches(':popover-open');
      if(!visible)pinned.current=false;
      setOpen(visible);
    };
    box.addEventListener('toggle',toggle);
    return ()=>{
      window.clearTimeout(timer.current);
      box.removeEventListener('toggle',toggle);
    };
  },[]);
  useEffect(()=>{
    if(!open)return;
    const box=popup.current!;
    const close=(event:Event)=>{
      if(event.target!==box)box.hidePopover();
    };
    const observer=new ResizeObserver(position);
    observer.observe(box);
    window.addEventListener('scroll',close,true);
    window.addEventListener('resize',close);
    return ()=>{
      observer.disconnect();
      window.removeEventListener('scroll',close,true);
      window.removeEventListener('resize',close);
    };
  },[open]);

  function reveal(){
    window.clearTimeout(timer.current);
    if(!popup.current?.matches(':popover-open'))popup.current?.showPopover();
    position();
  }
  function leave(){
    window.clearTimeout(timer.current);
    if(!pinned.current)timer.current=window.setTimeout(()=>popup.current?.hidePopover(),140);
  }
  return <>
    <button ref={trigger} type="button" aria-label={label} aria-expanded={open}
      {...{popovertarget:id}} aria-controls={id} aria-describedby={open?id:undefined}
      className={'panel-help'+(badge?' state-hint':'')}
      onPointerEnter={e=>{if(e.pointerType==='mouse')timer.current=window.setTimeout(reveal,240);}}
      onPointerLeave={leave}
      onFocus={e=>{if(e.currentTarget.matches(':focus-visible'))reveal();}}
      onBlur={()=>{window.clearTimeout(timer.current);popup.current?.hidePopover();}}
      onClick={event=>{
        event.preventDefault();
        if(pinned.current&&popup.current?.matches(':popover-open'))popup.current.hidePopover();
        else {pinned.current=true;reveal();}
      }}>
      <Icon name={icon} size={badge?13:16}/>{badge}
    </button>
    <div ref={popup} id={id} {...{popover:'auto'}} role="tooltip" className="panel-tip"
      onPointerEnter={()=>window.clearTimeout(timer.current)} onPointerLeave={leave}>
      <strong>{label}</strong>{children}
    </div>
  </>;
}
