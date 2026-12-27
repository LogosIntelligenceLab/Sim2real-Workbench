import {useEffect,type RefObject} from 'react';
import {useTranslation} from 'react-i18next';
import {labelTranslator} from './labels';
import zh from './zh-CN/viewers.json';
import en from './en/viewers.json';

const english=labelTranslator(zh,en);
const chinese=labelTranslator(en,zh);
const attributes=['aria-label','placeholder','alt','title'];
const protectedContent='script,style,code,pre,textarea,[contenteditable],canvas,option:not([value])';

// Legacy viewers and Viser update their own controls after load. Work on
// individual text nodes only, never replace an element or reset its input.
function bindDocument(doc:Document,language:string) {
  const translate=language==='en'?english:chinese;
  doc.documentElement.lang=language;
  if(doc.documentElement.hasAttribute('data-viewer-managed'))return;
  function update(node:Node){
    if(node.nodeType===Node.TEXT_NODE){
      const text=node.nodeValue?.trim();
      if(!text||node.parentElement?.closest(protectedContent))return;
      const result=translate(text);
      if(result!==text)node.nodeValue=node.nodeValue!.replace(text,()=>result);
    }else if(node.nodeType===Node.ELEMENT_NODE){
      const element=node as Element;
      for(const attribute of attributes){
        const value=element.getAttribute(attribute);
        if(!value)continue;
        const result=translate(value);
        if(result!==value)element.setAttribute(attribute,result);
      }
    }
  }
  function scan(root:Node){
    update(root);
    const walker=doc.createTreeWalker(root,NodeFilter.SHOW_ELEMENT|NodeFilter.SHOW_TEXT);
    while(walker.nextNode())update(walker.currentNode);
  }
  scan(doc.documentElement);
  const observer=new MutationObserver(changes=>{
    for(const change of changes){
      if(change.type==='childList')change.addedNodes.forEach(scan);
      else update(change.target);
    }
  });
  observer.observe(doc.documentElement,{childList:true,subtree:true,characterData:true,attributeFilter:attributes});
  return ()=>observer.disconnect();
}

export function useViewerLanguage(ref:RefObject<HTMLIFrameElement>,src:string|null|undefined,identity?:string){
  const {i18n}=useTranslation();
  useEffect(()=>{
    const frame=ref.current;
    if(!src||!frame)return;
    let cleanup:(()=>void)|undefined;
    // A live MJPEG stream can postpone the iframe load event indefinitely.
    const attach=()=>{
      const doc=frame.contentDocument;
      if(!doc?.body||doc.URL==='about:blank')return;
      clearInterval(timer);
      cleanup?.();
      cleanup=bindDocument(doc,i18n.language);
    };
    const timer=setInterval(attach,250);
    frame.addEventListener('load',attach);
    attach();
    return ()=>{clearInterval(timer);frame.removeEventListener('load',attach);cleanup?.();};
  },[src,identity,i18n.language,ref]);
}
