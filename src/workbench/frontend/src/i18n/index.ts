/// <reference types="vite/client" />
import i18n from 'i18next';
import {initReactI18next} from 'react-i18next';

export const languages = {'zh-CN':'简体中文', en:'English'} as const;
export type Language = keyof typeof languages;
const preference = 'sim2real.language';
const files = import.meta.glob<Record<string,string>>('./*/*.json', {eager:true, import:'default'});

function catalog(language:Language) {
  const entries = Object.entries(files).filter(([path])=>path.startsWith('./'+language+'/'));
  return {translation:Object.fromEntries(entries.map(([path,strings])=>[path.split('/')[2].slice(0,-5),strings]))};
}

function preferredLanguage():Language {
  try {
    const saved=localStorage.getItem(preference);
    if(saved && Object.hasOwn(languages,saved))return saved as Language;
  } catch { /* Storage is optional in private browsing. */ }
  for(const locale of navigator.languages?.length?navigator.languages:[navigator.language]){
    const code=locale.toLowerCase().split('-')[0];
    if(code==='zh')return 'zh-CN';
    if(code==='en')return 'en';
  }
  return 'zh-CN';
}

function applyLanguage(language:Language){
  try { localStorage.setItem(preference,language); } catch { /* Keep the in-memory choice. */ }
  void i18n.changeLanguage(language);
}

// Serialize writes so a slow request cannot undo a later selection.
let writes=Promise.resolve();
let selection=0;
export function selectLanguage(language:Language){
  ++selection;
  applyLanguage(language);
  writes=writes.then(async()=>{
    try {
      await fetch('/api/language',{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify({language}),keepalive:true,signal:AbortSignal.timeout(3000)});
    } catch { /* The local interface remains usable while disconnected. */ }
  });
}

async function loadLanguage(){
  try {
    const response=await fetch('/api/language',{cache:'no-store'});
    if(!response.ok)return;
    const {language}=await response.json();
    if(selection)return;
    if(language===null)selectLanguage(preferredLanguage());
    else if(typeof language==='string' && Object.hasOwn(languages,language))applyLanguage(language as Language);
  } catch { /* An offline or preview Workbench uses the browser preference. */ }
}

i18n.on('languageChanged',language=>{document.documentElement.lang=language;});
void i18n.use(initReactI18next).init({
  resources:{'zh-CN':catalog('zh-CN'), en:catalog('en')},
  lng:preferredLanguage(), fallbackLng:'zh-CN', load:'currentOnly',
  initAsync:false, interpolation:{escapeValue:false},
});
void loadLanguage();
window.addEventListener('storage',event=>{
  if(event.key===preference||event.key===null)void i18n.changeLanguage(preferredLanguage());
});
