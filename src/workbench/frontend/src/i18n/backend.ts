import i18n from 'i18next';
import zh from './zh-CN/backend.json';
import en from './en/backend.json';
import workbenchEn from './en/workbench.json';
import workbenchZh from './zh-CN/workbench.json';
import {labelTranslator} from './labels';

// Workflow exceptions can stay visible while the operator changes language.
const sourceZh={...workbenchZh,...zh};
const sourceEn={...workbenchEn,...en};
const english=labelTranslator(sourceZh,sourceEn);
const chinese=labelTranslator(sourceEn,sourceZh);

// New modules provide stable codes. Keep older services and external modules
// readable without changing their wire format or translating arbitrary data.
export function message(text?:string,code?:string):string {
  if(code&&Object.hasOwn(zh,code))return i18n.t('backend.'+code);
  if(!text)return '';
  return i18n.language==='en'?english(text):chinese(text);
}
