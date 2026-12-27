import {useTranslation} from 'react-i18next';

type Profile = {
  label?:string;
  label_en?:string;
  description?:string;
  description_en?:string;
  url?:string;
};
export type Profiles = Record<string,Profile>;
export type Catalog = Partial<Record<'policies'|'retarget'|'planner'|'inference',Profiles>>;

export function useProfileDisplay(){
  const {i18n}=useTranslation();
  const english=i18n.language==='en';
  function label(profiles:Profiles,name:string){
    const item=profiles[name];
    return (english&&item?.label_en)||item?.label||name;
  }
  function title(profiles:Profiles,name:string){
    const item=profiles[name];
    const description=(english&&item?.description_en)||item?.description;
    return description?name+' · '+description:name;
  }
  return {label,title};
}

export function ProfileOptions({profiles,names}:{profiles:Profiles;names:string[]}){
  const {label,title}=useProfileDisplay();
  const labels=names.map(name=>label(profiles,name));
  return <>{names.map((name,index)=>{
    const text=labels[index];
    const duplicate=labels.indexOf(text)!==labels.lastIndexOf(text);
    return <option key={name} value={name} title={title(profiles,name)}>
      {duplicate?text+' · '+name:text}
    </option>;
  })}</>;
}
