export type HeightMode = 'none' | 'optional' | 'required';

export function validRetargetHeight(mode:HeightMode, value:string) {
  if(mode==='none')return true;
  if(!value.trim())return mode==='optional';
  const metres=Number(value);
  return Number.isFinite(metres)&&metres>=1&&metres<=2.4;
}

export function heightOptions(mode:HeightMode, value:string) {
  return mode==='none'?{}:{height:value.trim()?Number(value):null};
}
