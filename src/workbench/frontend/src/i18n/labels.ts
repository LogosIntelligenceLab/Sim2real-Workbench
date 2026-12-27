// Match only known source messages. Values captured from a viewer or API stay
// verbatim, including topic names, file paths and user-entered instructions.
type Labels=Record<string,string>;
const placeholder=/\{\{(\w+)\}\}/g;
function escape(text:string){return text.replace(/[.*+?^$()|[\]\\]/g,'\\$&');}

export function labelTranslator(source:Labels, target:Labels){
  const literals=new Map<string,string>();
  const patterns:{match:RegExp; replacement:string}[]=[];
  for(const [key,text] of Object.entries(source)){
    const replacement=target[key];
    if(!replacement||replacement===text)continue;
    if(!text.includes('{{')){
      literals.set(text,replacement);
      continue;
    }
    const pattern=text.split(placeholder).map((part,i)=>i%2?'(?<'+part+'>.+?)':escape(part)).join('');
    patterns.push({match:new RegExp('^'+pattern+'$'),replacement});
  }
  return (value:string)=>{
    const translated=literals.get(value);
    if(translated)return translated;
    for(const {match,replacement} of patterns){
      const groups=match.exec(value)?.groups;
      if(groups)return replacement.replace(placeholder,(_,name)=>groups[name]);
    }
    return value;
  };
}
