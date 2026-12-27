import {useTranslation} from 'react-i18next';
// Adapted from Robot Policy Deploy Workbench (MIT).

export function StatusBadge({active=false}:{active?:boolean}) {
  const {t}=useTranslation();
  return <span className={`badge ${active?'good':'neutral'}`}>
    <span className="status-dot"/>{t(active?'modules.running':'modules.inactive')}
  </span>;
}
