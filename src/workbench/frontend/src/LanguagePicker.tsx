import {useTranslation} from 'react-i18next';
import {Icon} from './icons';
import {languages,selectLanguage,type Language} from './i18n';

export function LanguagePicker(){
  const {t,i18n}=useTranslation();
  return <label className="language-picker icon-button" title={t('common.language')}>
    <Icon name="globe" size={17}/>
    <span aria-hidden="true">{t('common.languageName')}</span>
    <Icon name="chevron" size={13} style={{transform:'rotate(90deg)'}}/>
    <select aria-label={t('common.language')} value={i18n.language}
      onChange={event=>selectLanguage(event.currentTarget.value as Language)}>
      {Object.entries(languages).map(([code,label])=>
        <option key={code} lang={code} value={code}>{label}</option>)}
    </select>
  </label>;
}
