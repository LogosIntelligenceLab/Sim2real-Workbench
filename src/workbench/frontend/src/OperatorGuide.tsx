import type {ReactNode} from 'react';
import {useTranslation} from 'react-i18next';
// Adapted from Robot Policy Deploy Workbench (MIT).
function GuideImage({file,alt,caption}:{file:string;alt:string;caption:string}){
  const {t}=useTranslation();
  const src='/assets/guide/pico/'+file;
  return <figure className="guide-image">
    <a href={src} target="_blank" rel="noreferrer">
      <img src={src} alt={alt}/>
      <span>{t('guide.enlarge')} ↗</span>
    </a>
    <figcaption>{caption}</figcaption>
  </figure>;
}

function GuideStep({number,title,children}:{number:string;title:string;children:ReactNode}){
  return <li>
    <div className="guide-step-heading"><span>{number}</span><h3>{title}</h3></div>
    {children}
  </li>;
}

export function OperatorGuide({onController,onReference,onCollection,referenceName}:{onController:()=>void;onReference:()=>void;referenceName:string;onCollection:()=>void}) {
  const {t}=useTranslation();
  const rightGrip=t('guide.rightGrip');
  const referenceModes = [
    [rightGrip+' + X',t('reference.retarget')],
    [rightGrip+' + Y',t('reference.planner')],
    [rightGrip+' + B',t('reference.hybrid')],
    [rightGrip+' + A',t('reference.inferenceMode')],
  ];
  const shortcuts = [
    [t('common.controller'),[
      ['X + Y',t('guide.passiveToStand')],
      ['Y + B',t('guide.velocity')],
      ['A + B',t('guide.tracking')],
      ['A + B + X + Y',t('guide.damping')],
    ]],
    [t('reference.mode'),referenceModes],
    [t('guide.referenceControls'),[
      [t('guide.leftStick'),t('guide.pause')],
      [t('guide.rightStick'),t('guide.resume')],
      [t('guide.resetKeys'),t('guide.resetHuman')],
      [t('guide.grips'),t('guide.ground')],
      [t('guide.triggers'),t('guide.hands')],
    ]],
    [t('recording.controls'),[
      [t('guide.startKeys'),t('guide.record')],
      [t('guide.discardKeys'),t('guide.discard')],
    ]],
  ] as const;
  return <div className="operator-guide-layout">
    <nav className="guide-contents" aria-label={t('guide.navigation')}>
      <p>{t('guide.contents')}</p>
      <a href="#guide-preparation">{t('guide.prepare')}</a>
      <a href="#guide-workflow">{t('guide.workflow')}</a>
      <a href="#guide-dataset">{t('guide.dataset')}</a>
      <a href="#guide-shortcuts">{t('guide.shortcuts')}</a>
    </nav>
    <div className="operator-guide">
      <section className="guide-section"><h2 id="guide-preparation">{t('guide.prepare')}</h2>
        <div className="guide-step-copy">
          <p>{t('guide.preparation')}</p>
          <p>{t('guide.support')}</p>
        </div>
        <div className="guide-controllers"><h3>{t('guide.controllers')}</h3>
          <div className="guide-pictures">
            <GuideImage file="controller-buttons.svg" alt={t('guide.buttonMap')} caption={t('guide.buttonLegend')}/>
            <GuideImage file="controller-hold.svg" alt={t('guide.controllerHold')} caption={t('guide.gripHint')}/>
          </div>
          <p className="guide-footnote">{t('guide.buttons')}</p>
        </div>
      </section>
      <section className="guide-section"><h2 id="guide-workflow">{t('guide.workflow')}</h2><ol className="guide-calibration-steps">
        <GuideStep number="01" title={t('guide.calibration')}>
          <div className="guide-step-copy"><ol>
            <li>{t('guide.ankles')}</li>
            <li>{t('guide.trackers')}</li>
            <li><strong>{t('guide.feetTogether')}</strong>{t('guide.calibrate')}</li>
          </ol></div>
          <div className="guide-pictures">
            <GuideImage file="tracker-wear.svg" alt={t('guide.trackerWear')} caption={t('guide.trackerPosition')}/>
            <GuideImage file="tracker-app.svg" alt={t('guide.trackerApp')} caption={t('guide.trackerHeight')}/>
          </div>
          <div className="guide-toolkit">
            <div className="guide-step-copy">
              <h4>{t('guide.toolkit')}</h4>
              <ul>
                <li>{t('guide.toolkitAddress')}</li>
                <li>{t('guide.toolkitTracking')}</li>
                <li>{t('guide.toolkitMode')}</li>
                <li>{t('guide.toolkitSend')}</li>
              </ul>
            </div>
            <GuideImage file="xrobotoolkit.svg" alt={t('guide.toolkitPanel')} caption={t('guide.toolkitExample')}/>
          </div>
        </GuideStep>
        <GuideStep number="02" title={t('guide.groundTitle')}>
          <div className="guide-step-copy">
            <p>{t('guide.taskSettings')}</p>
            <ul>
              <li>{t('guide.newTask')}</li>
              <li>{t('guide.resumeTask')}</li>
            </ul>
            <p>{t('guide.checkSettings')}</p>
            <p className="guide-note">{t('guide.cameraProfile')}</p>
            <p>{t('guide.launch')}</p>
            <p>{t('guide.posture')}<strong>{t('guide.holdKeys')}</strong>{t('guide.calibrationEnd')}</p>
            <button className="text-button" onClick={onReference}>{t('modules.viewTask',{value:referenceName})}</button>
          </div>
        </GuideStep>
        <GuideStep number="03" title={t('guide.enterTracking')}>
          <div className="guide-step-copy guide-tracking">
            <p>{t('guide.standUp')}</p>
            <ul>
              <li>{t('guide.walk')}</li>
              <li>{t('guide.directTracking')}</li>
            </ul>
            <p>{t('guide.follow')}</p>
            <button className="button secondary" onClick={onController}>{t('modules.viewTask',{value:t('common.controller')})}</button>
            <h4>{t('guide.changeReference')}</h4>
            <p>{t('guide.switchMode')}</p>
            <ul className="guide-reference-modes">
              {referenceModes.map(([key,mode])=><li key={key}><strong>{key}</strong> → {mode}</li>)}
            </ul>
            <p className="guide-note">{t('guide.referenceVsVelocity')}</p>
            <p>{t('guide.handControl')}</p>
          </div>
        </GuideStep>
        <GuideStep number="04" title={t('guide.episodes')}>
          <div className="guide-step-copy">
            <p>{t('guide.whenReady')}</p>
            <p>{t('guide.controllerKeys')}</p>
            <ul>
              <li>{t('guide.discardCurrent')}</li>
              <li>{t('guide.deleteSaved')}</li>
            </ul>
            <button className="button secondary" onClick={onCollection}>{t('guide.back')}</button>
          </div>
        </GuideStep>
        <GuideStep number="05" title={t('guide.finish')}>
          <div className="guide-step-copy">
            <p>{t('guide.shutdown')}</p>
            <p>{t('guide.stopRecorder')}</p>
          </div>
        </GuideStep>
      </ol></section>
      <section className="guide-section"><h2 id="guide-dataset">{t('guide.dataset')}</h2>
        <ol className="guide-calibration-steps" start={6}>
          <GuideStep number="06" title={t('guide.verifyTitle')}>
            <div className="guide-step-copy">
              <p>{t('guide.verifyHow')}</p>
              <p>{t('guide.verifyMeaning')}</p>
              <p>{t('guide.verifyIssues')}</p>
            </div>
          </GuideStep>
          <GuideStep number="07" title={t('guide.convertTitle')}>
            <div className="guide-step-copy">
              <ol>
                <li>{t('guide.chooseSession')}</li>
                <li>{t('guide.chooseEpisodes')}</li>
                <li>{t('guide.chooseProfile')}</li>
                <li>{t('guide.prompt')}</li>
                <li>{t('guide.destination')}</li>
              </ol>
              <p className="guide-note">{t('guide.keepOriginal')}</p>
            </div>
          </GuideStep>
          <GuideStep number="08" title={t('guide.resultsTitle')}>
            <div className="guide-step-copy">
              <p>{t('guide.background')}</p>
              <p>{t('guide.resultCount')}</p>
              <p>{t('guide.report')}</p>
              <p>{t('guide.convertError')}</p>
            </div>
          </GuideStep>
        </ol>
      </section>
      <section className="guide-section"><h2 id="guide-shortcuts">{t('guide.shortcuts')}</h2>
        <p className="guide-footnote">{t('guide.release')}</p>
        <table className="guide-table">
          <thead><tr><th>{t('guide.action')}</th><th>{t('guide.effect')}</th></tr></thead>
          {shortcuts.map(([title,rows])=><tbody key={title}>
            <tr><th colSpan={2} scope="rowgroup">{title}</th></tr>
            {rows.map(([key,value])=><tr key={key}><td><kbd>{key}</kbd></td><td>{value}</td></tr>)}
          </tbody>)}
        </table>
      </section>
    </div>
  </div>;
}
