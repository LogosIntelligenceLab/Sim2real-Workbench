import './i18n';
import {ViewerWindow} from './Viewer';
import React from 'react';
import ReactDOM from 'react-dom/client';
import App from './App';
import './styles.css';

const viewer=new URLSearchParams(location.search).get('viewer');
ReactDOM.createRoot(document.getElementById('root')!).render(<React.StrictMode>{viewer?<ViewerWindow source={viewer}/>:<App/>}</React.StrictMode>);
