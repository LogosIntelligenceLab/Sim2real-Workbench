import type { CSSProperties } from 'react';

export type IconName = 'globe' | 'info' | 'lock' | 'pause' | 'layers' | 'cube' | 'wave' | 'pen' | 'help' | 'robot' | 'grid' | 'play' | 'stop' | 'camera' | 'human' | 'retarget' | 'signal' | 'record' | 'chevron' | 'terminal' | 'external' | 'refresh' | 'check' | 'close' | 'folder' | 'settings' | 'clock' | 'trash' | 'save' | 'expand' | 'link' | 'warning';
const paths: Record<IconName, React.ReactNode> = {
  globe: <><circle cx="12" cy="12" r="9"/><ellipse cx="12" cy="12" rx="4" ry="9"/><path d="M3 12h18"/></>,
  info: <><circle cx="12" cy="12" r="9"/><path d="M11 11h1v5m-1 0h2M12 7.5v.2"/></>,
  lock: <><rect x="5" y="10" width="14" height="11" rx="3"/><path d="M8 10V7a4 4 0 0 1 8 0v3m-4 4v3"/></>,
  pause: <path d="M8 6v12M16 6v12" strokeWidth="3"/>,
  layers: <path d="M2 7 12 2l10 5-10 5zM2 12l10 5 10-5M2 17l10 5 10-5"/>,
  cube: <path d="M12 2 22 7.5v9L12 22 2 16.5v-9zM2 7.5 12 13l10-5.5M12 13v9"/>,
  wave: <path d="M2 12h4l3-8 5 16 3-8h5"/>,
  pen: <path d="M4 16 17 3l4 4L8 20l-5 1zM14 6l4 4"/>,
  help: <><circle cx="12" cy="12" r="9"/><path d="M9 9a3 3 0 1 1 5 2l-2 2v1m0 3h.01"/></>,
  robot: <><path d="M8 4h8l2 4v10H6V8zM12 1v3M6 11H3v5h3M18 11h3v5h-3M9 18v4M15 18v4M9 14h6"/><path d="M9 9h.01M15 9h.01" strokeWidth="3"/></>,
  grid: <><rect x="3" y="3" width="7" height="7" rx="1.5"/><rect x="14" y="3" width="7" height="7" rx="1.5"/><rect x="3" y="14" width="7" height="7" rx="1.5"/><rect x="14" y="14" width="7" height="7" rx="1.5"/></>,
  play: <path d="m8 4 12 8-12 8z"/>,
  stop: <rect x="6" y="6" width="12" height="12" rx="2"/>,
  camera: <><rect x="3" y="5" width="18" height="14" rx="3"/><circle cx="12" cy="12" r="3"/><path d="M7 5V3h4v2"/></>,
  human: <><circle cx="12" cy="4" r="2"/><path d="M12 6v8M5 9l7 2 7-2M12 14l-4 7M12 14l4 7"/></>,
  retarget: <><path d="M3 7h14l-4-4M17 7l-4 4M21 17H7l4 4M7 17l4-4"/></>,
  signal: <><path d="M3 20v-4M8 20v-8M13 20V8M18 20V4"/><path d="M22 3v18" opacity=".35"/></>,
  record: <circle cx="12" cy="12" r="7"/>,
  chevron: <path d="m9 5 7 7-7 7"/>,
  terminal: <><rect x="3" y="4" width="18" height="16" rx="2"/><path d="m7 8 4 4-4 4M13 16h4"/></>,
  external: <><path d="M14 3h7v7M21 3l-9 9M11 3H5a2 2 0 0 0-2 2v14a2 2 0 0 0 2 2h14a2 2 0 0 0 2-2v-6"/></>,
  refresh: <><path d="M20 7V3l-4 4M20 7a9 9 0 0 0-15-2M4 17v4l4-4M4 17a9 9 0 0 0 15 2"/></>,
  check: <path d="m5 12 4 4L19 6"/>,
  close: <path d="m6 6 12 12M18 6 6 18"/>,
  folder: <path d="M3 7V5a2 2 0 0 1 2-2h5l3 4h6a2 2 0 0 1 2 2v10a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2z"/>,
  settings: <><path d="M4 6h16M4 12h16M4 18h16"/><circle cx="8" cy="6" r="2"/><circle cx="16" cy="12" r="2"/><circle cx="10" cy="18" r="2"/></>,
  clock: <><circle cx="12" cy="12" r="9"/><path d="M12 7v5l3 2"/></>,
  trash: <><path d="M3 6h18M9 6V3h6v3M6 6l1 15h10l1-15M10 10v7M14 10v7"/></>,
  save: <><path d="M5 3h13l3 3v15H3V3zM7 3v6h10V3M7 21v-8h10v8"/></>,
  expand: <path d="M8 3H3v5M16 3h5v5M3 16v5h5M21 16v5h-5"/>,
  link: <><path d="m10 14 4-4M8 16l-2 2a4 4 0 0 1-6-6l5-5a4 4 0 0 1 6 0M16 8l2-2a4 4 0 0 1 6 6l-5 5a4 4 0 0 1-6 0" transform="translate(1 -1) scale(.92)"/></>,
  warning: <><path d="m12 3 10 18H2zM12 9v5M12 17h.01"/></>,
};
export function Icon({ name, size = 18, style }: { name: IconName; size?: number; style?: CSSProperties }) {
  return <svg width={size} height={size} viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.65" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true" style={style}>{paths[name]}</svg>;
}
