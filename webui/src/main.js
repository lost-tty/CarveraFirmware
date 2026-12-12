// Main layout: unified 2D/3D machine stage + opaque bottom MDI bar on the left,
// operator HUD + labeled 4-tab bar + active tab on the right.
import { h, render } from 'preact';
import { useStore, update } from './store.js';
import { connect, whenUp, send, askTemp, askKeepout } from './api.js';
import { askRack, askTools, hasRack } from './setup.js';
import { tick as fetchPrograms } from './programs.js';
import { Hud } from './ui/hud.js';
import { Jog } from './ui/jog.js';
import { Job } from './ui/job.js';
import { Files } from './ui/files.js';
import { Setup } from './ui/setup.js';
import { Console } from './ui/console.js';
import { View3d } from './ui/view3d.js';
import { Dialog } from './ui/dialog.js';
import { WcsRotModal } from './ui/wcsrot.js';
import { ConfigModal } from './ui/config.js';
import { Menu } from './ui/menu.js';
import { DropUpload } from './ui/drop.js';

const icon = d => h('svg', { viewBox: '0 0 24 24' }, h('path', { d }));

const TABS = [
  { name: 'jog', label: 'Control', draw: Jog,
    icon: 'M12 2l3 4h-2v5h5V9l4 3-4 3v-2h-5v5h2l-3 4-3-4h2v-5H6v2l-4-3 4-3v2h5V6H9z' },
  { name: 'job', label: 'Program', draw: Job,
    icon: 'M6 2h9l5 5v15H6zm8 1v5h5M10 10v8l6-4z' },
  { name: 'files', label: 'Files', draw: Files,
    icon: 'M2 5h7l2 2h11v13H2z' },
  { name: 'setup', label: 'Setup', draw: Setup,
    icon: 'M4 18h16v2H4zm2-3h12l-2-6H8zm4-9h4v3h-4zM3 9h3v2H3zm15 0h3v2h-3z' },
];

function TabBar({ tab }) {
  return h('nav', { class: 'tabbar' }, TABS.map(t => h('button', {
    class: t.name === tab ? 'on' : '',
    onClick: () => update(s => { s.ui.tab = t.name; }, 'ui'),
  }, icon(t.icon), h('span', null, t.label))));
}

function App() {
  const s = useStore();
  const tab = TABS.find(t => t.name === s.ui.tab) || TABS[0];
  const ready = hasRack(s.rack);
  return h('div', { class: 'app' },
    h('main', { class: 'view' },
      h('div', { class: 'stage' },
        ready && h(View3d),
        (!ready || s.link !== 'up') && h('div', { class: 'away tint red' },
          s.link === 'down' ? 'Disconnected' : 'Connecting…')),
      h(Console)),
    h('aside', { class: 'side' },
      h(Hud),
      h(TabBar, { tab: tab.name }),
      h('div', { class: 'tab' }, h(tab.draw)),
      h(DropUpload)),
    h(Dialog),
    h(WcsRotModal),
    h(ConfigModal),
    h(Menu));
}

const root = document.createElement('div');
root.className = 'root';
document.body.append(root);
render(h(App), root);
whenUp(() => {
  askRack().then(askKeepout).then(askTools).then(askTemp);
  send('diagnose', true);
});
connect();
setInterval(fetchPrograms, 250);
