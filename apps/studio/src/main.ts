import './styles/tokens.css';
import './styles/studio.css';
import { StudioController } from './ui/controller';
import { parseViewerConfig } from './viewer/viewerMode';

const appRoot = document.getElementById('app');
if (!appRoot) {
  throw new Error('Failed to mount Actua Studio: #app root element not found.');
}

const config = parseViewerConfig(window.location.search);
const studio = new StudioController(appRoot, config);

if (import.meta.hot) {
  import.meta.hot.dispose(() => studio.dispose());
}
