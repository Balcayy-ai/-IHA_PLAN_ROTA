import { app, BrowserWindow, dialog, ipcMain } from 'electron';
import path from 'node:path';

import { NativeEngineBridge } from './engine-bridge';

let mainWindow: BrowserWindow | null = null;
let engine: NativeEngineBridge | null = null;

function createMainWindow(): void {
  mainWindow = new BrowserWindow({
    width: 1440,
    height: 900,
    minWidth: 1120,
    minHeight: 720,
    backgroundColor: '#09090b',
    titleBarStyle: process.platform === 'darwin' ? 'hiddenInset' : 'default',
    trafficLightPosition: { x: 14, y: 14 },
    webPreferences: {
      preload: path.join(__dirname, 'preload.js'),
      contextIsolation: true,
      nodeIntegration: false,
      sandbox: true,
    },
  });

  const devUrl = process.env.VITE_DEV_SERVER_URL;
  if (devUrl) {
    void mainWindow.loadURL(devUrl);
  } else {
    void mainWindow.loadFile(path.join(__dirname, '..', 'dist', 'index.html'));
  }

  mainWindow.on('closed', () => {
    mainWindow = null;
  });
}

function registerIpcHandlers(bridge: NativeEngineBridge): void {
  ipcMain.handle('engine:ping', async () => bridge.request('ping'));

  ipcMain.handle('engine:listScenarios', async () =>
    bridge.request('list_scenarios', { dir: bridge.getScenariosDir() })
  );

  ipcMain.handle('engine:loadScenario', async (_event, scenarioPath: string) =>
    bridge.request('load_scenario', { path: scenarioPath })
  );

  ipcMain.handle(
    'engine:plan',
    async (_event, scene: Record<string, unknown>, config: Record<string, unknown>) =>
      bridge.request('plan', { scene, config })
  );

  ipcMain.handle(
    'engine:simulate',
    async (_event, scene: Record<string, unknown>, config: Record<string, unknown>) =>
      bridge.request('simulate', { scene, config })
  );

  ipcMain.handle(
    'engine:recommendPolicy',
    async (_event, scene: Record<string, unknown>) =>
      bridge.request('recommend_policy', { scene })
  );

  ipcMain.handle(
    'engine:exportSvg',
    async (
      _event,
      mode: 'plan' | 'simulate',
      scene: Record<string, unknown>,
      config: Record<string, unknown>
    ) => {
      if (!mainWindow) {
        return { exported: false, canceled: true };
      }
      const saveResult = await dialog.showSaveDialog(mainWindow, {
        title: 'Export Tactical Mission SVG',
        defaultPath: 'uav_mission_plan.svg',
        filters: [{ name: 'Vector SVG Map', extensions: ['svg'] }],
      });
      if (saveResult.canceled || !saveResult.filePath) {
        return { exported: false, canceled: true };
      }
      return bridge.request('export_svg', {
        path: saveResult.filePath,
        mode,
        scene,
        config,
      });
    }
  );
}

app.whenReady().then(() => {
  engine = new NativeEngineBridge(app.isPackaged, process.resourcesPath, app.getAppPath());
  engine.start();
  registerIpcHandlers(engine);
  createMainWindow();

  app.on('activate', () => {
    if (BrowserWindow.getAllWindows().length === 0) {
      createMainWindow();
    }
  });
});

app.on('window-all-closed', () => {
  if (process.platform !== 'darwin') {
    app.quit();
  }
});

app.on('before-quit', () => {
  engine?.stop();
});
