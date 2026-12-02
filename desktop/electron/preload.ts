import { contextBridge, ipcRenderer } from 'electron';

export interface UavEngineApi {
  ping: () => Promise<unknown>;
  listScenarios: () => Promise<unknown>;
  loadScenario: (scenarioPath: string) => Promise<unknown>;
  plan: (scene: Record<string, unknown>, config: Record<string, unknown>) => Promise<unknown>;
  simulate: (scene: Record<string, unknown>, config: Record<string, unknown>) => Promise<unknown>;
  recommendPolicy: (scene: Record<string, unknown>) => Promise<unknown>;
  exportSvg: (
    mode: 'plan' | 'simulate',
    scene: Record<string, unknown>,
    config: Record<string, unknown>
  ) => Promise<unknown>;
}

const api: UavEngineApi = {
  ping: () => ipcRenderer.invoke('engine:ping'),
  listScenarios: () => ipcRenderer.invoke('engine:listScenarios'),
  loadScenario: (scenarioPath: string) => ipcRenderer.invoke('engine:loadScenario', scenarioPath),
  plan: (scene, config) => ipcRenderer.invoke('engine:plan', scene, config),
  simulate: (scene, config) => ipcRenderer.invoke('engine:simulate', scene, config),
  recommendPolicy: (scene) => ipcRenderer.invoke('engine:recommendPolicy', scene),
  exportSvg: (mode, scene, config) => ipcRenderer.invoke('engine:exportSvg', mode, scene, config),
};

contextBridge.exposeInMainWorld('uavEngine', api);
