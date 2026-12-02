import { ChildProcessWithoutNullStreams, spawn } from 'node:child_process';
import { existsSync } from 'node:fs';
import path from 'node:path';
import readline from 'node:readline';

export interface RpcEnvelope<T = unknown> {
  ok: boolean;
  id: number | null;
  result?: T;
  error?: string;
}

interface PendingRequest {
  resolve: (value: unknown) => void;
  reject: (err: Error) => void;
}

/**
 * Persistent NDJSON IPC client driving the native C++20 `uav_planner_cli --engine-rpc`
 * worker binary. Keeps one warm process alive for sub-millisecond interactive replanning.
 */
export class NativeEngineBridge {
  private proc: ChildProcessWithoutNullStreams | null = null;
  private nextId = 1;
  private readonly pending = new Map<number, PendingRequest>();
  private readonly binaryPath: string;
  private readonly scenariosDir: string;

  public constructor(isPackaged: boolean, resourcesPath: string, appPath: string) {
    const exeName = process.platform === 'win32' ? 'uav_planner_cli.exe' : 'uav_planner_cli';
    if (isPackaged) {
      this.binaryPath = path.join(resourcesPath, 'engine', exeName);
      this.scenariosDir = path.join(resourcesPath, 'scenarios');
    } else {
      const repoRoot = path.resolve(appPath, '..');
      const candidates = [
        path.join(repoRoot, 'build', 'release', exeName),
        path.join(repoRoot, 'build', 'release', 'Release', exeName),
        path.join(repoRoot, 'build', 'debug', exeName),
        path.join(appPath, 'resources', 'engine', exeName),
      ];
      const found = candidates.find((candidate) => existsSync(candidate));
      if (!found) {
        throw new Error(
          `Native C++20 binary (${exeName}) not found. Run 'cmake --preset release && cmake --build --preset release'.`
        );
      }
      this.binaryPath = found;
      this.scenariosDir = path.join(repoRoot, 'scenarios');
    }
  }

  public getScenariosDir(): string {
    return this.scenariosDir;
  }

  public start(): void {
    if (this.proc !== null) {
      return;
    }

    const child = spawn(this.binaryPath, ['--engine-rpc'], {
      stdio: ['pipe', 'pipe', 'pipe'],
      windowsHide: true,
    });

    const rl = readline.createInterface({ input: child.stdout });
    rl.on('line', (line: string) => {
      if (!line.trim()) {
        return;
      }
      try {
        const msg = JSON.parse(line) as RpcEnvelope;
        if (typeof msg.id === 'number') {
          const entry = this.pending.get(msg.id);
          if (entry) {
            this.pending.delete(msg.id);
            if (msg.ok) {
              entry.resolve(msg.result);
            } else {
              entry.reject(new Error(msg.error ?? 'Unknown C++20 engine error'));
            }
          }
        }
      } catch (err: unknown) {
        const message = err instanceof Error ? err.message : String(err);
        console.error('[NativeEngineBridge] Failed to parse NDJSON response:', message);
      }
    });

    child.stderr.on('data', (chunk: Buffer) => {
      console.error('[uav_planner_cli stderr]', chunk.toString('utf8'));
    });

    child.on('exit', (code: number | null) => {
      this.proc = null;
      const err = new Error(`Native C++20 engine exited unexpectedly (code=${String(code)})`);
      for (const [, waiter] of this.pending) {
        waiter.reject(err);
      }
      this.pending.clear();
    });

    this.proc = child;
  }

  public async request<T>(cmd: string, payload: Record<string, unknown> = {}): Promise<T> {
    if (this.proc === null) {
      this.start();
    }
    if (this.proc === null) {
      throw new Error('Failed to start native C++20 engine worker.');
    }

    const id = this.nextId++;
    const line = JSON.stringify({ id, cmd, ...payload }) + '\n';

    return new Promise<T>((resolve, reject) => {
      this.pending.set(id, {
        resolve: (value: unknown) => resolve(value as T),
        reject,
      });
      this.proc?.stdin.write(line, 'utf8', (writeErr) => {
        if (writeErr) {
          this.pending.delete(id);
          reject(writeErr);
        }
      });
    });
  }

  public stop(): void {
    if (this.proc !== null) {
      this.proc.stdin.end();
      this.proc.kill();
      this.proc = null;
    }
  }
}
