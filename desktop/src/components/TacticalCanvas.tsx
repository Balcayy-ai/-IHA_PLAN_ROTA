import React, { useEffect, useRef } from 'react';

import type {
  FlightProfile,
  GridPos,
  MapGeometry,
  ReplanEvent,
} from '../types/engine';

export type EditTool = 'inspect' | 'radar' | 'nfz' | 'start' | 'goal' | 'waypoint';

interface TacticalCanvasProps {
  map: MapGeometry | null;
  waypoints: GridPos[];
  primaryPath: GridPos[];
  smoothedPath: GridPos[];
  preflightPath?: GridPos[];
  preflightSmoothedPath?: GridPos[];
  exploredNodes?: GridPos[];
  replanEvents?: ReplanEvent[];
  flightProfile: FlightProfile;
  isSimulationMode: boolean;
  isPlaying: boolean;
  isLivePlayback: boolean;
  playbackProgress: number;
  sweepAngleRad: number;
  currentCellRisk: number;
  activeTool: EditTool;
  onCellClick: (pos: GridPos) => void;
}

function elevationBandColor(norm: number): string {
  if (norm < 0.25) return '#101114';
  if (norm < 0.5) return '#14161a';
  if (norm < 0.75) return '#191c22';
  return '#20242c';
}

function drawUavSilhouette(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  angleRad: number,
  color: string,
  scale: number
): void {
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(angleRad);
  ctx.scale(scale, scale);
  ctx.beginPath();
  ctx.moveTo(11, 0);
  ctx.lineTo(3, -1.8);
  ctx.lineTo(-1, -11);
  ctx.lineTo(-3, -11);
  ctx.lineTo(-1, -1.8);
  ctx.lineTo(-8, -1.2);
  ctx.lineTo(-10.8, -5);
  ctx.lineTo(-12.2, -5);
  ctx.lineTo(-10, 0);
  ctx.lineTo(-12.2, 5);
  ctx.lineTo(-10.8, 5);
  ctx.lineTo(-8, 1.2);
  ctx.lineTo(-1, 1.8);
  ctx.lineTo(-3, 11);
  ctx.lineTo(-1, 11);
  ctx.lineTo(3, 1.8);
  ctx.closePath();
  ctx.fillStyle = color;
  ctx.strokeStyle = '#09090b';
  ctx.lineWidth = 1.25;
  ctx.fill();
  ctx.stroke();
  ctx.restore();
}

function samplePolyline(
  pts: GridPos[],
  progress: number,
  ox: number,
  oy: number,
  cellPx: number
): { x: number; y: number; angle: number } | null {
  if (pts.length < 2) return null;
  const cum: number[] = [0];
  let total = 0;
  for (let i = 1; i < pts.length; i += 1) {
    total += Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    cum.push(total);
  }
  if (total < 1e-6) return null;

  const target = Math.max(0, Math.min(1, progress)) * total;
  for (let i = 1; i < pts.length; i += 1) {
    if (cum[i] >= target || i === pts.length - 1) {
      const segLen = Math.max(1e-6, cum[i] - cum[i - 1]);
      const u = Math.max(0, Math.min(1, (target - cum[i - 1]) / segLen));
      const gx = pts[i - 1].x + u * (pts[i].x - pts[i - 1].x);
      const gy = pts[i - 1].y + u * (pts[i].y - pts[i - 1].y);
      const angle = Math.atan2(pts[i].y - pts[i - 1].y, pts[i].x - pts[i - 1].x);
      return {
        x: ox + (gx + 0.5) * cellPx,
        y: oy + (gy + 0.5) * cellPx,
        angle,
      };
    }
  }
  return null;
}

function samplePathByStep(
  pts: GridPos[],
  stepFloat: number,
  ox: number,
  oy: number,
  cellPx: number
): { x: number; y: number; gx: number; gy: number; angle: number } | null {
  if (pts.length < 2) return null;
  const maxStep = pts.length - 1;
  const clamped = Math.max(0, Math.min(maxStep, stepFloat));
  const i0 = Math.min(maxStep - 1, Math.floor(clamped));
  const u = clamped - i0;
  const gx = pts[i0].x + u * (pts[i0 + 1].x - pts[i0].x);
  const gy = pts[i0].y + u * (pts[i0 + 1].y - pts[i0].y);

  // Smooth tangent over a ±1.5 step lookahead window so UAV banks smoothly
  const backIdx = Math.max(0, i0 - 1);
  const fwdIdx = Math.min(maxStep, i0 + 2);
  const dx = pts[fwdIdx].x - pts[backIdx].x;
  const dy = pts[fwdIdx].y - pts[backIdx].y;
  const angle =
    Math.hypot(dx, dy) > 1e-6
      ? Math.atan2(dy, dx)
      : Math.atan2(pts[i0 + 1].y - pts[i0].y, pts[i0 + 1].x - pts[i0].x);

  return {
    x: ox + (gx + 0.5) * cellPx,
    y: oy + (gy + 0.5) * cellPx,
    gx,
    gy,
    angle,
  };
}

function tracePolylinePrefixByArc(
  ctx: CanvasRenderingContext2D,
  pts: GridPos[],
  progress: number,
  ox: number,
  oy: number,
  cellPx: number
): void {
  if (pts.length < 2) return;
  const cum: number[] = [0];
  let total = 0;
  for (let i = 1; i < pts.length; i += 1) {
    total += Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    cum.push(total);
  }
  if (total < 1e-6) return;

  const target = Math.max(0, Math.min(1, progress)) * total;
  ctx.beginPath();
  ctx.moveTo(ox + (pts[0].x + 0.5) * cellPx, oy + (pts[0].y + 0.5) * cellPx);
  for (let i = 1; i < pts.length; i += 1) {
    if (cum[i] < target) {
      ctx.lineTo(ox + (pts[i].x + 0.5) * cellPx, oy + (pts[i].y + 0.5) * cellPx);
    } else {
      const segLen = Math.max(1e-6, cum[i] - cum[i - 1]);
      const u = Math.max(0, Math.min(1, (target - cum[i - 1]) / segLen));
      const gx = pts[i - 1].x + u * (pts[i].x - pts[i - 1].x);
      const gy = pts[i - 1].y + u * (pts[i].y - pts[i - 1].y);
      ctx.lineTo(ox + (gx + 0.5) * cellPx, oy + (gy + 0.5) * cellPx);
      break;
    }
  }
}

function tracePolylinePrefixByStep(
  ctx: CanvasRenderingContext2D,
  pts: GridPos[],
  stepFloat: number,
  ox: number,
  oy: number,
  cellPx: number
): void {
  if (pts.length < 2) return;
  const maxStep = pts.length - 1;
  const clamped = Math.max(0, Math.min(maxStep, stepFloat));
  const i0 = Math.min(maxStep - 1, Math.floor(clamped));
  const u = clamped - i0;

  ctx.beginPath();
  ctx.moveTo(ox + (pts[0].x + 0.5) * cellPx, oy + (pts[0].y + 0.5) * cellPx);
  for (let i = 1; i <= i0; i += 1) {
    ctx.lineTo(ox + (pts[i].x + 0.5) * cellPx, oy + (pts[i].y + 0.5) * cellPx);
  }
  const gx = pts[i0].x + u * (pts[i0 + 1].x - pts[i0].x);
  const gy = pts[i0].y + u * (pts[i0 + 1].y - pts[i0].y);
  ctx.lineTo(ox + (gx + 0.5) * cellPx, oy + (gy + 0.5) * cellPx);
}

function tracePolylineSuffixByStep(
  ctx: CanvasRenderingContext2D,
  pts: GridPos[],
  stepFloat: number,
  ox: number,
  oy: number,
  cellPx: number
): void {
  if (pts.length < 2) return;
  const maxStep = pts.length - 1;
  const clamped = Math.max(0, Math.min(maxStep, stepFloat));
  const i0 = Math.min(maxStep - 1, Math.floor(clamped));
  const u = clamped - i0;
  const gx = pts[i0].x + u * (pts[i0 + 1].x - pts[i0].x);
  const gy = pts[i0].y + u * (pts[i0 + 1].y - pts[i0].y);

  ctx.beginPath();
  ctx.moveTo(ox + (gx + 0.5) * cellPx, oy + (gy + 0.5) * cellPx);
  for (let i = i0 + 1; i < pts.length; i += 1) {
    ctx.lineTo(ox + (pts[i].x + 0.5) * cellPx, oy + (pts[i].y + 0.5) * cellPx);
  }
}

function drawLockReticle(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  severe: boolean
): void {
  const col = severe ? '#ef4444' : '#f59e0b';
  const r = 13;
  const tick = 4;
  ctx.save();
  ctx.strokeStyle = col;
  ctx.lineWidth = 1.2;
  ctx.beginPath();
  // Four minimalist tactical corner brackets
  ctx.moveTo(x - r, y - r + tick);
  ctx.lineTo(x - r, y - r);
  ctx.lineTo(x - r + tick, y - r);

  ctx.moveTo(x + r - tick, y - r);
  ctx.lineTo(x + r, y - r);
  ctx.lineTo(x + r, y - r + tick);

  ctx.moveTo(x + r, y + r - tick);
  ctx.lineTo(x + r, y + r);
  ctx.lineTo(x + r - tick, y + r);

  ctx.moveTo(x - r + tick, y + r);
  ctx.lineTo(x - r, y + r);
  ctx.lineTo(x - r, y + r - tick);
  ctx.stroke();
  ctx.restore();
}

export const TacticalCanvas: React.FC<TacticalCanvasProps> = ({
  map,
  waypoints,
  primaryPath,
  smoothedPath,
  preflightPath = [],
  preflightSmoothedPath = [],
  exploredNodes = [],
  replanEvents = [],
  flightProfile,
  isSimulationMode,
  isPlaying,
  isLivePlayback,
  playbackProgress,
  sweepAngleRad,
  currentCellRisk,
  activeTool,
  onCellClick,
}) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const layoutRef = useRef<{ ox: number; oy: number; cellPx: number }>({
    ox: 48,
    oy: 34,
    cellPx: 14,
  });

  useEffect(() => {
    const canvas = canvasRef.current;
    const container = containerRef.current;
    if (!canvas || !container || !map) {
      return;
    }

    const draw = (): void => {
      const rect = container.getBoundingClientRect();
      const dpr = window.devicePixelRatio || 1;
      const cw = Math.max(300, Math.floor(rect.width));
      const ch = Math.max(240, Math.floor(rect.height));

      canvas.width = Math.floor(cw * dpr);
      canvas.height = Math.floor(ch * dpr);
      canvas.style.width = `${cw}px`;
      canvas.style.height = `${ch}px`;

      const ctx = canvas.getContext('2d');
      if (!ctx) return;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

      // Clear pure Obsidian canvas
      ctx.fillStyle = '#09090b';
      ctx.fillRect(0, 0, cw, ch);

      const padLeft = 52;
      const padRight = 24;
      const padTop = 34;
      const padBottom = 24;
      const availW = Math.max(100, cw - padLeft - padRight);
      const availH = Math.max(100, ch - padTop - padBottom);
      const cellPx = Math.max(3, Math.min(availW / map.width, availH / map.height));
      const mapW = map.width * cellPx;
      const mapH = map.height * cellPx;
      const ox = Math.floor(padLeft + (availW - mapW) / 2);
      const oy = Math.floor(padTop + (availH - mapH) / 2);
      layoutRef.current = { ox, oy, cellPx };

      // Map surface
      ctx.save();
      ctx.beginPath();
      ctx.rect(ox, oy, mapW, mapH);
      ctx.fillStyle = '#0c0c0f';
      ctx.fill();
      ctx.clip();

      // 1. Monochrome topographic relief + contour lines
      if (map.max_elevation > 1) {
        for (let y = 0; y < map.height; y += 1) {
          for (let x = 0; x < map.width; x += 1) {
            const elev = map.elevation[y * map.width + x] ?? 0;
            if (elev > 180) {
              ctx.fillStyle = elevationBandColor(elev / map.max_elevation);
              ctx.fillRect(ox + x * cellPx, oy + y * cellPx, cellPx + 0.4, cellPx + 0.4);
            }
          }
        }
        if (cellPx >= 7) {
          ctx.strokeStyle = 'rgba(82, 82, 91, 0.35)';
          ctx.lineWidth = 0.8;
          ctx.beginPath();
          for (let y = 0; y < map.height; y += 1) {
            for (let x = 0; x < map.width; x += 1) {
              const b = Math.floor((map.elevation[y * map.width + x] ?? 0) / 400);
              if (x + 1 < map.width) {
                const br = Math.floor((map.elevation[y * map.width + (x + 1)] ?? 0) / 400);
                if (b !== br) {
                  const lx = ox + (x + 1) * cellPx;
                  ctx.moveTo(lx, oy + y * cellPx);
                  ctx.lineTo(lx, oy + (y + 1) * cellPx);
                }
              }
              if (y + 1 < map.height) {
                const bd = Math.floor((map.elevation[(y + 1) * map.width + x] ?? 0) / 400);
                if (b !== bd) {
                  const ly = oy + (y + 1) * cellPx;
                  ctx.moveTo(ox + x * cellPx, ly);
                  ctx.lineTo(ox + (x + 1) * cellPx, ly);
                }
              }
            }
          }
          ctx.stroke();
        }
      }

      // 2. Hairline tactical grid
      if (cellPx >= 7) {
        const stride = cellPx >= 14 ? 2 : 4;
        ctx.strokeStyle = '#1f1f24';
        ctx.lineWidth = 0.65;
        ctx.beginPath();
        for (let x = stride; x < map.width; x += stride) {
          ctx.moveTo(ox + x * cellPx, oy);
          ctx.lineTo(ox + x * cellPx, oy + mapH);
        }
        for (let y = stride; y < map.height; y += stride) {
          ctx.moveTo(ox, oy + y * cellPx);
          ctx.lineTo(ox + mapW, oy + y * cellPx);
        }
        ctx.stroke();
      }

      // 3. Explored search frontier
      if (exploredNodes.length > 0) {
        ctx.fillStyle = 'rgba(59, 130, 246, 0.16)';
        for (const p of exploredNodes) {
          ctx.fillRect(ox + p.x * cellPx, oy + p.y * cellPx, cellPx, cellPx);
        }
      }

      // Causal simulation step index along the discrete flight path
      const totalSteps = Math.max(1, primaryPath.length - 1);
      const currentStepFloat = playbackProgress * totalSteps;
      const radarActive = (radar: MapGeometry['radar_polygons'][number]): boolean => {
        if (!isLivePlayback || !isSimulationMode) return true;
        const trig = radar.trigger_step ?? -1;
        if (!radar.is_popup || trig < 0) return true;
        return currentStepFloat >= trig;
      };

      // 4. Smooth 180-ray vector LOS radar visibility polygons (causal pop-up reveal + LOS-clipped sweep)
      for (let rIdx = 0; rIdx < map.radar_polygons.length; rIdx += 1) {
        const radar = map.radar_polygons[rIdx];
        if (!radarActive(radar)) continue;

        const rcx = ox + (radar.x + 0.5) * cellPx;
        const rcy = oy + (radar.y + 0.5) * cellPx;
        const rPx = radar.radius * cellPx;
        const isEw = radar.id.startsWith('EW') || radar.id.startsWith('JAM');
        const rgb = isEw ? '245, 158, 11' : '239, 68, 68';

        // Outer & inner nominal range circles
        ctx.save();
        ctx.setLineDash([4, 4]);
        ctx.strokeStyle = `rgba(${rgb}, 0.52)`;
        ctx.lineWidth = 0.9;
        ctx.beginPath();
        ctx.arc(rcx, rcy, rPx, 0, Math.PI * 2);
        ctx.stroke();
        ctx.setLineDash([2, 3]);
        ctx.strokeStyle = `rgba(${rgb}, 0.34)`;
        ctx.lineWidth = 0.65;
        ctx.beginPath();
        ctx.arc(rcx, rcy, rPx * 0.52, 0, Math.PI * 2);
        ctx.stroke();
        ctx.restore();

        // LOS visibility polygon fill (+ live LOS-clipped radar sweep while flying)
        if (radar.poly.length >= 3) {
          const grad = ctx.createRadialGradient(rcx, rcy, 0, rcx, rcy, rPx);
          grad.addColorStop(0, `rgba(${rgb}, ${isEw ? 0.26 : 0.34})`);
          grad.addColorStop(0.55, `rgba(${rgb}, ${isEw ? 0.1 : 0.14})`);
          grad.addColorStop(1, `rgba(${rgb}, 0.01)`);

          ctx.save();
          ctx.beginPath();
          ctx.moveTo(ox + radar.poly[0][0] * cellPx, oy + radar.poly[0][1] * cellPx);
          for (let i = 1; i < radar.poly.length; i += 1) {
            ctx.lineTo(ox + radar.poly[i][0] * cellPx, oy + radar.poly[i][1] * cellPx);
          }
          ctx.closePath();
          ctx.fillStyle = grad;
          ctx.fill();
          ctx.strokeStyle = `rgba(${rgb}, 0.42)`;
          ctx.lineWidth = 0.9;
          ctx.stroke();

          if (isPlaying) {
            ctx.clip();
            const phase = sweepAngleRad + rIdx * 1.35;
            ctx.beginPath();
            ctx.moveTo(rcx, rcy);
            ctx.arc(rcx, rcy, rPx, phase - 0.28, phase, false);
            ctx.closePath();
            ctx.fillStyle = `rgba(${rgb}, 0.14)`;
            ctx.fill();

            ctx.beginPath();
            ctx.moveTo(rcx, rcy);
            ctx.lineTo(rcx + Math.cos(phase) * rPx, rcy + Math.sin(phase) * rPx);
            ctx.strokeStyle = `rgba(${rgb}, 0.45)`;
            ctx.lineWidth = 1;
            ctx.stroke();
          }
          ctx.restore();
        }

        // Crisp tactical acquisition ring the moment a hidden pop-up SAM turns on
        const trig = radar.trigger_step ?? -1;
        if (isLivePlayback && radar.is_popup && trig >= 0) {
          const dtSteps = currentStepFloat - trig;
          if (dtSteps >= 0 && dtSteps < 6.5) {
            const p = dtSteps / 6.5;
            ctx.save();
            ctx.strokeStyle = `rgba(${rgb}, ${(1 - p) * 0.78})`;
            ctx.lineWidth = 1.25;
            ctx.beginPath();
            ctx.arc(rcx, rcy, Math.max(6, rPx * (0.15 + 0.85 * p)), 0, Math.PI * 2);
            ctx.stroke();
            ctx.restore();
          }
        }
      }

      // 5. Safety buffers & hatched No-Fly Zones
      ctx.fillStyle = 'rgba(245, 158, 11, 0.14)';
      for (const b of map.buffer_cells) {
        ctx.fillRect(ox + b.x * cellPx, oy + b.y * cellPx, cellPx, cellPx);
      }

      for (const n of map.nfz_cells) {
        const nx = ox + n.x * cellPx;
        const ny = oy + n.y * cellPx;
        ctx.fillStyle = '#18181b';
        ctx.fillRect(nx, ny, cellPx, cellPx);
        ctx.strokeStyle = 'rgba(239, 68, 68, 0.48)';
        ctx.lineWidth = 0.8;
        ctx.beginPath();
        ctx.moveTo(nx, ny + cellPx);
        ctx.lineTo(nx + cellPx, ny);
        ctx.stroke();
      }

      // 6. Radar diamond emitters & minimal monospace labels
      const kmPerCell = flightProfile.cell_size_m / 1000;
      ctx.font = '500 9.5px "Geist Mono", ui-monospace, monospace';
      for (const radar of map.radar_polygons) {
        if (!radarActive(radar)) continue;
        const rcx = ox + (radar.x + 0.5) * cellPx;
        const rcy = oy + (radar.y + 0.5) * cellPx;
        const isEw = radar.id.startsWith('EW') || radar.id.startsWith('JAM');
        const col = isEw ? '#f59e0b' : '#ef4444';

        ctx.beginPath();
        ctx.moveTo(rcx, rcy - 5);
        ctx.lineTo(rcx + 5, rcy);
        ctx.lineTo(rcx, rcy + 5);
        ctx.lineTo(rcx - 5, rcy);
        ctx.closePath();
        ctx.fillStyle = '#09090b';
        ctx.strokeStyle = col;
        ctx.lineWidth = 1.4;
        ctx.fill();
        ctx.stroke();

        const tag = `${radar.id} ${(radar.radius * kmPerCell).toFixed(1)}km${radar.masked ? ' LOS' : ''}`;
        const tw = ctx.measureText(tag).width + 10;
        const tx = Math.max(ox + 4, Math.min(ox + mapW - tw - 4, rcx + 8));
        const ty = Math.max(oy + 4, Math.min(oy + mapH - 18, rcy - 17));
        ctx.fillStyle = 'rgba(9, 9, 11, 0.9)';
        ctx.strokeStyle = radar.is_popup ? '#f59e0b' : '#27272a';
        ctx.lineWidth = 0.9;
        ctx.fillRect(tx, ty, tw, 15);
        ctx.strokeRect(tx, ty, tw, 15);
        ctx.fillStyle = radar.is_popup ? '#fafafa' : '#a1a1aa';
        ctx.fillText(tag, tx + 5, ty + 10.5);
      }

      // 7–9. Causal trajectory rendering (live flight vs full mission overview)
      const activePts = smoothedPath.length >= 2 ? smoothedPath : primaryPath;
      const routeColor = isSimulationMode ? '#10b981' : '#fafafa';
      const triggeredEvents = isLivePlayback
        ? replanEvents.filter((evt) => currentStepFloat >= evt.step_index)
        : replanEvents;

      if (isLivePlayback && isSimulationMode && primaryPath.length >= 2) {
        // LIVE CAUSAL POP-UP SIMULATION PLAYBACK
        const hasTriggered = triggeredEvents.length > 0;
        if (!hasTriggered) {
          // Before pop-up activates: show remaining anticipated pre-flight plan ahead of UAV
          const anticipated =
            preflightSmoothedPath.length >= 2 ? preflightSmoothedPath : preflightPath;
          if (anticipated.length >= 2) {
            ctx.save();
            ctx.setLineDash([4, 4]);
            ctx.strokeStyle = 'rgba(250, 250, 250, 0.36)';
            ctx.lineWidth = 1.7;
            ctx.beginPath();
            anticipated.forEach((p, idx) => {
              const px = ox + (p.x + 0.5) * cellPx;
              const py = oy + (p.y + 0.5) * cellPx;
              if (idx === 0) ctx.moveTo(px, py);
              else ctx.lineTo(px, py);
            });
            ctx.stroke();
            ctx.restore();
          }
        } else {
          // After pop-up activates: show abandoned blind pre-flight corridor + live evasive route ahead
          if (preflightPath.length >= 2) {
            ctx.save();
            ctx.setLineDash([5, 4]);
            ctx.strokeStyle = 'rgba(113, 113, 122, 0.85)';
            ctx.lineWidth = 1.7;
            ctx.beginPath();
            preflightPath.forEach((p, idx) => {
              const px = ox + (p.x + 0.5) * cellPx;
              const py = oy + (p.y + 0.5) * cellPx;
              if (idx === 0) ctx.moveTo(px, py);
              else ctx.lineTo(px, py);
            });
            ctx.stroke();
            ctx.restore();
          }

          ctx.save();
          ctx.setLineDash([4, 3]);
          ctx.strokeStyle = 'rgba(16, 185, 129, 0.52)';
          ctx.lineWidth = 1.8;
          tracePolylineSuffixByStep(ctx, primaryPath, currentStepFloat, ox, oy, cellPx);
          ctx.stroke();
          ctx.restore();
        }

        // Solid flown trail up to UAV's live airborne position
        ctx.save();
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.strokeStyle = 'rgba(9, 9, 11, 0.72)';
        ctx.lineWidth = 4.2;
        tracePolylinePrefixByStep(ctx, primaryPath, currentStepFloat, ox, oy, cellPx);
        ctx.stroke();
        ctx.strokeStyle = routeColor;
        ctx.lineWidth = 2.3;
        ctx.stroke();
        ctx.restore();

        // Live airborne UAV silhouette locked to currentStepFloat
        const uavSample = samplePathByStep(primaryPath, currentStepFloat, ox, oy, cellPx);
        if (uavSample) {
          if (currentCellRisk > 0.05) {
            drawLockReticle(ctx, uavSample.x, uavSample.y, currentCellRisk >= 1.8);
          }
          drawUavSilhouette(
            ctx,
            uavSample.x,
            uavSample.y,
            uavSample.angle,
            routeColor,
            Math.max(0.85, Math.min(1.15, cellPx / 14.5))
          );
        }
      } else if (isLivePlayback && activePts.length >= 2) {
        // LIVE FLIGHT PLAYBACK IN MISSION PLAN / COMPARE MODE
        ctx.save();
        ctx.setLineDash([4, 4]);
        ctx.strokeStyle = 'rgba(250, 250, 250, 0.34)';
        ctx.lineWidth = 1.7;
        ctx.beginPath();
        activePts.forEach((p, idx) => {
          const px = ox + (p.x + 0.5) * cellPx;
          const py = oy + (p.y + 0.5) * cellPx;
          if (idx === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        });
        ctx.stroke();
        ctx.restore();

        // Solid flown prefix up to playbackProgress
        ctx.save();
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.strokeStyle = 'rgba(9, 9, 11, 0.72)';
        ctx.lineWidth = 4.2;
        tracePolylinePrefixByArc(ctx, activePts, playbackProgress, ox, oy, cellPx);
        ctx.stroke();
        ctx.strokeStyle = routeColor;
        ctx.lineWidth = 2.3;
        ctx.stroke();
        ctx.restore();

        const uavSample = samplePolyline(activePts, playbackProgress, ox, oy, cellPx);
        if (uavSample) {
          if (currentCellRisk > 0.05) {
            drawLockReticle(ctx, uavSample.x, uavSample.y, currentCellRisk >= 1.8);
          }
          drawUavSilhouette(
            ctx,
            uavSample.x,
            uavSample.y,
            uavSample.angle,
            routeColor,
            Math.max(0.85, Math.min(1.15, cellPx / 14.5))
          );
        }
      } else {
        // FULL MISSION OVERVIEW / COMPLETED SORTIE (identical to reference Blueprint design)
        if (isSimulationMode && preflightPath.length >= 2) {
          ctx.save();
          ctx.setLineDash([5, 4]);
          ctx.strokeStyle = 'rgba(113, 113, 122, 0.85)';
          ctx.lineWidth = 1.8;
          ctx.beginPath();
          preflightPath.forEach((p, idx) => {
            const px = ox + (p.x + 0.5) * cellPx;
            const py = oy + (p.y + 0.5) * cellPx;
            if (idx === 0) ctx.moveTo(px, py);
            else ctx.lineTo(px, py);
          });
          ctx.stroke();
          ctx.restore();
        }

        if (primaryPath.length >= 2) {
          ctx.save();
          const hasSmooth = smoothedPath.length >= 2;
          if (hasSmooth) ctx.setLineDash([2, 3]);
          ctx.strokeStyle = hasSmooth ? 'rgba(59, 130, 246, 0.45)' : '#fafafa';
          ctx.lineWidth = hasSmooth ? 1.3 : 2.1;
          ctx.beginPath();
          primaryPath.forEach((p, idx) => {
            const px = ox + (p.x + 0.5) * cellPx;
            const py = oy + (p.y + 0.5) * cellPx;
            if (idx === 0) ctx.moveTo(px, py);
            else ctx.lineTo(px, py);
          });
          ctx.stroke();
          ctx.restore();
        }

        if (activePts.length >= 2) {
          ctx.strokeStyle = 'rgba(9, 9, 11, 0.72)';
          ctx.lineWidth = 4.2;
          ctx.lineCap = 'round';
          ctx.lineJoin = 'round';
          ctx.beginPath();
          activePts.forEach((p, idx) => {
            const px = ox + (p.x + 0.5) * cellPx;
            const py = oy + (p.y + 0.5) * cellPx;
            if (idx === 0) ctx.moveTo(px, py);
            else ctx.lineTo(px, py);
          });
          ctx.stroke();

          ctx.strokeStyle = routeColor;
          ctx.lineWidth = 2.3;
          ctx.stroke();

          const uavSample = samplePolyline(activePts, playbackProgress, ox, oy, cellPx);
          if (uavSample) {
            drawUavSilhouette(
              ctx,
              uavSample.x,
              uavSample.y,
              uavSample.angle,
              routeColor,
              Math.max(0.8, Math.min(1.1, cellPx / 15))
            );
          }
        }
      }

      // 10. Replan alert markers (only revealed causally once UAV reaches trigger step)
      for (const evt of triggeredEvents) {
        const ex = ox + (evt.x + 0.5) * cellPx;
        const ey = oy + (evt.y + 0.5) * cellPx;
        ctx.save();
        ctx.setLineDash([3, 2]);
        ctx.strokeStyle = '#f59e0b';
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.arc(ex, ey, 11, 0, Math.PI * 2);
        ctx.stroke();
        ctx.restore();

        ctx.beginPath();
        ctx.moveTo(ex, ey - 6.5);
        ctx.lineTo(ex + 6, ey + 4.5);
        ctx.lineTo(ex - 6, ey + 4.5);
        ctx.closePath();
        ctx.fillStyle = '#f59e0b';
        ctx.fill();

        const label = `POP-UP ${evt.threat_id} · ${(evt.runtime_us / 1000).toFixed(2)}ms`;
        const lw = ctx.measureText(label).width + 12;
        const lx = Math.max(ox + 4, Math.min(ox + mapW - lw - 4, ex - lw / 2));
        const ly = Math.max(oy + 4, ey - 28);
        ctx.fillStyle = 'rgba(9, 9, 11, 0.94)';
        ctx.strokeStyle = '#f59e0b';
        ctx.lineWidth = 1;
        ctx.fillRect(lx, ly, lw, 16);
        ctx.strokeRect(lx, ly, lw, 16);
        ctx.fillStyle = '#fafafa';
        ctx.fillText(label, lx + 6, ly + 11.2);
      }

      // 11. Waypoint markers (S, W1.., G)
      const mr = Math.max(6, Math.min(9, cellPx * 0.44));
      ctx.font = '600 9.5px "Geist Mono", ui-monospace, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      waypoints.forEach((wp, idx) => {
        const wx = ox + (wp.x + 0.5) * cellPx;
        const wy = oy + (wp.y + 0.5) * cellPx;
        const isStart = idx === 0;
        const isGoal = idx === waypoints.length - 1;
        const ring = isStart ? '#10b981' : isGoal ? '#3b82f6' : '#fafafa';
        const txt = isStart ? 'S' : isGoal ? 'G' : `W${idx}`;
        ctx.beginPath();
        ctx.arc(wx, wy, mr, 0, Math.PI * 2);
        ctx.fillStyle = '#09090b';
        ctx.strokeStyle = ring;
        ctx.lineWidth = 1.8;
        ctx.fill();
        ctx.stroke();
        ctx.fillStyle = '#fafafa';
        ctx.fillText(txt, wx, wy + 0.5);
      });

      ctx.restore();

      // Map outer hairline border + corner fiducials
      ctx.strokeStyle = '#27272a';
      ctx.lineWidth = 1;
      ctx.strokeRect(ox, oy, mapW, mapH);

      // KM rulers along top & left
      const tickCells = Math.max(4, Math.round(80 / cellPx));
      ctx.font = '500 9.5px "Geist Mono", ui-monospace, monospace';
      ctx.fillStyle = '#71717a';
      ctx.strokeStyle = '#3f3f46';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'bottom';
      for (let x = 0; x <= map.width; x += tickCells) {
        const px = ox + x * cellPx;
        ctx.beginPath();
        ctx.moveTo(px, oy - 4);
        ctx.lineTo(px, oy);
        ctx.stroke();
        ctx.fillText(`${(x * kmPerCell).toFixed(1)}km`, px, oy - 6);
      }
      ctx.textAlign = 'right';
      ctx.textBaseline = 'middle';
      for (let y = 0; y <= map.height; y += tickCells) {
        const py = oy + y * cellPx;
        ctx.beginPath();
        ctx.moveTo(ox - 4, py);
        ctx.lineTo(ox, py);
        ctx.stroke();
        ctx.fillText(`${(y * kmPerCell).toFixed(1)}`, ox - 7, py);
      }

      // Wind indicator badge (when wind is non-zero)
      const windSpeed = Math.hypot(flightProfile.wind_vx, flightProfile.wind_vy);
      if (windSpeed > 0.2) {
        const bx = ox + mapW - 88;
        const by = oy + 10;
        ctx.fillStyle = 'rgba(9, 9, 11, 0.88)';
        ctx.strokeStyle = '#27272a';
        ctx.lineWidth = 1;
        ctx.fillRect(bx, by, 78, 26);
        ctx.strokeRect(bx, by, 78, 26);
        ctx.textAlign = 'left';
        ctx.textBaseline = 'top';
        ctx.fillStyle = '#71717a';
        ctx.font = '600 7.5px "Geist Mono", ui-monospace, monospace';
        ctx.fillText('WIND', bx + 6, by + 4);
        ctx.fillStyle = '#fafafa';
        ctx.font = '600 9.5px "Geist Mono", ui-monospace, monospace';
        ctx.fillText(`${windSpeed.toFixed(0)} m/s`, bx + 6, by + 13);

        const wang = Math.atan2(flightProfile.wind_vy, flightProfile.wind_vx);
        ctx.save();
        ctx.translate(bx + 63, by + 13);
        ctx.rotate(wang);
        ctx.strokeStyle = '#a1a1aa';
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        ctx.moveTo(-6, 0);
        ctx.lineTo(5, 0);
        ctx.stroke();
        ctx.fillStyle = '#fafafa';
        ctx.beginPath();
        ctx.moveTo(7, 0);
        ctx.lineTo(2, -3);
        ctx.lineTo(2, 3);
        ctx.closePath();
        ctx.fill();
        ctx.restore();
      }
    };

    draw();
    const observer = new ResizeObserver(draw);
    observer.observe(container);
    return () => observer.disconnect();
  }, [
    map,
    waypoints,
    primaryPath,
    smoothedPath,
    preflightPath,
    preflightSmoothedPath,
    exploredNodes,
    replanEvents,
    flightProfile,
    isSimulationMode,
    isPlaying,
    isLivePlayback,
    playbackProgress,
    sweepAngleRad,
    currentCellRisk,
  ]);

  const handleClick = (event: React.MouseEvent<HTMLCanvasElement>): void => {
    if (!map || activeTool === 'inspect') return;
    const canvas = canvasRef.current;
    if (!canvas) return;
    const rect = canvas.getBoundingClientRect();
    const mx = event.clientX - rect.left;
    const my = event.clientY - rect.top;
    const { ox, oy, cellPx } = layoutRef.current;
    const gx = Math.floor((mx - ox) / cellPx);
    const gy = Math.floor((my - oy) / cellPx);
    if (gx >= 0 && gx < map.width && gy >= 0 && gy < map.height) {
      onCellClick({ x: gx, y: gy });
    }
  };

  return (
    <div ref={containerRef} className="relative h-full w-full overflow-hidden bg-[#09090b]">
      <canvas
        ref={canvasRef}
        onClick={handleClick}
        className={activeTool === 'inspect' ? 'block cursor-default' : 'block cursor-crosshair'}
      />
      {activeTool !== 'inspect' && (
        <div className="pointer-events-none absolute bottom-3 left-14 rounded-[2px] border border-[#27272a] bg-[#111113]/95 px-2.5 py-1 text-[11px] text-[#a1a1aa] font-tabular">
          Active tool:{' '}
          <span className="font-semibold text-[#fafafa] uppercase">
            {isSimulationMode && activeTool === 'radar' ? 'POP-UP RADAR' : activeTool}
          </span>{' '}
          —{' '}
          {isSimulationMode && activeTool === 'radar'
            ? 'click map to trigger live mid-flight ambush replan'
            : 'click map to apply live C++20 replan'}
        </div>
      )}
    </div>
  );
};
