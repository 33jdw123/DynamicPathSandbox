import { CELL_DYNAMIC, CELL_STATIC, type GridMap } from '../core/grid';
import { VIS_HISTORY, VIS_OPEN, VIS_RECENT } from '../core/types';
import type { SideSnapshot } from '../simulation/engine';

export interface RenderOptions {
  showSmoothedPath: boolean;
  pathColor: string;
  agentColor: string;
  hoverCell: readonly [number, number] | null;
  animTime: number;
}

/**
 * High-FPS layered HTML5 Canvas renderer with HiDPI (devicePixelRatio) scaling,
 * offscreen static wall caching, RRT* continuous tree visualization, agent breadcrumb
 * trail, directional heading chevron, and animated luminous path pulse.
 */
export class GridCanvasRenderer {
  private readonly canvas: HTMLCanvasElement;
  private readonly ctx: CanvasRenderingContext2D;
  private readonly staticCache: HTMLCanvasElement;
  private readonly staticCtx: CanvasRenderingContext2D;

  private cssWidth = 1;
  private cssHeight = 1;
  private dpr = 1;
  private cellSize = 10;
  private offsetX = 0;
  private offsetY = 0;

  private cachedKey = '';
  private cachedGridWidth = 0;
  private cachedGridHeight = 0;

  constructor(canvas: HTMLCanvasElement) {
    this.canvas = canvas;
    const ctx = canvas.getContext('2d');
    if (!ctx) throw new Error('Unable to initialize 2D context.');
    this.ctx = ctx;

    this.staticCache = document.createElement('canvas');
    const sCtx = this.staticCache.getContext('2d');
    if (!sCtx) throw new Error('Unable to initialize offscreen 2D context.');
    this.staticCtx = sCtx;
  }

  getCanvasElement(): HTMLCanvasElement {
    return this.canvas;
  }

  invalidateStaticCache(): void {
    this.cachedKey = '';
  }

  private syncCanvasSize(grid: GridMap): boolean {
    const rect = this.canvas.getBoundingClientRect();
    const w = Math.max(1, Math.floor(rect.width));
    const h = Math.max(1, Math.floor(rect.height));
    const dpr = Math.min(window.devicePixelRatio || 1, 2);

    const resized =
      w !== this.cssWidth ||
      h !== this.cssHeight ||
      dpr !== this.dpr ||
      grid.width !== this.cachedGridWidth ||
      grid.height !== this.cachedGridHeight;

    if (resized) {
      this.cssWidth = w;
      this.cssHeight = h;
      this.dpr = dpr;
      this.cachedGridWidth = grid.width;
      this.cachedGridHeight = grid.height;

      this.canvas.width = Math.round(w * dpr);
      this.canvas.height = Math.round(h * dpr);
      this.staticCache.width = this.canvas.width;
      this.staticCache.height = this.canvas.height;

      const pad = 8;
      this.cellSize = Math.max(
        2,
        Math.min((w - pad * 2) / grid.width, (h - pad * 2) / grid.height)
      );
      this.offsetX = Math.floor((w - this.cellSize * grid.width) / 2);
      this.offsetY = Math.floor((h - this.cellSize * grid.height) / 2);
      this.cachedKey = '';
    }
    return resized;
  }

  private computeStaticSignature(grid: GridMap): string {
    let hash = 2166136261 ^ grid.inflationRadius;
    const raw = grid.rawCells;
    const walk = grid.walkable;
    for (let i = 0; i < grid.size; i++) {
      const v = (raw[i] === CELL_STATIC ? 2 : 0) | walk[i];
      hash = Math.imul(hash ^ v, 16777619);
    }
    return `${grid.width}x${grid.height}:${grid.inflationRadius}:${hash >>> 0}`;
  }

  private rebuildStaticLayer(grid: GridMap): void {
    const ctx = this.staticCtx;
    const cs = this.cellSize;
    const ox = this.offsetX;
    const oy = this.offsetY;

    ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    ctx.fillStyle = '#070c18';
    ctx.fillRect(0, 0, this.cssWidth, this.cssHeight);

    ctx.fillStyle = '#0d1526';
    ctx.fillRect(ox, oy, grid.width * cs, grid.height * cs);

    const raw = grid.rawCells;
    for (let y = 0; y < grid.height; y++) {
      const py = oy + y * cs;
      for (let x = 0; x < grid.width; x++) {
        const idx = y * grid.width + x;
        const px = ox + x * cs;

        if (raw[idx] === CELL_STATIC) {
          ctx.fillStyle = '#1e293b';
          ctx.fillRect(px, py, cs, cs);
          if (cs >= 6) {
            ctx.fillStyle = 'rgba(148, 163, 184, 0.16)';
            ctx.fillRect(px, py, cs, 1);
          }
        } else if (grid.isInflatedOnly(idx)) {
          ctx.fillStyle = 'rgba(148, 163, 184, 0.22)';
          ctx.fillRect(px, py, cs, cs);
        }
      }
    }

    if (cs >= 5) {
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.075)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      for (let x = 0; x <= grid.width; x++) {
        const lx = Math.round(ox + x * cs) + 0.5;
        ctx.moveTo(lx, oy);
        ctx.lineTo(lx, oy + grid.height * cs);
      }
      for (let y = 0; y <= grid.height; y++) {
        const ly = Math.round(oy + y * cs) + 0.5;
        ctx.moveTo(ox, ly);
        ctx.lineTo(ox + grid.width * cs, ly);
      }
      ctx.stroke();
    }

    ctx.strokeStyle = 'rgba(56, 189, 248, 0.28)';
    ctx.lineWidth = 1;
    ctx.strokeRect(ox + 0.5, oy + 0.5, grid.width * cs - 1, grid.height * cs - 1);
  }

  render(
    grid: GridMap,
    start: number,
    goal: number,
    side: SideSnapshot,
    options: RenderOptions
  ): void {
    this.syncCanvasSize(grid);
    const sig = this.computeStaticSignature(grid);
    if (sig !== this.cachedKey) {
      this.rebuildStaticLayer(grid);
      this.cachedKey = sig;
    }

    const ctx = this.ctx;
    const cs = this.cellSize;
    const ox = this.offsetX;
    const oy = this.offsetY;

    // 1. Blit offscreen static layer
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.drawImage(this.staticCache, 0, 0);
    ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);

    const isRRT = side.algorithmId === 'rrt_star';

    // 2. Exploration heat cells & dynamic red obstacles
    const states = side.visual.cellStates;
    const raw = grid.rawCells;
    const inset = cs >= 6 ? 0.6 : 0;
    const drawSize = cs - inset * 2;

    for (let y = 0; y < grid.height; y++) {
      const py = oy + y * cs;
      for (let x = 0; x < grid.width; x++) {
        const idx = y * grid.width + x;
        const px = ox + x * cs;

        if (raw[idx] === CELL_DYNAMIC) {
          ctx.fillStyle = '#ef4444';
          ctx.fillRect(px + inset, py + inset, drawSize, drawSize);
          if (cs >= 7) {
            ctx.fillStyle = 'rgba(254, 202, 202, 0.45)';
            ctx.fillRect(px + inset + 1, py + inset + 1, drawSize - 2, 1.5);
          }
          continue;
        }

        if (raw[idx] === CELL_STATIC || isRRT) continue;

        const st = states[idx];
        if (st === VIS_HISTORY) {
          ctx.fillStyle = 'rgba(56, 189, 248, 0.23)';
          ctx.fillRect(px + inset, py + inset, drawSize, drawSize);
        } else if (st === VIS_RECENT) {
          ctx.fillStyle = 'rgba(245, 158, 11, 0.62)';
          ctx.fillRect(px + inset, py + inset, drawSize, drawSize);
        } else if (st === VIS_OPEN) {
          ctx.fillStyle = 'rgba(139, 92, 246, 0.48)';
          ctx.fillRect(px + inset, py + inset, drawSize, drawSize);
        }
      }
    }

    // 3. RRT* Continuous Search Tree Branches
    const treeEdges = side.visual.treeEdges;
    if (treeEdges && treeEdges.length >= 4) {
      ctx.save();
      ctx.strokeStyle = 'rgba(192, 132, 252, 0.36)';
      ctx.lineWidth = Math.max(0.8, cs * 0.08);
      ctx.beginPath();
      for (let i = 0; i < treeEdges.length; i += 4) {
        ctx.moveTo(ox + treeEdges[i] * cs, oy + treeEdges[i + 1] * cs);
        ctx.lineTo(ox + treeEdges[i + 2] * cs, oy + treeEdges[i + 3] * cs);
      }
      ctx.stroke();

      // Crisp sampled tree nodes
      ctx.fillStyle = 'rgba(216, 180, 254, 0.55)';
      const r = Math.max(1, cs * 0.1);
      for (let i = 0; i < treeEdges.length; i += 4) {
        ctx.fillRect(ox + treeEdges[i + 2] * cs - r * 0.5, oy + treeEdges[i + 3] * cs - r * 0.5, r, r);
      }
      ctx.restore();
    }

    // 4. Traveled Breadcrumb Trail behind Agent
    const trail = side.trail;
    if (trail.length >= 2) {
      ctx.save();
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.45)';
      ctx.lineWidth = Math.max(2, cs * 0.22);
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      ctx.beginPath();
      for (let i = 0; i < trail.length; i++) {
        const px = ox + (grid.xOf(trail[i]) + 0.5) * cs;
        const py = oy + (grid.yOf(trail[i]) + 0.5) * cs;
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      }
      ctx.stroke();
      ctx.restore();
    }

    // 5. Planned Path (Continuous spline for RRT* or 8-connected polyline for grid planners)
    const cPath = side.visual.continuousPath;
    if (isRRT && cPath && cPath.length >= 4) {
      this.drawLuminousPathContinuous(ctx, cPath, ox, oy, cs, '#e879f9', options.animTime);
    } else {
      const path = side.visual.path;
      if (path.length >= 2) {
        this.drawLuminousPathGrid(ctx, grid, path, ox, oy, cs, options.pathColor, options.animTime);
      }
    }

    // 6. Optional Supercover LOS Smoothed Overlay
    const smoothed = side.visual.smoothedPath;
    if (!isRRT && options.showSmoothedPath && smoothed.length >= 2) {
      ctx.save();
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.92)';
      ctx.lineWidth = Math.max(1.5, cs * 0.15);
      ctx.setLineDash([Math.max(4, cs * 0.42), Math.max(3, cs * 0.34)]);
      ctx.lineCap = 'round';
      ctx.beginPath();
      for (let i = 0; i < smoothed.length; i++) {
        const px = ox + (grid.xOf(smoothed[i]) + 0.5) * cs;
        const py = oy + (grid.yOf(smoothed[i]) + 0.5) * cs;
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      }
      ctx.stroke();
      ctx.restore();
    }

    // 7. Start & Goal Beacons with subtle animated ring
    const pulse = 0.5 + 0.5 * Math.sin(options.animTime * 4);
    this.drawBeacon(
      ox + (grid.xOf(start) + 0.5) * cs,
      oy + (grid.yOf(start) + 0.5) * cs,
      Math.max(3.5, cs * 0.36),
      'rgba(16, 185, 129, 0.28)',
      '#10b981',
      cs >= 10 ? 'S' : ''
    );

    this.drawBeacon(
      ox + (grid.xOf(goal) + 0.5) * cs,
      oy + (grid.yOf(goal) + 0.5) * cs,
      Math.max(4.5, cs * (0.42 + pulse * 0.08)),
      'rgba(244, 63, 94, 0.28)',
      '#f43f5e',
      cs >= 10 ? 'G' : ''
    );

    // 8. Moving Agent Robot with Directional Heading Chevron
    const ax = ox + (grid.xOf(side.agentPos) + 0.5) * cs;
    const ay = oy + (grid.yOf(side.agentPos) + 0.5) * cs;
    let heading = 0;
    if (side.visual.path.length > 1) {
      const next = side.visual.path[1];
      heading = Math.atan2(
        grid.yOf(next) - grid.yOf(side.agentPos),
        grid.xOf(next) - grid.xOf(side.agentPos)
      );
    }

    const rAgent = Math.max(4.5, cs * 0.46);
    ctx.save();
    ctx.translate(ax, ay);
    ctx.shadowColor = options.agentColor;
    ctx.shadowBlur = 12;
    ctx.fillStyle = options.agentColor;
    ctx.beginPath();
    ctx.arc(0, 0, rAgent, 0, Math.PI * 2);
    ctx.fill();
    ctx.lineWidth = 1.8;
    ctx.strokeStyle = '#ffffff';
    ctx.stroke();

    // Inner heading triangle
    ctx.shadowBlur = 0;
    ctx.rotate(heading);
    ctx.fillStyle = '#ffffff';
    ctx.beginPath();
    ctx.moveTo(rAgent * 0.55, 0);
    ctx.lineTo(-rAgent * 0.32, -rAgent * 0.36);
    ctx.lineTo(-rAgent * 0.15, 0);
    ctx.lineTo(-rAgent * 0.32, rAgent * 0.36);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    // 9. Hover Crosshair
    if (options.hoverCell) {
      const [hx, hy] = options.hoverCell;
      if (grid.inBounds(hx, hy)) {
        ctx.strokeStyle = 'rgba(255, 255, 255, 0.78)';
        ctx.lineWidth = 1.5;
        ctx.strokeRect(ox + hx * cs + 0.5, oy + hy * cs + 0.5, cs - 1, cs - 1);
      }
    }
  }

  private drawLuminousPathGrid(
    ctx: CanvasRenderingContext2D,
    grid: GridMap,
    path: ReadonlyArray<number>,
    ox: number,
    oy: number,
    cs: number,
    color: string,
    animTime: number
  ): void {
    ctx.save();
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';

    // Outer soft glow
    ctx.strokeStyle = color;
    ctx.globalAlpha = 0.28;
    ctx.lineWidth = Math.max(5, cs * 0.52);
    ctx.beginPath();
    for (let i = 0; i < path.length; i++) {
      const px = ox + (grid.xOf(path[i]) + 0.5) * cs;
      const py = oy + (grid.yOf(path[i]) + 0.5) * cs;
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.stroke();

    // Crisp core line
    ctx.globalAlpha = 1;
    ctx.lineWidth = Math.max(2, cs * 0.25);
    ctx.stroke();

    // Animated directional energy dash streaming toward goal
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.65)';
    ctx.lineWidth = Math.max(1.2, cs * 0.12);
    ctx.setLineDash([6, 18]);
    ctx.lineDashOffset = -animTime * 42;
    ctx.stroke();
    ctx.restore();
  }

  private drawLuminousPathContinuous(
    ctx: CanvasRenderingContext2D,
    cPath: Float32Array,
    ox: number,
    oy: number,
    cs: number,
    color: string,
    animTime: number
  ): void {
    ctx.save();
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';

    ctx.strokeStyle = color;
    ctx.globalAlpha = 0.3;
    ctx.lineWidth = Math.max(5, cs * 0.52);
    ctx.beginPath();
    for (let i = 0; i < cPath.length; i += 2) {
      const px = ox + cPath[i] * cs;
      const py = oy + cPath[i + 1] * cs;
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.stroke();

    ctx.globalAlpha = 1;
    ctx.lineWidth = Math.max(2.2, cs * 0.26);
    ctx.stroke();

    ctx.strokeStyle = 'rgba(255, 255, 255, 0.78)';
    ctx.lineWidth = Math.max(1.2, cs * 0.13);
    ctx.setLineDash([6, 16]);
    ctx.lineDashOffset = -animTime * 42;
    ctx.stroke();

    // Continuous waypoint nodes
    ctx.setLineDash([]);
    ctx.fillStyle = '#ffffff';
    for (let i = 0; i < cPath.length; i += 2) {
      ctx.beginPath();
      ctx.arc(ox + cPath[i] * cs, oy + cPath[i + 1] * cs, Math.max(2, cs * 0.18), 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  private drawBeacon(
    cx: number,
    cy: number,
    radius: number,
    ringColor: string,
    coreColor: string,
    label: string
  ): void {
    const ctx = this.ctx;
    ctx.save();
    ctx.fillStyle = ringColor;
    ctx.beginPath();
    ctx.arc(cx, cy, radius * 1.55, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = coreColor;
    ctx.beginPath();
    ctx.arc(cx, cy, radius * 0.9, 0, Math.PI * 2);
    ctx.fill();

    if (label) {
      ctx.fillStyle = '#ffffff';
      ctx.font = `bold ${Math.max(8, Math.round(radius * 1.15))}px ui-monospace, Consolas, monospace`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(label, cx, cy + 0.5);
    }
    ctx.restore();
  }

  clientToGrid(clientX: number, clientY: number): [number, number] | null {
    const rect = this.canvas.getBoundingClientRect();
    const x = Math.floor((clientX - rect.left - this.offsetX) / this.cellSize);
    const y = Math.floor((clientY - rect.top - this.offsetY) / this.cellSize);
    if (
      x < 0 ||
      x >= this.cachedGridWidth ||
      y < 0 ||
      y >= this.cachedGridHeight
    ) {
      return null;
    }
    return [x, y];
  }
}
