import { SQRT2 } from './heuristics';

export const CELL_EMPTY = 0;
export const CELL_STATIC = 1;
export const CELL_DYNAMIC = 2;

/**
 * 8-connected neighbor offsets:
 * 0..3 = orthogonal (N, E, S, W), cost = 1
 * 4..7 = diagonal (NE, SE, SW, NW), cost = SQRT2
 */
export const DIR_DX = new Int8Array([0, 1, 0, -1, 1, 1, -1, -1]);
export const DIR_DY = new Int8Array([-1, 0, 1, 0, -1, 1, 1, -1]);
export const DIR_COST = new Float64Array([
  1, 1, 1, 1,
  SQRT2, SQRT2, SQRT2, SQRT2,
]);

/**
 * Flat 1D grid map with strict 8-connected no-corner-cutting movement
 * and optional C-Space obstacle inflation via multi-source BFS.
 */
export class GridMap {
  readonly width: number;
  readonly height: number;
  readonly size: number;

  /** Raw cell state: 0 = empty, 1 = static wall, 2 = dynamic obstacle */
  readonly rawCells: Uint8Array;

  /** Effective C-Space walkability: 1 = walkable, 0 = blocked */
  readonly walkable: Uint8Array;

  /** Chebyshev distance (in cells) to nearest raw obstacle (0 on obstacle, 32767 if none) */
  readonly distToObstacle: Int16Array;

  private _inflationRadius = 0;
  private bfsQueue: Int32Array;

  constructor(width: number, height: number, inflationRadius = 0) {
    if (width <= 0 || height <= 0) {
      throw new Error(`Invalid grid dimensions: ${width}x${height}`);
    }
    this.width = width;
    this.height = height;
    this.size = width * height;
    this.rawCells = new Uint8Array(this.size);
    this.walkable = new Uint8Array(this.size).fill(1);
    this.distToObstacle = new Int16Array(this.size).fill(32767);
    this.bfsQueue = new Int32Array(this.size);
    this._inflationRadius = Math.max(0, Math.floor(inflationRadius));
  }

  get inflationRadius(): number {
    return this._inflationRadius;
  }

  index(x: number, y: number): number {
    return y * this.width + x;
  }

  xOf(idx: number): number {
    return idx % this.width;
  }

  yOf(idx: number): number {
    return (idx / this.width) | 0;
  }

  inBounds(x: number, y: number): boolean {
    return x >= 0 && x < this.width && y >= 0 && y < this.height;
  }

  isRawObstacle(idx: number): boolean {
    return this.rawCells[idx] !== CELL_EMPTY;
  }

  isWalkable(idx: number): boolean {
    return this.walkable[idx] === 1;
  }

  isWalkableXY(x: number, y: number): boolean {
    if (x < 0 || x >= this.width || y < 0 || y >= this.height) {
      return false;
    }
    return this.walkable[y * this.width + x] === 1;
  }

  /**
   * Returns true if cell is blocked ONLY due to C-Space inflation (not a raw obstacle).
   */
  isInflatedOnly(idx: number): boolean {
    return this.rawCells[idx] === CELL_EMPTY && this.walkable[idx] === 0;
  }

  /**
   * Symmetric 8-connected edge cost with strict no-corner-cutting.
   * Returns Infinity if endpoints or orthogonal flanks of a diagonal step are blocked.
   */
  edgeCost(fromIdx: number, toIdx: number): number {
    if (fromIdx === toIdx) return 0;
    if (this.walkable[fromIdx] === 0 || this.walkable[toIdx] === 0) {
      return Infinity;
    }
    const x1 = fromIdx % this.width;
    const y1 = (fromIdx / this.width) | 0;
    const x2 = toIdx % this.width;
    const y2 = (toIdx / this.width) | 0;
    const dx = x2 - x1;
    const dy = y2 - y1;
    if (dx < -1 || dx > 1 || dy < -1 || dy > 1) {
      return Infinity;
    }
    if (dx !== 0 && dy !== 0) {
      // Strict no-corner-cutting: both orthogonal intermediate cells must be walkable.
      if (
        this.walkable[y1 * this.width + x2] === 0 ||
        this.walkable[y2 * this.width + x1] === 0
      ) {
        return Infinity;
      }
      return SQRT2;
    }
    return 1;
  }

  /**
   * Writes all valid 8-connected neighbors of `idx` into caller-provided buffers.
   * Returns the number of valid neighbors (0..8). Zero allocations.
   */
  getNeighbors(idx: number, outIdx: Int32Array, outCost: Float64Array): number {
    if (this.walkable[idx] === 0) return 0;
    const w = this.width;
    const h = this.height;
    const x = idx % w;
    const y = (idx / w) | 0;
    const walk = this.walkable;

    let count = 0;

    const nOk = y > 0 && walk[idx - w] === 1;
    const eOk = x + 1 < w && walk[idx + 1] === 1;
    const sOk = y + 1 < h && walk[idx + w] === 1;
    const wOk = x > 0 && walk[idx - 1] === 1;

    if (nOk) {
      outIdx[count] = idx - w;
      outCost[count++] = 1;
    }
    if (eOk) {
      outIdx[count] = idx + 1;
      outCost[count++] = 1;
    }
    if (sOk) {
      outIdx[count] = idx + w;
      outCost[count++] = 1;
    }
    if (wOk) {
      outIdx[count] = idx - 1;
      outCost[count++] = 1;
    }

    // Diagonals allowed strictly when both flanking orthogonal cells are walkable
    if (nOk && eOk && walk[idx - w + 1] === 1) {
      outIdx[count] = idx - w + 1;
      outCost[count++] = SQRT2;
    }
    if (sOk && eOk && walk[idx + w + 1] === 1) {
      outIdx[count] = idx + w + 1;
      outCost[count++] = SQRT2;
    }
    if (sOk && wOk && walk[idx + w - 1] === 1) {
      outIdx[count] = idx + w - 1;
      outCost[count++] = SQRT2;
    }
    if (nOk && wOk && walk[idx - w - 1] === 1) {
      outIdx[count] = idx - w - 1;
      outCost[count++] = SQRT2;
    }

    return count;
  }

  /**
   * Set a single raw cell state and return effective walkable cells that changed.
   */
  setCell(idx: number, value: number): number[] {
    if (idx < 0 || idx >= this.size) return [];
    if (this.rawCells[idx] === value) return [];
    this.rawCells[idx] = value;

    if (this._inflationRadius === 0) {
      const nextWalk = value === CELL_EMPTY ? 1 : 0;
      if (this.walkable[idx] !== nextWalk) {
        this.walkable[idx] = nextWalk;
        this.distToObstacle[idx] = nextWalk === 0 ? 0 : 32767;
        return [idx];
      }
      return [];
    }

    return this.recomputeInflation();
  }

  /**
   * Batch update multiple raw cells and return all effective walkable cells that changed.
   */
  setCells(updates: ReadonlyArray<readonly [number, number]>): number[] {
    let anyRawChanged = false;
    const directChanged: number[] = [];

    for (let i = 0; i < updates.length; i++) {
      const idx = updates[i][0];
      const val = updates[i][1];
      if (idx < 0 || idx >= this.size) continue;
      if (this.rawCells[idx] === val) continue;
      this.rawCells[idx] = val;
      anyRawChanged = true;

      if (this._inflationRadius === 0) {
        const nextWalk = val === CELL_EMPTY ? 1 : 0;
        if (this.walkable[idx] !== nextWalk) {
          this.walkable[idx] = nextWalk;
          this.distToObstacle[idx] = nextWalk === 0 ? 0 : 32767;
          directChanged.push(idx);
        }
      }
    }

    if (!anyRawChanged) return [];
    if (this._inflationRadius === 0) return directChanged;
    return this.recomputeInflation();
  }

  /**
   * Clear all dynamic obstacles (state === CELL_DYNAMIC) and return changed walkable cells.
   */
  clearDynamicObstacles(): number[] {
    const updates: Array<[number, number]> = [];
    for (let i = 0; i < this.size; i++) {
      if (this.rawCells[i] === CELL_DYNAMIC) {
        updates.push([i, CELL_EMPTY]);
      }
    }
    return this.setCells(updates);
  }

  /**
   * Update robot inflation radius (in cells, Chebyshev metric) and return changed walkable cells.
   */
  setInflationRadius(radius: number): number[] {
    const next = Math.max(0, Math.min(6, Math.floor(radius)));
    if (next === this._inflationRadius) return [];
    this._inflationRadius = next;
    return this.recomputeInflation();
  }

  /**
   * Multi-source BFS up to `_inflationRadius` using 8-connected steps (Chebyshev distance).
   * Returns all cell indices whose effective walkability flipped.
   */
  private recomputeInflation(): number[] {
    const size = this.size;
    const w = this.width;
    const h = this.height;
    const raw = this.rawCells;
    const dist = this.distToObstacle;
    const radius = this._inflationRadius;

    dist.fill(32767);
    let head = 0;
    let tail = 0;

    for (let i = 0; i < size; i++) {
      if (raw[i] !== CELL_EMPTY) {
        dist[i] = 0;
        this.bfsQueue[tail++] = i;
      }
    }

    if (radius > 0) {
      while (head < tail) {
        const cur = this.bfsQueue[head++];
        const d = dist[cur];
        if (d >= radius) continue;
        const cx = cur % w;
        const cy = (cur / w) | 0;
        const nd = d + 1;

        for (let k = 0; k < 8; k++) {
          const nx = cx + DIR_DX[k];
          const ny = cy + DIR_DY[k];
          if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
          const nIdx = ny * w + nx;
          if (dist[nIdx] > nd) {
            dist[nIdx] = nd;
            this.bfsQueue[tail++] = nIdx;
          }
        }
      }
    }

    const changed: number[] = [];
    for (let i = 0; i < size; i++) {
      const nextWalk = dist[i] > radius ? 1 : 0;
      if (this.walkable[i] !== nextWalk) {
        this.walkable[i] = nextWalk;
        changed.push(i);
      }
    }
    return changed;
  }

  /**
   * Computes exact cost of a cell path and verifies every step obeys no-corner-cutting.
   * Returns Infinity if the path is empty or contains an invalid transition.
   */
  computePathCost(path: ReadonlyArray<number>): number {
    if (path.length === 0) return Infinity;
    if (!this.isWalkable(path[0])) return Infinity;
    let total = 0;
    for (let i = 1; i < path.length; i++) {
      const c = this.edgeCost(path[i - 1], path[i]);
      if (!Number.isFinite(c)) return Infinity;
      total += c;
    }
    return total;
  }

  clone(): GridMap {
    const copy = new GridMap(this.width, this.height, this._inflationRadius);
    copy.rawCells.set(this.rawCells);
    copy.walkable.set(this.walkable);
    copy.distToObstacle.set(this.distToObstacle);
    return copy;
  }

  /**
   * Pure pixel-to-grid converter (no DOM dependencies).
   * Converts an RGBA image buffer into a binary occupancy GridMap via luminance thresholding
   * and block-area downsampling.
   */
  static fromRGBA(
    rgba: Uint8ClampedArray,
    srcWidth: number,
    srcHeight: number,
    targetWidth: number,
    targetHeight: number,
    luminanceThreshold = 155,
    inflationRadius = 0
  ): GridMap {
    const grid = new GridMap(targetWidth, targetHeight, inflationRadius);
    const updates: Array<[number, number]> = [];

    for (let gy = 0; gy < targetHeight; gy++) {
      const y0 = Math.floor((gy * srcHeight) / targetHeight);
      const y1 = Math.max(y0 + 1, Math.floor(((gy + 1) * srcHeight) / targetHeight));

      for (let gx = 0; gx < targetWidth; gx++) {
        const x0 = Math.floor((gx * srcWidth) / targetWidth);
        const x1 = Math.max(x0 + 1, Math.floor(((gx + 1) * srcWidth) / targetWidth));

        let darkCount = 0;
        let sampleCount = 0;

        for (let py = y0; py < y1; py++) {
          for (let px = x0; px < x1; px++) {
            const offset = (py * srcWidth + px) * 4;
            const r = rgba[offset];
            const g = rgba[offset + 1];
            const b = rgba[offset + 2];
            const a = rgba[offset + 3];
            // Treat transparent pixels as free space
            const lum = a < 32 ? 255 : 0.299 * r + 0.587 * g + 0.114 * b;
            if (lum < luminanceThreshold) {
              darkCount++;
            }
            sampleCount++;
          }
        }

        // Preserve thin architectural walls: if >= 25% of sampled block pixels are dark, mark wall
        if (sampleCount > 0 && darkCount / sampleCount >= 0.25) {
          updates.push([gy * targetWidth + gx, CELL_STATIC]);
        }
      }
    }

    grid.setCells(updates);
    return grid;
  }
}
