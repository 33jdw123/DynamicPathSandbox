export interface NNResult {
  id: number;
  distSq: number;
}

export interface INearestIndex2D {
  readonly size: number;
  nodeVisits: number;
  clear(): void;
  insert(id: number, x: number, y: number): void;
  nearest(x: number, y: number): NNResult | null;
  radiusSearch(x: number, y: number, radius: number, outIds: number[]): number;
}

interface KDNode {
  id: number;
  x: number;
  y: number;
  axis: 0 | 1; // 0 = split X, 1 = split Y
  left: KDNode | null;
  right: KDNode | null;
}

/**
 * Dynamic 2D KD-Tree supporting O(log N) average-case nearest-neighbor and
 * radius queries for continuous-space RRT* sampling planners.
 * Zero DOM dependencies; tracks `nodeVisits` for empirical speedup analysis.
 */
export class KDTree2D implements INearestIndex2D {
  private root: KDNode | null = null;
  private _size = 0;
  nodeVisits = 0;

  get size(): number {
    return this._size;
  }

  clear(): void {
    this.root = null;
    this._size = 0;
    this.nodeVisits = 0;
  }

  insert(id: number, x: number, y: number): void {
    this._size++;
    if (!this.root) {
      this.root = { id, x, y, axis: 0, left: null, right: null };
      return;
    }

    let cur = this.root;
    while (true) {
      const goLeft = cur.axis === 0 ? x < cur.x : y < cur.y;
      if (goLeft) {
        if (!cur.left) {
          cur.left = {
            id,
            x,
            y,
            axis: cur.axis === 0 ? 1 : 0,
            left: null,
            right: null,
          };
          return;
        }
        cur = cur.left;
      } else {
        if (!cur.right) {
          cur.right = {
            id,
            x,
            y,
            axis: cur.axis === 0 ? 1 : 0,
            left: null,
            right: null,
          };
          return;
        }
        cur = cur.right;
      }
    }
  }

  nearest(x: number, y: number): NNResult | null {
    if (!this.root) return null;
    let bestId = this.root.id;
    let bestDistSq = Infinity;

    const search = (node: KDNode | null): void => {
      if (!node) return;
      this.nodeVisits++;

      const dx = x - node.x;
      const dy = y - node.y;
      const dSq = dx * dx + dy * dy;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestId = node.id;
      }

      const diff = node.axis === 0 ? dx : dy;
      const near = diff < 0 ? node.left : node.right;
      const far = diff < 0 ? node.right : node.left;

      search(near);
      if (diff * diff < bestDistSq) {
        search(far);
      }
    };

    search(this.root);
    return { id: bestId, distSq: bestDistSq };
  }

  radiusSearch(x: number, y: number, radius: number, outIds: number[]): number {
    outIds.length = 0;
    if (!this.root) return 0;
    const rSq = radius * radius;

    const search = (node: KDNode | null): void => {
      if (!node) return;
      this.nodeVisits++;

      const dx = x - node.x;
      const dy = y - node.y;
      if (dx * dx + dy * dy <= rSq) {
        outIds.push(node.id);
      }

      const diff = node.axis === 0 ? dx : dy;
      if (diff < 0) {
        search(node.left);
        if (diff * diff <= rSq) search(node.right);
      } else {
        search(node.right);
        if (diff * diff <= rSq) search(node.left);
      }
    };

    search(this.root);
    return outIds.length;
  }

  get memoryBytesEstimate(): number {
    // ~48 bytes per KDNode in V8
    return this._size * 48;
  }
}

/**
 * O(N) Brute-Force 2D nearest-neighbor & radius search baseline
 * for KDTree2D oracle testing and speedup benchmarking.
 */
export class BruteForceNN2D implements INearestIndex2D {
  private readonly ids: number[] = [];
  private readonly xs: number[] = [];
  private readonly ys: number[] = [];
  nodeVisits = 0;

  get size(): number {
    return this.ids.length;
  }

  clear(): void {
    this.ids.length = 0;
    this.xs.length = 0;
    this.ys.length = 0;
    this.nodeVisits = 0;
  }

  insert(id: number, x: number, y: number): void {
    this.ids.push(id);
    this.xs.push(x);
    this.ys.push(y);
  }

  nearest(x: number, y: number): NNResult | null {
    if (this.ids.length === 0) return null;
    let bestId = this.ids[0];
    let bestDistSq = Infinity;
    for (let i = 0; i < this.ids.length; i++) {
      this.nodeVisits++;
      const dx = x - this.xs[i];
      const dy = y - this.ys[i];
      const dSq = dx * dx + dy * dy;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestId = this.ids[i];
      }
    }
    return { id: bestId, distSq: bestDistSq };
  }

  radiusSearch(x: number, y: number, radius: number, outIds: number[]): number {
    outIds.length = 0;
    const rSq = radius * radius;
    for (let i = 0; i < this.ids.length; i++) {
      this.nodeVisits++;
      const dx = x - this.xs[i];
      const dy = y - this.ys[i];
      if (dx * dx + dy * dy <= rSq) {
        outIds.push(this.ids[i]);
      }
    }
    return outIds.length;
  }
}
