/**
 * Fixed-capacity Indexed Binary Min-Heap backed by Int32Array.
 * Supports O(log V) pushOrUpdate, remove, and pop with O(1) contains/peek
 * and built-in operation counting for algorithmic benchmarking.
 */
export class IndexedMinHeap {
  private readonly heap: Int32Array;
  private readonly pos: Int32Array;
  private _size = 0;
  private _ops = 0;
  private readonly compare: (a: number, b: number) => number;

  constructor(capacity: number, compare: (a: number, b: number) => number) {
    this.heap = new Int32Array(capacity);
    this.pos = new Int32Array(capacity).fill(-1);
    this.compare = compare;
  }

  get size(): number {
    return this._size;
  }

  get ops(): number {
    return this._ops;
  }

  resetOps(): void {
    this._ops = 0;
  }

  clear(): void {
    for (let i = 0; i < this._size; i++) {
      this.pos[this.heap[i]] = -1;
    }
    this._size = 0;
  }

  contains(id: number): boolean {
    return this.pos[id] !== -1;
  }

  peek(): number {
    return this._size > 0 ? this.heap[0] : -1;
  }

  pushOrUpdate(id: number): void {
    this._ops++;
    const existing = this.pos[id];
    if (existing === -1) {
      const i = this._size++;
      this.heap[i] = id;
      this.pos[id] = i;
      this.siftUp(i);
    } else {
      this.siftUp(existing);
      this.siftDown(this.pos[id]);
    }
  }

  remove(id: number): void {
    const i = this.pos[id];
    if (i === -1) return;
    this._ops++;
    const lastId = this.heap[--this._size];
    this.pos[id] = -1;
    if (i < this._size) {
      this.heap[i] = lastId;
      this.pos[lastId] = i;
      this.siftUp(i);
      this.siftDown(this.pos[lastId]);
    }
  }

  pop(): number {
    if (this._size === 0) return -1;
    const top = this.heap[0];
    this.remove(top);
    return top;
  }

  /**
   * Iterates over all elements currently in the heap without allocating.
   */
  forEach(cb: (id: number) => void): void {
    for (let i = 0; i < this._size; i++) {
      cb(this.heap[i]);
    }
  }

  get memoryBytesEstimate(): number {
    return this.heap.byteLength + this.pos.byteLength;
  }

  private swap(i: number, j: number): void {
    const idI = this.heap[i];
    const idJ = this.heap[j];
    this.heap[i] = idJ;
    this.heap[j] = idI;
    this.pos[idJ] = i;
    this.pos[idI] = j;
    this._ops++;
  }

  private siftUp(i: number): void {
    while (i > 0) {
      const parent = (i - 1) >> 1;
      this._ops++;
      if (this.compare(this.heap[i], this.heap[parent]) < 0) {
        this.swap(i, parent);
        i = parent;
      } else {
        break;
      }
    }
  }

  private siftDown(i: number): void {
    const size = this._size;
    while (true) {
      const left = (i << 1) + 1;
      if (left >= size) break;
      const right = left + 1;
      let smallest = left;
      if (right < size) {
        this._ops++;
        if (this.compare(this.heap[right], this.heap[left]) < 0) {
          smallest = right;
        }
      }
      this._ops++;
      if (this.compare(this.heap[smallest], this.heap[i]) < 0) {
        this.swap(i, smallest);
        i = smallest;
      } else {
        break;
      }
    }
  }
}
