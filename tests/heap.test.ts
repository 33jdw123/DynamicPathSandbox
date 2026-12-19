import { describe, expect, it } from 'vitest';
import { IndexedMinHeap } from '../src/core/heap';

function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

describe('IndexedMinHeap', () => {
  it('matches a brute-force reference across 5,000 random push/update/remove/pop ops', () => {
    const capacity = 256;
    const keys = new Float64Array(capacity).fill(Infinity);
    const rng = mulberry32(20261213);

    const compare = (a: number, b: number): number => {
      const diff = keys[a] - keys[b];
      if (Math.abs(diff) > 1e-12) return diff;
      return a - b;
    };

    const heap = new IndexedMinHeap(capacity, compare);
    const ref = new Set<number>();

    const refPeek = (): number => {
      if (ref.size === 0) return -1;
      let best = -1;
      for (const id of ref) {
        if (best === -1 || compare(id, best) < 0) {
          best = id;
        }
      }
      return best;
    };

    for (let step = 0; step < 5000; step++) {
      const r = rng();
      if (r < 0.45) {
        // push or update priority
        const id = Math.floor(rng() * capacity);
        keys[id] = Math.floor(rng() * 1000) / 10;
        heap.pushOrUpdate(id);
        ref.add(id);
      } else if (r < 0.72) {
        // remove specific element
        const id = Math.floor(rng() * capacity);
        heap.remove(id);
        ref.delete(id);
      } else if (r < 0.96) {
        // pop min
        const expected = refPeek();
        const actual = heap.pop();
        expect(actual).toBe(expected);
        if (expected !== -1) ref.delete(expected);
      } else {
        // clear
        heap.clear();
        ref.clear();
      }

      expect(heap.size).toBe(ref.size);
      expect(heap.peek()).toBe(refPeek());
    }

    // Drain remaining
    while (ref.size > 0) {
      const expected = refPeek();
      expect(heap.pop()).toBe(expected);
      ref.delete(expected);
    }
    expect(heap.size).toBe(0);
    expect(heap.pop()).toBe(-1);
    expect(heap.ops).toBeGreaterThan(0);
  });
});
