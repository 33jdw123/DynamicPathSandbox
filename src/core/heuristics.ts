import type { HeuristicType } from './types';

export const SQRT2 = Math.SQRT2;
export const SQRT2_MINUS_1 = Math.SQRT2 - 1;
export const TIE_BREAKING_FACTOR = 1 + 1e-4;

export type HeuristicFn = (x1: number, y1: number, x2: number, y2: number) => number;

export function octileDistance(dx: number, dy: number): number {
  const adx = dx < 0 ? -dx : dx;
  const ady = dy < 0 ? -dy : dy;
  return adx > ady ? adx + SQRT2_MINUS_1 * ady : ady + SQRT2_MINUS_1 * adx;
}

export function euclideanDistance(dx: number, dy: number): number {
  return Math.hypot(dx, dy);
}

export function manhattanDistance(dx: number, dy: number): number {
  return (dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy);
}

export function getHeuristicFn(
  type: HeuristicType = 'octile',
  tieBreaking = false
): HeuristicFn {
  const scale = tieBreaking ? TIE_BREAKING_FACTOR : 1;

  if (type === 'manhattan') {
    return (x1, y1, x2, y2) => manhattanDistance(x1 - x2, y1 - y2) * scale;
  }
  if (type === 'euclidean') {
    return (x1, y1, x2, y2) => euclideanDistance(x1 - x2, y1 - y2) * scale;
  }
  return (x1, y1, x2, y2) => octileDistance(x1 - x2, y1 - y2) * scale;
}
