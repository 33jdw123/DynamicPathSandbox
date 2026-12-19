import type { AlgorithmId, IPathPlanner } from '../core/types';
import { AStarPlanner } from './astar';
import { DijkstraPlanner } from './dijkstra';
import { DStarLitePlanner } from './dstar_lite';
import { JPSPlanner } from './jps';
import { RRTStarPlanner } from './rrt_star';

export { AStarPlanner } from './astar';
export { DijkstraPlanner } from './dijkstra';
export { DStarLitePlanner } from './dstar_lite';
export { JPSPlanner } from './jps';
export { RRTStarPlanner } from './rrt_star';
export {
  computeEuclideanPathLength,
  hasLineOfSight,
  smoothPath,
} from './smoothing';

export function createPlanner(id: AlgorithmId): IPathPlanner {
  switch (id) {
    case 'dijkstra':
      return new DijkstraPlanner();
    case 'astar':
      return new AStarPlanner('astar');
    case 'jps':
      return new JPSPlanner();
    case 'dstar_lite':
      return new DStarLitePlanner();
    case 'rrt_star':
      return new RRTStarPlanner();
  }
}

export const ALGORITHM_LIST: ReadonlyArray<{ id: AlgorithmId; label: string }> = [
  { id: 'dijkstra', label: 'Dijkstra (基准)' },
  { id: 'astar', label: 'A* (全量重算)' },
  { id: 'jps', label: 'JPS (跳点搜索)' },
  { id: 'dstar_lite', label: 'D* Lite (增量重规划)' },
  { id: 'rrt_star', label: 'RRT* + KD-Tree (连续采样)' },
];
