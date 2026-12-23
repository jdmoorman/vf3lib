export interface GraphInput {
  numNodes: number;
  /** Optional integer node labels of length numNodes (defaults to all 0s). */
  nodeLabels?: number[] | Int32Array;
  /** Source vertex IDs (0-indexed, < numNodes). */
  edgeSrc: number[] | Uint32Array;
  /** Target vertex IDs (0-indexed, < numNodes). */
  edgeDst: number[] | Uint32Array;
  /** Optional integer edge labels matching edgeSrc/edgeDst length (defaults to all 0s). */
  edgeLabels?: number[] | Int32Array;
}

export interface SolveOptions {
  /** Solver variant: "vf3" (full lookahead, default) or "vf3l" (lightweight). */
  algorithm?: "vf3" | "vf3l";
  /** True for node-induced subgraph isomorphism (default); false for edge-induced / monomorphism. */
  induced?: boolean;
  /** True to mirror edges in both directions (default: false). */
  undirected?: boolean;
  /** True to compare edgeLabels (default: true). */
  useEdgeLabels?: boolean;
  /** Maximum solutions to collect before stopping (default: 1000; 0 = unlimited). */
  maxSolutions?: number;
  /** Soft wall-clock timeout in milliseconds (default: 5000; 0 = unlimited). */
  timeoutMs?: number;
  /** Record step-by-step backtracking trace for visualization (default: false). */
  recordTrace?: boolean;
  /** Maximum trace events to retain when recordTrace is true (default: 2000). */
  maxTraceSteps?: number;
}

/** 0 = try, 1 = feasible/add, 2 = prune, 3 = goal, 4 = dead */
export type TraceAction = 0 | 1 | 2 | 3 | 4;

export interface TraceStep {
  action: TraceAction;
  depth: number;
  patternNode: number;
  targetNode: number;
}

export interface SolveResult {
  count: number;
  statesVisited: number;
  truncated: boolean;
  timedOut: boolean;
  fastCheckPassed: boolean;
  elapsedMs: number;
  /** VF3's computed matching order of pattern vertex IDs. */
  patternOrder: number[];
  /** Each entry maps patternNodeIndex -> targetNodeId. */
  solutions: number[][];
  trace?: TraceStep[];
  traceTruncated?: boolean;
}

export interface VF3WasmModule {
  solveSubgraph(
    pattern: GraphInput,
    target: GraphInput,
    options?: SolveOptions
  ): SolveResult;
}

export default function createVF3Module(
  moduleArg?: Record<string, unknown>
): Promise<VF3WasmModule>;
