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
  /** True to preserve self-loops instead of ignoring them (default: false). */
  allowSelfLoops?: boolean;
  /** Break pattern automorphisms Aut(G1) to emit canonical unique embeddings only (uses vf3l, default: false). */
  symmetryBreaking?: boolean;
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
  /** Pattern automorphism group size |Aut(G1)| when symmetryBreaking is true (else 1). */
  autSize: number;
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

export interface NodeCoverOptions {
  undirected?: boolean;
  useEdgeLabels?: boolean;
  allowSelfLoops?: boolean;
  storeCompactSolutions?: boolean;
  maxCompactSolutions?: number;
  timeoutMs?: number;
}

export interface CompactSolution {
  count: number;
  coverMapping: [number, number][];
  leafCandidates: { patternNode: number; candidates: number[] }[];
}

export interface NodeCoverResult {
  totalCount: number;
  coverMatches: number;
  coverSize: number;
  indepSize: number;
  coverNodes: number[];
  indepNodes: number[];
  compactSolutions: CompactSolution[];
  truncated: boolean;
  timedOut: boolean;
  elapsedMs: number;
}

export interface ValidateOptions {
  induced?: boolean;
  undirected?: boolean;
  useEdgeLabels?: boolean;
  allowSelfLoops?: boolean;
  /** If true, solves SNSP (participating world nodes only) instead of full MCSP. */
  signalOnly?: boolean;
  timeoutMs?: number;
}

export interface ValidationResult {
  /** Exact MCSP: candidates[u] lists world nodes v where f(u)=v in some match (empty if signalOnly=true). */
  candidates: number[][];
  /** Exact SNSP: world nodes participating in at least one match. */
  signalNodes: number[];
  solverCalls: number;
  timedOut: boolean;
  elapsedMs: number;
}

export interface VF3WasmModule {
  solveSubgraph(
    pattern: GraphInput,
    target: GraphInput,
    options?: SolveOptions
  ): SolveResult;
  solveNodeCover(
    pattern: GraphInput,
    target: GraphInput,
    options?: NodeCoverOptions
  ): NodeCoverResult;
  validateCandidates(
    pattern: GraphInput,
    target: GraphInput,
    options?: ValidateOptions
  ): ValidationResult;
}

export default function createVF3Module(
  moduleArg?: Record<string, unknown>
): Promise<VF3WasmModule>;
