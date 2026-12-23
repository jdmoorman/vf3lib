# vf3lib

A modernized, faster C++17 fork of [MiviaLab/vf3lib](https://github.com/MiviaLab/vf3lib) for exact **subgraph isomorphism** (node-induced) and **subgraph monomorphism** (edge-induced) on large, dense, or attributed graphs.

Compared to upstream `MiviaLab/vf3lib`, this fork fixes upstream memory leaks, thread-safety bugs, and edge-case crashes; replaces the internal graph storage and loader with a flat CSR representation for much faster loading and matching; removes legacy code; and adds edge-labeled CLI builds, self-loop support, pattern symmetry breaking, Node-Cover counting, exact candidate validation (MCSP/SNSP), an ASan/UBSan test suite, benchmarks, and a WebAssembly build.

## Binaries

- **`vf3l`** — Lightweight VF3 without look-ahead. Fastest default for most real-world, sparse, and attributed graphs.
- **`vf3`** — Full VF3 with 1-step terminal-set look-ahead. Best on dense or tightly constrained equal-size problems (e.g., CSPs/Sudoku).
- **`vf3p`** — Multi-threaded parallel VF3L for hard search trees.

## Quick Start

```bash
make all           # builds bin/vf3, bin/vf3l, bin/vf3p
make edge-labeled  # builds bin/vf3_el, bin/vf3l_el, bin/vf3p_el (edge-labeled graphs)
make test          # builds and runs the ASan/UBSan test suite
make bench         # builds and runs performance/regression benchmarks
```

### Example Usage

```bash
# Node-induced subgraph isomorphism
./bin/vf3l ./test/bvg1.sub.grf ./test/bvg1.grf

# Edge-induced subgraph monomorphism
./bin/vf3l ./test/bvg1.sub.grf ./test/bvg1.grf -e

# Parallel VF3P (4 threads, work-stealing local stack)
./bin/vf3p ./test/rand4.sub.grf ./test/rand4.grf -a 2 -t 4
```

Output format: `<solutions> <first_solution_sec> <total_sec>`.

### CLI Flags

| Flag | Description |
| :--- | :--- |
| `-e` | Edge-induced matching (monomorphism) instead of node-induced. |
| `-u` | Load graphs as undirected. |
| `-F` | Stop after the first match (`vf3` / `vf3l`). |
| `-s` | Print all solutions instead of only the count. |
| `-y` / `-U` | Pattern symmetry breaking (`-y` multiplies back by $\|\text{Aut}(G_1)\|$; `-U` counts unique embeddings). |
| `-C` | Node-Cover monomorphism counting (factorizes independent leaf nodes). |
| `-M` | Solve exact Minimal Candidate Sets (MCSP / SNSP) instead of enumerating all matches. |
| `-f <fmt>` | Input format: `vf` (default) or `edge`. |
| `-r <sec>` | Repeat matching until `<sec>` elapses and report average time (default: `1`). |
| `-v` | Verbose output (includes graph load time). |

**Additional `vf3p` flags:** `-t <threads>`, `-a <1|2>` (1 = global stack, 2 = local + global stack), `-c <cpu>` (starting CPU for pinning, `-1` disables), `-h <depth>` (global-stack depth limit), `-l <limit>` (local stack limit).

## WebAssembly

Requires [Emscripten](https://emscripten.org/) (`em++`):

```bash
bash wasm/build.sh
node wasm/test_wasm.mjs
```

Outputs `wasm/dist/vf3.mjs`, `wasm/dist/vf3.wasm`, and TypeScript declarations in `wasm/vf3.d.ts` supporting `vf3`/`vf3l`, node and edge labels, symmetry breaking, Node-Cover counting, MCSP/SNSP, solution/timeout caps, and search-tree tracing.

## VF Text Format

Lines starting with `#` and blank lines are ignored. Node IDs are `0..N-1`.

```text
# Number of nodes
3

# Node attributes: <node_id> <label>
0 27
1 42
2 13

# Outgoing edges per node: <out_degree>, then <src> <dst> [edge_label]
2
0 1 24
0 2 73
1
1 2 66
0
```

## References

Based on the original VF3 papers by Carletti, Foggia, Saggese, Vento, Ritrovato, and Vigilante:

1. V. Carletti et al., *Challenging the Time Complexity of Exact Subgraph Isomorphism for Huge and Dense Graphs with VF3*, IEEE TPAMI, 2018.
2. V. Carletti et al., *Introducing VF3: A New Algorithm for Subgraph Isomorphism*, GbRPR, 2017.
3. V. Carletti et al., *Comparing Performance of Graph Matching Algorithms on Huge Graphs*, Pattern Recognition Letters, 2018.
4. V. Carletti et al., *A Parallel Algorithm for Subgraph Isomorphism*, GbRPR, 2019.
