import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { fileURLToPath } from "node:url";
import { dirname, join } from "node:path";
import createVF3Module from "./dist/vf3.mjs";

const dir = dirname(fileURLToPath(import.meta.url));
const wasmBinary = await readFile(join(dir, "dist", "vf3.wasm"));
const vf3 = await createVF3Module({ wasmBinary });

// 1. Basic edge-labeled directed triangle match (VF3 and VF3L)
const triPattern = {
  numNodes: 3,
  nodeLabels: [0, 0, 0],
  edgeSrc: [0, 1, 2],
  edgeDst: [1, 2, 0],
  edgeLabels: [1, 2, 3],
};
const triTarget = {
  numNodes: 6,
  nodeLabels: [0, 0, 0, 0, 0, 0],
  edgeSrc: [0, 1, 2, 3, 4, 5],
  edgeDst: [1, 2, 0, 4, 5, 3],
  edgeLabels: [1, 2, 3, 1, 2, 9],
};

for (const algorithm of ["vf3", "vf3l"]) {
  const r = vf3.solveSubgraph(triPattern, triTarget, { algorithm, recordTrace: true });
  assert.equal(r.count, 1);
  assert.deepEqual(r.solutions, [[0, 1, 2]]);
  assert.equal(r.truncated, false);
  assert.equal(r.timedOut, false);
  assert.ok(Array.isArray(r.trace) && r.trace.length > 0);
}

// 2. Induced vs edge-induced (path 0->1->2 inside transitive triangle)
const path2 = { numNodes: 3, edgeSrc: [0, 1], edgeDst: [1, 2] };
const transTri = { numNodes: 3, edgeSrc: [0, 1, 0], edgeDst: [1, 2, 2] };
assert.equal(vf3.solveSubgraph(path2, transTri, { induced: true }).count, 0);
assert.equal(vf3.solveSubgraph(path2, transTri, { induced: false }).count, 1);

// 3. Disconnected pattern (VF3NodeSorter regression)
const disc = { numNodes: 4, edgeSrc: [0, 2], edgeDst: [1, 3] };
const discTarg = { numNodes: 4, edgeSrc: [0, 2], edgeDst: [1, 3] };
assert.equal(vf3.solveSubgraph(disc, discTarg, { algorithm: "vf3l" }).count, 2);

// 4. Unseen pattern node label (NodeClassifier regression)
const unseenPatt = { numNodes: 2, nodeLabels: [10, 999], edgeSrc: [0], edgeDst: [1] };
const smallTarg = { numNodes: 2, nodeLabels: [10, 11], edgeSrc: [0], edgeDst: [1] };
assert.equal(vf3.solveSubgraph(unseenPatt, smallTarg).count, 0);

// 5. Solution cap truncation (K3 in K5 = 60 matches, capped at 7)
const k3Src = [], k3Dst = [], k5Src = [], k5Dst = [];
for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) if (i !== j) { k3Src.push(i); k3Dst.push(j); }
for (let i = 0; i < 5; i++) for (let j = 0; j < 5; j++) if (i !== j) { k5Src.push(i); k5Dst.push(j); }
const capped = vf3.solveSubgraph(
  { numNodes: 3, edgeSrc: k3Src, edgeDst: k3Dst },
  { numNodes: 5, edgeSrc: k5Src, edgeDst: k5Dst },
  { maxSolutions: 7 }
);
assert.equal(capped.count, 7);
assert.equal(capped.truncated, true);

// 6. Bad input throws cleanly instead of killing WASM runtime
assert.throws(() => {
  vf3.solveSubgraph({ numNodes: 2, edgeSrc: [0], edgeDst: [99] }, smallTarg);
});

// 7. Module remains healthy after caught exception
assert.equal(vf3.solveSubgraph(triPattern, triTarget).count, 1);

console.log("ALL WASM TESTS PASSED!");
