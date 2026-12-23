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

// 8. Pattern symmetry breaking (K4 in K6: |Aut(K4)|=24, unique=C(6,4)=15, raw=360)
const k4Src = [], k4Dst = [], k6Src = [], k6Dst = [];
for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) if (i !== j) { k4Src.push(i); k4Dst.push(j); }
for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) if (i !== j) { k6Src.push(i); k6Dst.push(j); }
const k4Raw = vf3.solveSubgraph(
  { numNodes: 4, edgeSrc: k4Src, edgeDst: k4Dst },
  { numNodes: 6, edgeSrc: k6Src, edgeDst: k6Dst },
  { algorithm: "vf3l", maxSolutions: 0 }
);
const k4Sym = vf3.solveSubgraph(
  { numNodes: 4, edgeSrc: k4Src, edgeDst: k4Dst },
  { numNodes: 6, edgeSrc: k6Src, edgeDst: k6Dst },
  { algorithm: "vf3l", symmetryBreaking: true, maxSolutions: 0 }
);
assert.equal(k4Raw.count, 360);
assert.equal(k4Sym.autSize, 24);
assert.equal(k4Sym.count, 15);
assert.equal(k4Sym.count * k4Sym.autSize, k4Raw.count);

// 9. Node-Cover monomorphism counting & compact solutions (6-star in 31-node hub = 427,518,000)
const hubSrc = [], hubDst = [];
for (let i = 1; i <= 30; i++) { hubSrc.push(0); hubDst.push(i); }
const star6 = { numNodes: 7, edgeSrc: [0, 0, 0, 0, 0, 0], edgeDst: [1, 2, 3, 4, 5, 6] };
const ncRes = vf3.solveNodeCover(star6, { numNodes: 31, edgeSrc: hubSrc, edgeDst: hubDst });
assert.equal(ncRes.totalCount, 427518000);
assert.equal(ncRes.coverMatches, 1);
assert.equal(ncRes.coverSize, 1);
assert.equal(ncRes.indepSize, 6);
assert.equal(ncRes.compactSolutions.length, 1);
assert.equal(ncRes.compactSolutions[0].count, 427518000);

// 10. Exact MCSP and SNSP candidate validation
const mcsp = vf3.validateCandidates(triPattern, triTarget, { induced: true });
assert.deepEqual(mcsp.signalNodes, [0, 1, 2]);
assert.deepEqual(mcsp.candidates, [[0], [1], [2]]);
const snsp = vf3.validateCandidates(triPattern, triTarget, { induced: true, signalOnly: true });
assert.deepEqual(snsp.signalNodes, [0, 1, 2]);

// 11. Self-loop support when allowSelfLoops is true
const slPatt = { numNodes: 2, edgeSrc: [0, 0], edgeDst: [1, 0], edgeLabels: [1, 7] };
const slTarg = { numNodes: 3, edgeSrc: [0, 1, 0], edgeDst: [1, 2, 0], edgeLabels: [1, 1, 7] };
assert.equal(vf3.solveSubgraph(slPatt, slTarg, { algorithm: "vf3l", allowSelfLoops: true }).count, 1);
assert.equal(vf3.solveSubgraph({ numNodes: 2, edgeSrc: [0], edgeDst: [1], edgeLabels: [1] }, slTarg,
  { algorithm: "vf3l", induced: true, allowSelfLoops: true }).count, 1);

console.log("ALL WASM TESTS PASSED!");
