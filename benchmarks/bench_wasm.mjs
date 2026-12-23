import { readFile } from "node:fs/promises";
import { performance } from "node:perf_hooks";
import { fileURLToPath } from "node:url";
import { dirname, join } from "node:path";
import createVF3Module from "../wasm/dist/vf3.mjs";

const dir = dirname(fileURLToPath(import.meta.url));
const root = join(dir, "..");
const wasmBinary = await readFile(join(root, "wasm", "dist", "vf3.wasm"));
const vf3 = await createVF3Module({ wasmBinary });

function parseGrf(text) {
  const tokens = text
    .split(/\r?\n/)
    .filter((l) => l.trim().length > 0 && !l.trim().startsWith("#"))
    .join(" ")
    .trim()
    .split(/\s+/)
    .map(Number);
  let idx = 0;
  const numNodes = tokens[idx++];
  const nodeLabels = new Int32Array(numNodes);
  for (let i = 0; i < numNodes; i++) {
    const id = tokens[idx++];
    nodeLabels[id] = tokens[idx++];
  }
  const edgeSrc = [];
  const edgeDst = [];
  for (let i = 0; i < numNodes; i++) {
    const deg = tokens[idx++];
    for (let j = 0; j < deg; j++) {
      edgeSrc.push(tokens[idx++]);
      edgeDst.push(tokens[idx++]);
    }
  }
  return {
    numNodes,
    nodeLabels,
    edgeSrc: Uint32Array.from(edgeSrc),
    edgeDst: Uint32Array.from(edgeDst),
  };
}

function makeClique(n) {
  const edgeSrc = [];
  const edgeDst = [];
  for (let i = 0; i < n; i++) {
    for (let j = 0; j < n; j++) {
      if (i !== j) {
        edgeSrc.push(i);
        edgeDst.push(j);
      }
    }
  }
  return {
    numNodes: n,
    nodeLabels: new Int32Array(n),
    edgeSrc: Uint32Array.from(edgeSrc),
    edgeDst: Uint32Array.from(edgeDst),
  };
}

function bench(name, fn, runs = 5) {
  fn(); // warmup
  const samples = [];
  let last;
  for (let i = 0; i < runs; i++) {
    const t0 = performance.now();
    last = fn();
    samples.push(performance.now() - t0);
  }
  samples.sort((a, b) => a - b);
  const med = samples[Math.floor(samples.length / 2)];
  console.log(`${name.padEnd(32)} count=${String(last.count).padStart(6)}  median=${med.toFixed(3).padStart(9)} ms`);
}

const b03p = parseGrf(await readFile(join(root, "test/si2_b03_m400_37.sub.grf"), "utf8"));
const b03t = parseGrf(await readFile(join(root, "test/si2_b03_m400_37.grf"), "utf8"));
const b06p = parseGrf(await readFile(join(root, "test/si2_b06m_m400_96.sub.grf"), "utf8"));
const b06t = parseGrf(await readFile(join(root, "test/si2_b06m_m400_96.grf"), "utf8"));
const r4p = parseGrf(await readFile(join(root, "test/rand4.sub.grf"), "utf8"));
const r4t = parseGrf(await readFile(join(root, "test/rand4.grf"), "utf8"));
const k4 = makeClique(4);
const k10 = makeClique(10);

for (const alg of ["vf3", "vf3l"]) {
  const opts = { algorithm: alg, useEdgeLabels: false, maxSolutions: 0, timeoutMs: 0 };
  bench(`wasm/si2_b03_m400_37/${alg}`, () => vf3.solveSubgraph(b03p, b03t, opts), 7);
  bench(`wasm/si2_b06m_m400_96/${alg}`, () => vf3.solveSubgraph(b06p, b06t, opts), 5);
  bench(`wasm/rand4/${alg}`, () => vf3.solveSubgraph(r4p, r4t, opts), 3);
  bench(`wasm/k4_in_k10/${alg}`, () => vf3.solveSubgraph(k4, k10, opts), 5);
}
