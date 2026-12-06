// Entry point: node /bot/main.ts. Reads /input/<id>/cube.txt for every
// instance of the set and writes /output/<id>/solution.txt, a
// whitespace-separated move string in the half-turn metric. The output
// directory itself is never removed: only a stale solution.txt inside an
// instance directory is cleared before that instance is answered, and each
// instance directory is created as needed. No clock reads, no randomness:
// the search budgets by node count, so two runs on the same set write the
// same bytes.
import { mkdirSync, readdirSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { MOVE_NAMES, createSolver, parseFacelets } from './solver.ts';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const DEBUG = process.env.MAKEFUN_DEBUG === '1';

const solver = createSolver();
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const cube = parseFacelets(facelets);
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  const res = solver.solve(cube);
  const text = res === null ? '' : res.moves.map((m) => MOVE_NAMES[m]).join(' ');
  mkdirSync(join(O, id), { recursive: true });
  rmSync(join(O, id, 'solution.txt'), { force: true });
  writeFileSync(join(O, id, 'solution.txt'), text + '\n');
  if (DEBUG) {
    console.error(`${id}: ${res === null ? 'no solution' : `${res.moves.length} moves, ${res.nodes} nodes`}`);
  }
}
