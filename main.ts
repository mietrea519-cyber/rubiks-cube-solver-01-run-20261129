// Rubik's cube solver entry: Kociemba two-phase search (see solver.mjs).
// Reads /input/<id>/cube.txt, writes /output/<id>/solution.txt for each id.
// Deterministic: every search budgets by node counts, never the wall clock.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { initTables, solveCube, solveCubeBest, moveName } from './solver.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

initTables();
for (const id of readdirSync(I).sort()) {
  let moves = null;
  try {
    const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    moves = solveCubeBest(facelets);
    if (moves === null) {
      // Essentially unreachable for a valid cube: every one of the twelve
      // searches would have had to exhaust its budget without finding a
      // solution. Retry once, one axis, one large budget, rather than
      // leaving the instance unsolved.
      moves = solveCube(facelets, 50000000);
    }
  } catch {
    moves = null;
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
}
