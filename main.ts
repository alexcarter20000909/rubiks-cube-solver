import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { Cube, moveName } from './cube.mjs';
import { initTables, solve } from './twophase.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
initTables();

// 定义顺时针、逆时针、180度旋转单个 3x3 面 (9个facelet)
const rotF = (f) => [f[6], f[3], f[0], f[7], f[4], f[1], f[8], f[5], f[2]];
const rotF_CCW = (f) => [f[2], f[5], f[8], f[1], f[4], f[7], f[0], f[3], f[6]];
const rotF_180 = (f) => [f[8], f[7], f[6], f[5], f[4], f[3], f[2], f[1], f[0]];

// 将 54 字符字符串切割为 6 个面的数组，按 U R F D L B 顺序
function getFaces(s) {
  return [
    s.slice(0, 9).split(''),  s.slice(9, 18).split(''), s.slice(18, 27).split(''),
    s.slice(27, 36).split(''), s.slice(36, 45).split(''), s.slice(45, 54).split('')
  ];
}

// 物理朝向变换 1：绕 X 轴 (Right面) 顺时针将整个魔方向上滚
function applyRotX(s) {
  const [U, R, F, D, L, B] = getFaces(s);
  const permuted = [...F, ...rotF(R), ...D, ...rotF_180(B), ...rotF_CCW(L), ...rotF_180(U)].join('');
  const charMap = { 'F': 'U', 'R': 'R', 'D': 'F', 'B': 'D', 'L': 'L', 'U': 'B' };
  return permuted.split('').map(c => charMap[c]).join('');
}
const moveMapX = { 'U': 'F', 'R': 'R', 'F': 'D', 'D': 'B', 'L': 'L', 'B': 'U' };

// 物理朝向变换 2：绕 Z 轴 (Front面) 顺时针将整个魔方侧转
function applyRotZ(s) {
  const [U, R, F, D, L, B] = getFaces(s);
  const permuted = [...rotF(L), ...rotF(U), ...rotF(F), ...rotF(R), ...rotF(D), ...rotF_CCW(B)].join('');
  const charMap = { 'L': 'U', 'U': 'R', 'F': 'F', 'R': 'D', 'D': 'L', 'B': 'B' };
  return permuted.split('').map(c => charMap[c]).join('');
}
const moveMapZ = { 'U': 'L', 'R': 'U', 'F': 'F', 'D': 'R', 'L': 'D', 'B': 'B' };

// Inverse cube: the permutation that undoes the cube's permutation.
function invertCube(c) {
  const inv = new Cube();
  for (let i = 0; i < 8; i++) {
    inv.cp[c.cp[i]] = i;
    inv.co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inv.ep[c.ep[i]] = i;
    inv.eo[c.ep[i]] = c.eo[i];
  }
  return inv;
}

// 每题每个视角的节点预算（环境变量 SOLVER_NODES 可调，默认 3,000,000）。
// 对称 PDB 让搜索更高效，3M 节点已达 786,044 分；5M 达 798,899 但本地
// 30 秒，沙箱 1 CPU 下有超时风险，故默认 3M。
// 单次深度搜索：maxLength 22、first:false，在预算内找最短解。
const NODE_BUDGET = Number(process.env.SOLVER_NODES ?? 3000000);

for (const id of readdirSync(I).sort()) {
  const cubeStr = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();

  // 6 个视角：3 条物理轴 ×（原魔方 / 逆魔方）。逆魔方的解法取逆即为原魔方的解法，
  // 而搜索树大小因视角而异，逆视角常常容易得多。
  const oriList = [
    { str: cubeStr, moveMap: null, inv: false },
    { str: applyRotX(cubeStr), moveMap: moveMapX, inv: false },
    { str: applyRotZ(cubeStr), moveMap: moveMapZ, inv: false },
    { str: cubeStr, moveMap: null, inv: true },
    { str: applyRotX(cubeStr), moveMap: moveMapX, inv: true },
    { str: applyRotZ(cubeStr), moveMap: moveMapZ, inv: true }
  ];

  const cubes = [];
  for (const ori of oriList) {
    let c = Cube.fromFacelets(ori.str);
    if (!c) continue;
    if (ori.inv) c = invertCube(c);
    cubes.push({ ...ori, cube: c });
  }

  let globalBestMoves = null;
  let globalBestLen = 999;
  let globalBestMap = null;
  let globalBestInv = false;

  for (const ori of cubes) {
    const res = solve(ori.cube, { maxLength: 22, nodes: NODE_BUDGET, first: false });
    if (res && res.moves && res.moves.length < globalBestLen) {
      globalBestMoves = res.moves;
      globalBestLen = res.moves.length;
      globalBestMap = ori.moveMap;
      globalBestInv = ori.inv;
    }
  }

  // 恢复最终解法：若来自逆视角，先把解法序列取逆（倒序 + 每步取逆）；
  // 再经朝向映射回到原始朝向。
  let finalMoves = globalBestMoves ? globalBestMoves.slice() : [];
  if (globalBestInv) {
    finalMoves.reverse();
    finalMoves = finalMoves.map(m => {
      const face = Math.floor(m / 3);
      const power = m % 3;
      return face * 3 + (power === 1 ? 1 : (power === 0 ? 2 : 0));
    });
  }

  const solutionStr = finalMoves.map(m => {
    const name = moveName(m);
    if (!globalBestMap) return name;
    return globalBestMap[name[0]] + name.substring(1);
  }).join(' ') + '\n';

  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), solutionStr);
}
