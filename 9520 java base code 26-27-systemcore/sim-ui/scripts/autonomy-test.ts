// Depth-camera autonomy check: sets up a test world (a lone piece, a cluster behind two
// robots), plays "Collect Game Pieces (vision)" and reports pieces collected,
// collisions and the closest approach to another robot.
//   node scripts/autonomy-test.ts [moving 0|1] [scenario 1] [name] [fuel physics 0|1]
// Needs the robot sim running: ./gradlew simulateJava -Pheadless
import { NT4Client } from '../src/nt/nt4.ts';
const [moving = '0', scenario = '1', name = 'Collect Game Pieces (vision)', fuel = '1'] = process.argv.slice(2);
const nt = new NT4Client('localhost', 'autonomy-test');
nt.subscribe(['/Sim/', '/Autonomy/', '/JetsonVision/depth/'], true, 0.02);
const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));
await sleep(1500);
const seq = () => Date.now();
// Ideal drift (wheel slip etc.) so the result is about avoidance, not localization.
for (const k of ['wheelScalePct', 'slipCmPerSqrtM', 'gyroBiasDegPerMin', 'gyroScalePct']) nt.set(`/Sim/Control/drift/${k}`, 'double', 0);
nt.set('/Sim/Control/world/moving', 'double', Number(moving));
nt.set('/Sim/Control/world/pickup', 'double', 1);
// FUEL physics (balls roll and get pushed). Turning it on stages the match FUEL; the scenario clears it.
nt.set('/Sim/Control/world/fuel', 'double', Number(fuel));
await sleep(100);
// The scenario also places the robot (scenario 1: neutral zone, facing +X).
nt.set('/Sim/Control/world/scenario', 'double[]', [seq(), Number(scenario)], false);
await sleep(300);
nt.set('/Sim/Control/run/name', 'string', name);
await sleep(200);
nt.set('/Sim/Control/play', 'double[]', [seq(), 2, 0, 0, 0, 0], false);
const g = (t: string) => nt.get(t) as any;
let lastPrint = -1, sawRunning = false, maxRisk = 0, maxObsSpeed = 0, lastCollisions = 0;
const t0 = Date.now();
while (Date.now() - t0 < 28000) {
  await sleep(20);
  const st = g('/Sim/Run/state');
  if (st === 'running') sawRunning = true;
  const av = g('/Autonomy/avoidance') as number[] | undefined;
  if (av?.length) maxRisk = Math.max(maxRisk, av[5]);
  const ob = (g('/Autonomy/obstacles') as number[] | undefined) ?? [];
  for (let i = 0; i + 9 <= ob.length; i += 9) maxObsSpeed = Math.max(maxObsSpeed, Math.hypot(ob[i + 5], ob[i + 6]));
  const el = g('/Sim/Run/elapsed') ?? 0;
  const st2 = (g('/Sim/World/stats') as number[] | undefined) ?? [];
  if ((st2[1] ?? 0) > lastCollisions) {
    // Where it happened: our robot (truth, speed), the other robots, what the camera / code saw.
    lastCollisions = st2[1];
    const tr = (g('/Sim/TruthEstimate') as number[]).slice(0, 3), sp = g('/Sim/Speeds') as number[];
    const wo = (g('/Sim/World/obstacles') as number[]) ?? [];
    const others = [];
    for (let i = 0; i + 6 <= wo.length; i += 6) others.push(`[${wo[i].toFixed(2)},${wo[i + 1].toFixed(2)}]`);
    const ob = (g('/Autonomy/obstacles') as number[] | undefined) ?? [];
    const seen = [];
    for (let i = 0; i + 9 <= ob.length; i += 9) seen.push(`[${ob[i].toFixed(2)},${ob[i + 1].toFixed(2)} v=${ob[i + 5].toFixed(1)},${ob[i + 6].toFixed(1)} p=${ob[i + 7].toFixed(2)}]`);
    console.log(`  COLLISION t=${el.toFixed(2)} state=${g('/Autonomy/state')} us=[${tr.map((x) => x.toFixed(2))}] robotSpeed=[${sp.map((x) => x.toFixed(2))}] others=${others.join(' ')} seen=${seen.join(' ') || 'none'}`);
  }
  if (st === 'running' && Math.floor(el * 2) !== lastPrint) {
    lastPrint = Math.floor(el * 2);
    const tr = (g('/Sim/TruthEstimate') as number[] | undefined)?.slice(0, 3) ?? [];
    const stats = g('/Sim/World/stats') ?? [];
    const tgt = g('/Autonomy/target') as number[] | undefined;
    const obs = (g('/Autonomy/obstacles') as number[] | undefined) ?? [];
    const pcs = (g('/Autonomy/pieces') as number[] | undefined) ?? [];
    console.log(`t=${el.toFixed(1).padStart(4)}s ${String(g('/Autonomy/state')).padEnd(7)} truth=[${tr.map((x) => x.toFixed(2))}]`
      + ` known=${pcs.length / 3} obstacles=${obs.length / 9} target=${tgt?.length ? `[${tgt[0].toFixed(1)},${tgt[1].toFixed(1)}] dens=${tgt[4].toFixed(1)}` : '—'}`
      + (av?.length ? ` risk ${av[4].toFixed(2)}→${av[5].toFixed(2)} defl=${av[6].toFixed(0)}° k=${av[7].toFixed(2)}` : '')
      + ` collected=${stats[0]} collisions=${stats[1]}`);
  }
  if (sawRunning && st === 'finished') break;
}
const stats = g('/Sim/World/stats') ?? [];
console.log(`state=${g('/Sim/Run/state')} error="${g('/Sim/Run/error')}"`);
console.log(`RESULT collected=${stats[0]} collisions=${stats[1]} minClearance=${(stats[3] ?? -1).toFixed(2)} m maxChosenRisk=${maxRisk.toFixed(2)} maxObstacleSpeedSeen=${maxObsSpeed.toFixed(2)} m/s`);
nt.close(); process.exit(0);
