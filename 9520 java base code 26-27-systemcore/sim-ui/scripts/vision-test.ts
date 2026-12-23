// AprilTag camera check: kidnap the robot (move only the truth) and watch the
// simulated Mini PC cameras pull the robot code's estimate back to the truth.
//   node scripts/vision-test.ts [cameras on 1|0]
// Needs the robot sim running: ./gradlew simulateJava -Pheadless
import { NT4Client } from '../src/nt/nt4.ts';
const [on = '1'] = process.argv.slice(2);
const nt = new NT4Client('localhost', 'vision-test');
nt.subscribe(['/Sim/', '/MiniPCVision/'], true, 0.02);
const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));
await sleep(1500);
const seq = () => Date.now();
for (const k of ['wheelScalePct', 'slipCmPerSqrtM', 'gyroBiasDegPerMin', 'gyroScalePct']) nt.set(`/Sim/Control/drift/${k}`, 'double', 0);
nt.set('/Sim/Control/cam/minipc/enabled', 'double', Number(on));
nt.set('/Sim/Control/placeRobot', 'double[]', [seq(), 3.4, 4.0, 0], false);
await sleep(800);
nt.set('/Sim/Control/kidnap', 'double[]', [seq(), 3.0, 4.4, 0], false); // 0.57 m away, same heading
const err = () => ((nt.get('/Sim/Drift/state') as number[] | undefined) ?? [0, 0, 0])[2];
await sleep(300);
console.log(`after kidnap: localization error ${(err() * 100).toFixed(1)} cm, front camera sees ${(nt.get('/MiniPCVision/front/botpose') as number[] | undefined)?.[6] ?? 0} tags`);
for (let t = 1; t <= 4; t++) {
  await sleep(1000);
  console.log(`t=${t}s localization error ${(err() * 100).toFixed(1)} cm`);
}
const final = err();
console.log(`RESULT cameras=${on === '1' ? 'on' : 'off'} final localization error ${(final * 100).toFixed(1)} cm ${on === '1' ? (final < 0.1 ? '(corrected)' : '(NOT corrected)') : ''}`);
nt.close(); process.exit(0);
