// The sim world for the depth-camera autonomy: game pieces (FUEL, FieldFuel.java)
// and other robots (SimWorldObjects.java), plus what the robot code's autonomy is doing.
import { useEffect, useState } from 'react';
import { sendAction, setSetting, useNT } from '../../nt/store';
import { load, save } from '../../util/storage';

export type WorldTool = 'piece' | 'obstacle';

interface Props {
  tool: WorldTool | null;
  setTool: (t: WorldTool | null) => void;
}

export function WorldPanel({ tool, setTool }: Props) {
  const stats = useNT<number[]>('/Sim/World/stats', [0, 0, 0, -1]); // {collected, collisions, inContact, minClearance}
  const pieces = useNT<number[]>('/Sim/World/pieces', []);
  const others = useNT<number[]>('/Sim/World/obstacles', []);
  const state = useNT<string>('/Autonomy/state', '—');
  const avoid = useNT<number[]>('/Autonomy/avoidance', []);
  const known = useNT<number[]>('/Autonomy/obstacles', []);
  const fuelState = useNT<number[]>('/Sim/World/fuel', [0, 0, 0, 0]); // {on, onFloor, blueChute, redChute}
  const [fuel, setFuel] = useState<boolean>(() => load('worldFuel', true));
  useEffect(() => { save('worldFuel', fuel); setSetting('world/fuel', fuel ? 1 : 0); }, [fuel]);
  const [moving, setMoving] = useState<boolean>(() => load('worldMoving', false));
  const [pickup, setPickup] = useState<boolean>(() => load('worldPickup', true));
  const [count, setCount] = useState<number>(() => load('worldCount', 24));
  const [clusters, setClusters] = useState<number>(() => load('worldClusters', 4));
  useEffect(() => { save('worldMoving', moving); setSetting('world/moving', moving ? 1 : 0); }, [moving]);
  useEffect(() => { save('worldPickup', pickup); setSetting('world/pickup', pickup ? 1 : 0); }, [pickup]);
  useEffect(() => save('worldCount', count), [count]);
  useEffect(() => save('worldClusters', clusters), [clusters]);

  let maxRisk = 0;
  for (let i = 7; i < known.length; i += 9) maxRisk = Math.max(maxRisk, known[i]);

  return (
    <section className="panel">
      <h3>Game pieces (FUEL) &amp; other robots</h3>
      <label className="toggle" title="On: the 504 match FUEL is staged (408 in the NEUTRAL ZONE, 24 in each DEPOT and OUTPOST CHUTE) and every ball rolls, bounces off the HUBs / TOWERs / walls and is pushed by the robots' bumpers. Off: the field is cleared and pieces you add lie still (robots drive through them). No shooter or intake is simulated.">
        <input type="checkbox" checked={fuel} onChange={(e) => setFuel(e.target.checked)} /> FUEL sim (match staging + physics)</label>
      <div className="row-buttons">
        <button onClick={() => sendAction('world/restageFuel')} disabled={!fuel} title="Put the 504 match FUEL back where the field crew stages it (clears the floor first)">Restage FUEL</button>
        <button onClick={() => sendAction('world/releaseChute', [0])} disabled={!fuel || fuelState[2] <= 0} title="The blue human player opens the OUTPOST CHUTE: its FUEL rolls onto the field">Blue chute ({fuelState[2]})</button>
        <button onClick={() => sendAction('world/releaseChute', [1])} disabled={!fuel || fuelState[3] <= 0} title="The red human player opens the OUTPOST CHUTE">Red chute ({fuelState[3]})</button>
      </div>
      <p className="muted tiny">Only the depth camera sees these. Play <b>Collect Game Pieces (vision)</b>: it goes for the densest cluster, plans around robots it has seen and steers around anything in the way.</p>
      <div className="row-buttons">
        <button onClick={() => { sendAction('world/scenario', [1]); }} title="Clears the floor (match FUEL too), places the robot in the neutral zone with a lone piece nearby and a cluster of 6 behind two robots. Then Play “Collect Game Pieces (vision)”.">Test setup</button>
        <button onClick={() => sendAction('world/scatter', [count, clusters])}>Scatter pieces</button>
        <button onClick={() => sendAction('world/clearPieces')} title="Removes every ball from the floor and the CHUTEs">Clear pieces</button>
      </div>
      <label className="slider"><span className="slider-label">Pieces</span>
        <input type="range" min={4} max={60} step={1} value={count} onChange={(e) => setCount(Number(e.target.value))} />
        <span className="slider-value">{count}</span></label>
      <label className="slider"><span className="slider-label">Clusters</span>
        <input type="range" min={1} max={8} step={1} value={clusters} onChange={(e) => setClusters(Number(e.target.value))} />
        <span className="slider-value">{clusters}</span></label>
      <div className="row-buttons">
        <button className={tool === 'piece' ? 'active' : ''} onClick={() => setTool(tool === 'piece' ? null : 'piece')}>+ Piece</button>
        <button className={tool === 'obstacle' ? 'active' : ''} onClick={() => setTool(tool === 'obstacle' ? null : 'obstacle')} title="Click to put another robot on the field, drag to aim (it patrols along its heading when Moving is on)">+ Robot</button>
        <button onClick={() => sendAction('world/clearObstacles')}>Clear robots</button>
      </div>
      <label className="toggle"><input type="checkbox" checked={moving} onChange={(e) => setMoving(e.target.checked)} /> Other robots patrol (±1.5 m along their heading)</label>
      <label className="toggle" title="A stand-in for an intake (none is simulated): balls touching the strip in front of the bumper disappear and count as collected. Off: the bumper just pushes them."><input type="checkbox" checked={pickup} onChange={(e) => setPickup(e.target.checked)} /> Pickup stand-in: take pieces the front bumper touches</label>

      <div className="stat-row">
        <div className={`stat ${stats[0] > 0 ? 'stat-ok' : ''}`}><div className="stat-value">{stats[0]}</div><div className="stat-label">Collected</div></div>
        <div className={`stat ${stats[1] > 0 ? 'stat-bad' : 'stat-ok'}`}><div className="stat-value">{stats[1]}{stats[2] > 0.5 ? ' ●' : ''}</div><div className="stat-label">Collisions</div></div>
        <div className="stat"><div className="stat-value">{stats[3] >= 0 ? `${(stats[3] * 100).toFixed(0)} cm` : '—'}</div><div className="stat-label">Closest</div></div>
      </div>
      <div className="stat-row">
        <div className="stat"><div className="stat-value">{state}</div><div className="stat-label">Autonomy</div></div>
        <div className={`stat ${maxRisk > 0.5 ? 'stat-bad' : ''}`}><div className="stat-value">{(maxRisk * 100).toFixed(0)}%</div><div className="stat-label">Max risk now</div></div>
        <div className={`stat ${avoid[8] > 0.5 ? 'stat-warn' : ''}`}><div className="stat-value">{avoid.length >= 9 && avoid[8] > 0.5 ? `${avoid[6].toFixed(0)}° ×${avoid[7].toFixed(1)}` : 'no'}</div><div className="stat-label">Avoiding</div></div>
      </div>
      <p className="muted tiny">{pieces.length / 2} pieces on the floor{fuelState[0] > 0.5 ? ' (physics on)' : ''}, {others.length / 6} robots · avoidance runs only in autonomous.</p>
      <button className="small-btn" onClick={() => sendAction('world/resetStats')}>Reset counters</button>
    </section>
  );
}
