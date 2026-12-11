// Field overlay for the depth camera + autonomy:
//   the WORLD (sim truth): game pieces and other robots (SimWorldObjects)
//   what the ROBOT CODE knows (/Autonomy, from JetsonDepthVision): remembered
//   obstacles coloured by collision probability, remembered pieces, the chosen
//   target + its cluster, the planned route and the avoidance (requested → chosen velocity).
import { useNT, type Pose } from '../../nt/store';

const PIECE_R = (5.91 * 0.0254) / 2;

interface Props {
  estimate: Pose | undefined;
  showWorld: boolean;
  showAutonomy: boolean;
}

/** Green → amber → red with the collision probability. */
function riskColor(p: number): string {
  const h = 120 - 120 * Math.max(0, Math.min(1, p));
  return `hsl(${h}, 85%, 50%)`;
}

export function DepthLayer({ estimate, showWorld, showAutonomy }: Props) {
  const pieces = useNT<number[]>('/Sim/World/pieces', []);     // {x, y}
  const others = useNT<number[]>('/Sim/World/obstacles', []);  // {x, y, θ, length, width, moving}
  const known = useNT<number[]>('/Autonomy/obstacles', []);    // {cx, cy, hx, hy, θ, vx, vy, risk, ttc}
  const knownPieces = useNT<number[]>('/Autonomy/pieces', []); // {x, y, density}
  const target = useNT<number[]>('/Autonomy/target', []);      // {pieceX, pieceY, clusterX, clusterY, density}
  const route = useNT<number[]>('/Autonomy/route', []);        // {x, y} corners
  const avoid = useNT<number[]>('/Autonomy/avoidance', []);    // {reqVx, reqVy, vx, vy, reqRisk, risk, deflDeg, scale, active}

  // All pieces in ONE path element (cheap with many)
  let d = '';
  if (showWorld) {
    for (let i = 0; i + 1 < pieces.length; i += 2) {
      const x = pieces[i], y = pieces[i + 1];
      d += `M${(x + PIECE_R).toFixed(3)},${y.toFixed(3)}a${PIECE_R},${PIECE_R} 0 1,0 ${-2 * PIECE_R},0a${PIECE_R},${PIECE_R} 0 1,0 ${2 * PIECE_R},0`;
    }
  }

  const routePts = estimate && route.length >= 2
    ? [`${estimate[0]},${estimate[1]}`, ...Array.from({ length: route.length / 2 }, (_, i) => `${route[2 * i]},${route[2 * i + 1]}`)].join(' ')
    : '';

  return (
    <g className="depth-layer">
      {showWorld && Array.from({ length: Math.floor(others.length / 6) }, (_, i) => {
        const [x, y, th, len, wid, moving] = others.slice(i * 6, i * 6 + 6);
        return (
          <g key={i} transform={`translate(${x} ${y}) rotate(${(th * 180) / Math.PI})`} className="other-robot">
            <title>{`Another robot${moving > 0.5 ? ' (patrolling)' : ''} — only the depth camera can see it`}</title>
            <rect x={-len / 2} y={-wid / 2} width={len} height={wid} />
            <line x1={0} y1={0} x2={len / 2} y2={0} />
          </g>
        );
      })}
      {d && <path d={d} className="world-piece"><title>Game pieces on the field (sim truth)</title></path>}

      {showAutonomy && Array.from({ length: Math.floor(known.length / 9) }, (_, i) => {
        const [cx, cy, hx, hy, th, vx, vy, risk, ttc] = known.slice(i * 9, i * 9 + 9);
        const col = riskColor(risk);
        return (
          <g key={i} className="known-obstacle">
            <title>{`Obstacle the robot code knows: collision probability ${(risk * 100).toFixed(0)}%${ttc >= 0 ? `, time to collision ${ttc.toFixed(1)} s` : ''}${Math.hypot(vx, vy) > 0.05 ? `, moving ${Math.hypot(vx, vy).toFixed(1)} m/s` : ''}`}</title>
            <rect transform={`translate(${cx} ${cy}) rotate(${(th * 180) / Math.PI})`} x={-hx} y={-hy} width={2 * hx} height={2 * hy}
              style={{ stroke: col, fill: col }} />
            {Math.hypot(vx, vy) > 0.05 && <line x1={cx} y1={cy} x2={cx + vx} y2={cy + vy} className="known-velocity" markerEnd="url(#arrow)" />}
          </g>
        );
      })}
      {showAutonomy && Array.from({ length: Math.floor(knownPieces.length / 3) }, (_, i) => (
        <circle key={i} cx={knownPieces[3 * i]} cy={knownPieces[3 * i + 1]} r={0.1 + 0.02 * Math.min(8, knownPieces[3 * i + 2])} className="known-piece">
          <title>{`Remembered piece — cluster density ${knownPieces[3 * i + 2].toFixed(1)}`}</title>
        </circle>
      ))}
      {showAutonomy && routePts && <polyline points={routePts} className="auto-route"><title>Route the collect auto is following (around known obstacles)</title></polyline>}
      {showAutonomy && target.length >= 5 && (
        <g className="auto-target">
          <title>{`Target: best piece in the densest cluster (density ${target[4].toFixed(1)})`}</title>
          <circle cx={target[2]} cy={target[3]} r={0.35} className="auto-cluster" />
          <circle cx={target[0]} cy={target[1]} r={0.13} />
          <line x1={target[0] - 0.2} y1={target[1]} x2={target[0] + 0.2} y2={target[1]} />
          <line x1={target[0]} y1={target[1] - 0.2} x2={target[0]} y2={target[1] + 0.2} />
        </g>
      )}
      {showAutonomy && estimate && avoid.length >= 9 && (
        <g className="auto-avoid">
          <title>{`Avoidance: requested velocity (grey) → chosen (coloured). Risk ${(avoid[4] * 100).toFixed(0)}% → ${(avoid[5] * 100).toFixed(0)}%${avoid[8] > 0.5 ? `, turned ${avoid[6].toFixed(0)}°, speed ×${avoid[7].toFixed(2)}` : ''}`}</title>
          <line x1={estimate[0]} y1={estimate[1]} x2={estimate[0] + avoid[0] * 0.5} y2={estimate[1] + avoid[1] * 0.5} className="avoid-requested" />
          <line x1={estimate[0]} y1={estimate[1]} x2={estimate[0] + avoid[2] * 0.5} y2={estimate[1] + avoid[3] * 0.5}
            className="avoid-chosen" style={{ stroke: riskColor(avoid[4]) }} markerEnd="url(#arrow)" />
        </g>
      )}
    </g>
  );
}
