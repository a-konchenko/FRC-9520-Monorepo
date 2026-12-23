// Field overlays for the cameras: view cones (Mini PC, Jetson tag camera, depth
// camera), sightlines to the tags each one sees, and the robot poses the tag cameras
// reported (what MiniPcVision fuses). Also FUEL shots (needs the fuel feature).
import { getTags, type Variant } from '../../field/fieldData';
import { useNT, type Pose } from '../../nt/store';
import { CAM_GROUPS } from '../../sim/cameras';

interface Props {
  variant: Variant;
  truth: Pose | undefined;
  showCameras: boolean;
  showVision: boolean;
  showShots: boolean;
}

export function VisionLayer({ variant, truth, showCameras, showVision, showShots }: Props) {
  const camInfo = useNT<number[]>('/Sim/Vision/cams', []);     // {group, x, y, yawRad, hfovRad, range, enabled} per camera
  const camNames = useNT<string[]>('/Sim/Vision/camNames', []);
  const visible = useNT<number[]>('/Sim/Vision/visible', []);  // {cameraIndex, tagId}
  const reported = useNT<number[]>('/Sim/Vision/reported', []); // {cameraIndex, x, y, θ}
  const shots = useNT<number[]>('/Sim/Fuel/shots', []);
  const tags = getTags(variant);
  const tagById = new Map(tags.map((t) => [t.id, t]));

  if (!truth) return null;
  const c = Math.cos(truth[2]), s = Math.sin(truth[2]);

  const cones = [];
  for (let i = 0; i * 7 + 6 < camInfo.length; i++) {
    const [group, mx, my, yaw, hfov, range, enabled] = camInfo.slice(i * 7, i * 7 + 7);
    if (enabled < 0.5) continue;
    const key = CAM_GROUPS[group] ?? 'minipc';
    const cam: Pose = [truth[0] + mx * c - my * s, truth[1] + mx * s + my * c, truth[2] + yaw];
    const ids: number[] = [];
    for (let k = 0; k + 1 < visible.length; k += 2) if (visible[k] === i) ids.push(visible[k + 1]);
    cones.push({ i, key, cam, hfov, range, ids, name: camNames[i] ?? key });
  }

  return (
    <g className="vision-layer">
      {showCameras && cones.map((k) => {
        const r = Math.min(k.range, k.key === 'depth' ? 4 : 3.5);
        const a1 = k.cam[2] + k.hfov / 2, a2 = k.cam[2] - k.hfov / 2;
        const p = `${k.cam[0]},${k.cam[1]} ${k.cam[0] + Math.cos(a1) * r},${k.cam[1] + Math.sin(a1) * r} ${k.cam[0] + Math.cos(a2) * r},${k.cam[1] + Math.sin(a2) * r}`;
        return (
          <g key={k.i} className={`cam cam-${k.key}`}>
            <title>{`${k.name}: ${((k.hfov * 180) / Math.PI).toFixed(0)}° wide, up to ${k.range.toFixed(1)} m${k.key === 'depth' ? '' : ` — sees ${k.ids.length ? `tags ${k.ids.join(', ')}` : 'no tags'}`}`}</title>
            <polygon points={p} className="cam-cone" />
            {k.ids.map((id) => {
              const t = tagById.get(id);
              return t ? <line key={id} x1={k.cam[0]} y1={k.cam[1]} x2={t.x} y2={t.y} className="cam-ray" /> : null;
            })}
            <circle cx={k.cam[0]} cy={k.cam[1]} r={0.035} className="cam-dot" />
          </g>
        );
      })}

      {showVision && Array.from({ length: Math.floor(reported.length / 4) }, (_, j) => {
        const [i, x, y, th] = reported.slice(j * 4, j * 4 + 4);
        const key = CAM_GROUPS[camInfo[i * 7]] ?? 'minipc';
        return (
          <g key={i} className={`cam-pose cam-${key}`}>
            <title>{`${camNames[i] ?? 'camera'} says the robot is here (sent to the robot code, which blends it into the estimate)`}</title>
            <circle cx={x} cy={y} r={0.08} />
            <line x1={x} y1={y} x2={x + Math.cos(th) * 0.16} y2={y + Math.sin(th) * 0.16} />
          </g>
        );
      })}

      {showShots && Array.from({ length: Math.floor(shots.length / 6) }, (_, i) => {
        const sh = shots.slice(i * 6, i * 6 + 6);
        const hit = sh[5] === 0;
        return (
          <g key={sh[0]} className={`shot ${hit ? 'shot-hit' : 'shot-miss'}`}>
            <line x1={sh[1]} y1={sh[2]} x2={sh[3]} y2={sh[4]} markerEnd="url(#arrow)" />
            {!hit && <circle cx={sh[3]} cy={sh[4]} r={0.06} />}
          </g>
        );
      })}
    </g>
  );
}
