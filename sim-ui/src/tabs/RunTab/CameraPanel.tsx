// Camera controls: the simulated coprocessors (CoprocessorSim / DepthCameraSim).
// They publish the same NT topics as the real Mini PC and Jetson services, so the
// robot code's MiniPcVision / JetsonDepthVision run unchanged.
import { useNT } from '../../nt/store';
import { CAM_DEFAULTS, CAM_GROUPS, CAM_HINT, CAM_LABEL, type CamKey, type CamSettings } from '../../sim/cameras';

interface Props {
  cams: Record<CamKey, CamSettings>;
  setCam: (key: CamKey, s: CamSettings) => void;
}

export function CameraPanel({ cams, setCam }: Props) {
  const camInfo = useNT<number[]>('/Sim/Vision/cams', []);
  const camNames = useNT<string[]>('/Sim/Vision/camNames', []);
  const visible = useNT<number[]>('/Sim/Vision/visible', []);
  const reported = useNT<number[]>('/Sim/Vision/reported', []);
  const pieces = useNT<number[]>('/JetsonVision/depth/pieces/data', []);
  const boxes = useNT<number[]>('/JetsonVision/depth/obstacles/boxes', []);
  const nearest = useNT<number>('/JetsonVision/depth/obstacles/nearest', 0);

  // Per group: which tags each camera sees right now
  const sees: Record<CamKey, string> = { minipc: '', jetson: '', depth: '' };
  CAM_GROUPS.forEach((key, g) => {
    if (key === 'depth') {
      sees.depth = `${pieces.length / 7} pieces · ${boxes.length / 6} obstacles · nearest ${nearest.toFixed(1)} m`;
      return;
    }
    const parts: string[] = [];
    for (let i = 0; i * 7 < camInfo.length; i++) {
      if (camInfo[i * 7] !== g) continue;
      const ids: number[] = [];
      for (let k = 0; k + 1 < visible.length; k += 2) if (visible[k] === i) ids.push(visible[k + 1]);
      const posed = reported.some((_, k) => k % 4 === 0 && reported[k] === i);
      const cam = (camNames[i] ?? '').split('/')[1] ?? `cam ${i}`;
      parts.push(`${cam}: ${ids.length ? `tags ${ids.join(', ')}${posed ? '' : ' (no pose)'}` : 'no tags'}`);
    }
    sees[key] = parts.join(' · ');
  });

  return (
    <section className="panel">
      <h3>Cameras</h3>
      <p className="muted tiny">Cameras look from the TRUE robot and publish what the real Mini PC / Jetson would. Tag poses pull the estimate back to the truth: try <b>Kidnap</b> with the Mini PC on, then off.</p>
      {CAM_GROUPS.map((key) => {
        const c = cams[key];
        const set = (patch: Partial<CamSettings>) => setCam(key, { ...c, ...patch });
        const mountOff = c.mountErrX !== 0 || c.mountErrY !== 0 || c.mountErrYawDeg !== 0;
        return (
          <details key={key} className="cam-card" open={key !== 'jetson'}>
            <summary>
              <label className="toggle" onClick={(e) => e.stopPropagation()}>
                <input type="checkbox" checked={c.enabled} onChange={(e) => set({ enabled: e.target.checked })} />
                <span><i className={`swatch swatch-cam-${key}`} />{CAM_LABEL[key]}</span>
              </label>
              <span className="muted tiny">{c.enabled ? sees[key] || '…' : 'off'}{mountOff ? ' · mount error!' : ''}</span>
            </summary>
            <p className="muted tiny">{CAM_HINT[key]}</p>
            <Slider label="Noise" unit="×" min={0} max={5} step={0.1} value={c.noise} onChange={(v) => set({ noise: v })} />
            <Slider label="Latency" unit="ms" min={0} max={200} step={5} value={c.latencyMs} onChange={(v) => set({ latencyMs: v })} />
            <Slider label="Dropped frames" unit="%" min={0} max={90} step={5} value={c.dropPct} onChange={(v) => set({ dropPct: v })} />
            <div className="mount-err">
              <span className="small" title="The camera is physically somewhere else than the code / Vision-ui config assumes">Mount error</span>
              <Slider label="X" unit="cm" min={-20} max={20} step={1} value={c.mountErrX * 100} onChange={(v) => set({ mountErrX: v / 100 })} />
              <Slider label="Y" unit="cm" min={-20} max={20} step={1} value={c.mountErrY * 100} onChange={(v) => set({ mountErrY: v / 100 })} />
              <Slider label="Yaw" unit="°" min={-10} max={10} step={0.5} value={c.mountErrYawDeg} onChange={(v) => set({ mountErrYawDeg: v })} />
              {mountOff && <button className="small-btn" onClick={() => set({ mountErrX: 0, mountErrY: 0, mountErrYawDeg: 0 })}>Zero</button>}
            </div>
          </details>
        );
      })}
      <button className="small-btn" onClick={() => CAM_GROUPS.forEach((k) => setCam(k, CAM_DEFAULTS[k]))}>Reset cameras</button>
    </section>
  );
}

function Slider({ label, unit, min, max, step, value, onChange }: { label: string; unit: string; min: number; max: number; step: number; value: number; onChange: (v: number) => void }) {
  return (
    <label className="slider">
      <span className="slider-label">{label}</span>
      <input type="range" min={min} max={max} step={step} value={value} onChange={(e) => onChange(Number(e.target.value))} />
      <span className="slider-value">{Number.isInteger(step) ? value.toFixed(0) : value.toFixed(1)} {unit}</span>
    </label>
  );
}
