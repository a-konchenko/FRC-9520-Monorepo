// Shows a part of the simulator that this robot code can't run yet: the
// controls stay visible (greyed out, disabled) with a note saying what's needed.
import type { ReactNode } from 'react';
import { FEATURES, useFeatures, type FeatureKey } from '../features';

export function UnavailablePanel({ feature, children }: { feature: FeatureKey | FeatureKey[]; children: ReactNode }) {
  const have = useFeatures();
  const missing = (Array.isArray(feature) ? feature : [feature]).filter((k) => !have.has(k));
  if (!missing.length) return <>{children}</>;
  return (
    <div className="unavailable">
      {missing.map((k) => (
        <div key={k}>
          <div className="unavailable-head">
            <span className="unavailable-tag">Unavailable</span>
            <span className="small">{FEATURES[k].label}</span>
          </div>
          <p className="muted tiny">Needs: {FEATURES[k].needs}.</p>
        </div>
      ))}
      <fieldset disabled className="unavailable-body" aria-disabled>{children}</fieldset>
    </div>
  );
}

/** Every simulator part, with what works in this robot code and what is unavailable. */
export function FeaturesPanel() {
  const have = useFeatures();
  const keys = Object.keys(FEATURES) as FeatureKey[];
  const on = keys.filter((k) => have.has(k));
  const off = keys.filter((k) => !have.has(k));
  return (
    <section className="panel">
      <h3>Simulator features</h3>
      <ul className="feature-list small">
        {on.map((k) => <li key={k} className="feature-on" title={FEATURES[k].what}>✓ {FEATURES[k].label}</li>)}
      </ul>
      {off.length > 0 && (
        <>
          <p className="muted tiny">Unavailable with this robot code (kept in the UI, greyed out):</p>
          <ul className="feature-list small">
            {off.map((k) => (
              <li key={k} className="feature-off" title={`${FEATURES[k].what}\n\nNeeds: ${FEATURES[k].needs}`}>
                ✕ {FEATURES[k].label}
                <div className="muted tiny">Needs: {FEATURES[k].needs}</div>
              </li>
            ))}
          </ul>
        </>
      )}
    </section>
  );
}
