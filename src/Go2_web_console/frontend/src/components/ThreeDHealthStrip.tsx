import type { HealthKey, HealthItem } from '../types/ThreeDNavigation';

const ORDER: HealthKey[] = [
  'bundle', 'localization', 'tf', 'pct', 'scan', 'command', 'lease', 'safety',
];

export function ThreeDHealthStrip({ health }: {
  health: Record<HealthKey, HealthItem>;
}) {
  return (
    <section className="three-d-health-strip" aria-label="3D navigation health">
      {ORDER.map((key) => {
        const item = health[key];
        return (
          <div key={key} className={`health-item ${item.state}`}>
            <i aria-hidden="true" />
            <span>{item.label}</span>
            <b>{item.detail}</b>
          </div>
        );
      })}
    </section>
  );
}
