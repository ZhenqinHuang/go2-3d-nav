import type { RoutePreview } from '../types/ThreeDNavigation';

export function GoalConfirmation({
  preview,
  enabled,
  fixture,
  busy,
  onConfirm,
}: {
  preview: RoutePreview | null;
  enabled: boolean;
  fixture: boolean;
  busy: boolean;
  onConfirm: () => void;
}) {
  if (!preview) {
    return (
      <section className="goal-confirmation empty" aria-label="Goal confirmation">
        <span>目标确认</span>
        <b>在 Global View 点击目标以生成 PCT 路线预览</b>
      </section>
    );
  }
  return (
    <section className="goal-confirmation" aria-label="Goal confirmation">
      <div>
        <span>PCT ROUTE PREVIEW · LAYER {preview.layer}</span>
        <h3>{preview.target.map((value) => value.toFixed(2)).join(' / ')} m</h3>
        <small>
          route {preview.route_sha256.slice(0, 10)} · map {preview.bundle_sha256.slice(0, 10)}
        </small>
      </div>
      <button type="button" disabled={!enabled || busy} onClick={onConfirm}>
        {fixture ? 'Fixture · 模拟确认' : busy ? '正在复检门禁…' : '确认目标并开始导航'}
      </button>
    </section>
  );
}
