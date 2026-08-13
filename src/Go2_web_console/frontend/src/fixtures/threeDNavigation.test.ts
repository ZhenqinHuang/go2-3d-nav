import { describe, expect, it, vi } from 'vitest';
import {
  FIXTURE_NOW_MS,
  fixtureNavigation,
  loadThreeDNavigation,
  validateThreeDNavigation,
} from './threeDNavigation';

describe('3D navigation fixture', () => {
  it('binds global, PCT and SCAN geometry to the active bundle', () => {
    const result = validateThreeDNavigation(fixtureNavigation, FIXTURE_NOW_MS);

    expect(result.ok).toBe(true);
    expect(fixtureNavigation.global.bundle_sha256).toBe(
      fixtureNavigation.active_bundle.bundle_sha256,
    );
    expect(fixtureNavigation.preview?.bundle_sha256).toBe(
      fixtureNavigation.active_bundle.bundle_sha256,
    );
    expect(fixtureNavigation.local.bundle_sha256).toBe(
      fixtureNavigation.active_bundle.bundle_sha256,
    );
  });

  it.each([
    ['expired', { stamp_ms: FIXTURE_NOW_MS - 2_000, valid_for_ms: 1_000 }],
    ['nonfinite', { robot: { x: Number.NaN, y: 0, z: 0, yaw: 0 } }],
    [
      'map_version_mismatch',
      { local: { ...fixtureNavigation.local, bundle_sha256: 'f'.repeat(64) } },
    ],
  ])('rejects %s snapshots', (reason, override) => {
    const result = validateThreeDNavigation(
      { ...fixtureNavigation, ...override },
      FIXTURE_NOW_MS,
    );

    expect(result).toEqual({ ok: false, reason });
  });

  it('loads fixture mode without fetch or WebSocket', async () => {
    const fetchImpl = vi.fn();
    const websocketFactory = vi.fn();

    const state = await loadThreeDNavigation({
      search: '?fixture=1',
      fetchImpl,
      websocketFactory,
    });

    expect(state).toBe(fixtureNavigation);
    expect(fetchImpl).not.toHaveBeenCalled();
    expect(websocketFactory).not.toHaveBeenCalled();
  });
});
