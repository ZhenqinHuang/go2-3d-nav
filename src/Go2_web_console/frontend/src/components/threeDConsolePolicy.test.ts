import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { describe, expect, it } from 'vitest';
import { FIXTURE_NOW_MS, fixtureNavigation } from '../fixtures/threeDNavigation';
import { canConfirmGoal, confirmationFor, viewFor } from './threeDConsolePolicy';

describe('3D operator policy', () => {
  it('confirms only a fresh bound preview while holding the lease', () => {
    expect(canConfirmGoal({
      phase: 'GOAL_DRAFT',
      lease: true,
      health: fixtureNavigation.health,
      preview: fixtureNavigation.preview,
      activeBundleSha: fixtureNavigation.active_bundle.bundle_sha256,
      now: FIXTURE_NOW_MS,
    })).toBe(true);
    expect(canConfirmGoal({
      phase: 'GOAL_DRAFT',
      lease: false,
      health: fixtureNavigation.health,
      preview: fixtureNavigation.preview,
      activeBundleSha: fixtureNavigation.active_bundle.bundle_sha256,
      now: FIXTURE_NOW_MS,
    })).toBe(false);
  });

  it('submits immutable route fields instead of rebuilding the target', () => {
    expect(confirmationFor(fixtureNavigation.preview!)).toEqual({
      routeId: fixtureNavigation.preview!.route_id,
      routeSha256: fixtureNavigation.preview!.route_sha256,
      bundleSha256: fixtureNavigation.preview!.bundle_sha256,
    });
  });

  it('clears stale geometry and reports map mismatches', () => {
    expect(viewFor(fixtureNavigation, FIXTURE_NOW_MS + 6_000).globalGeometry).toEqual([]);
    expect(viewFor({
      ...fixtureNavigation,
      local: { ...fixtureNavigation.local, bundle_sha256: 'f'.repeat(64) },
    }, FIXTURE_NOW_MS).blockedReason).toBe('map_version_mismatch');
  });

  it('keeps the active 3D workspace free of direct ROS writes', () => {
    const sources = [
      'App.tsx',
      'components/MapView.tsx',
      'components/GoalConfirmation.tsx',
      'components/ThreeDHealthStrip.tsx',
      'api/consoleClient.ts',
      'utils/RosbridgeConnection.ts',
    ].map((file) => readFileSync(resolve('src', file), 'utf8')).join('\n');

    for (const forbidden of [
      '.publish(',
      '.advertise(',
      'callService(',
      '/lowcmd',
      '/api/sport/request',
      'NavigateToPose',
      '/navigate_to_pose',
      '/cmd_vel',
    ]) expect(sources).not.toContain(forbidden);
  });
});
