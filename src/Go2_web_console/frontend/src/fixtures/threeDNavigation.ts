import type {
  Point3,
  ThreeDNavigationSnapshot,
} from '../types/ThreeDNavigation';

export const FIXTURE_NOW_MS = 1_800_000_000_000;
const bundleSha = 'a'.repeat(64);

const globalPoints: Point3[] = Array.from({ length: 180 }, (_, index) => {
  const angle = (index / 180) * Math.PI * 2;
  const radius = 5 + (index % 9) * 0.11;
  return [Math.cos(angle) * radius, Math.sin(angle) * radius, (index % 4) * 0.08];
});

const localPoints: Point3[] = Array.from({ length: 90 }, (_, index) => {
  const x = (index % 15) * 0.22 - 1.4;
  const y = Math.floor(index / 15) * 0.32 - 0.8;
  return [x, y, 0.15 + (index % 3) * 0.12];
});

export const fixtureNavigation: ThreeDNavigationSnapshot = {
  sequence: 42,
  stamp_ms: FIXTURE_NOW_MS - 100,
  valid_for_ms: 5_000,
  phase: 'GOAL_DRAFT',
  active_bundle: {
    bundle_id: 'lab-west-20260813-01',
    bundle_sha256: bundleSha,
    tomogram_sha256: 'd'.repeat(64),
  },
  global: { frame: 'map', bundle_sha256: bundleSha, points: globalPoints },
  local: {
    frame: 'base_link',
    bundle_sha256: bundleSha,
    points: localPoints,
    path: [[0, 0, 0.22], [0.6, 0.08, 0.24], [1.2, 0.32, 0.28], [1.8, 0.7, 0.32]],
  },
  robot: { x: -2.2, y: -1.4, z: 0.22, yaw: 0.35 },
  preview: {
    route_id: 'route-fixture-42',
    route_sha256: 'b'.repeat(64),
    bundle_sha256: bundleSha,
    target: [3.4, 2.2, 0.48],
    layer: 4,
    frame: 'map',
    points: [[-2.2, -1.4, 0.22], [-0.8, -0.6, 0.26], [0.7, 0.2, 0.34], [2.1, 1.1, 0.42], [3.4, 2.2, 0.48]],
    stamp_ms: FIXTURE_NOW_MS - 100,
    valid_for_ms: 5_000,
  },
  mapping: { phase: 'ready', percent: 100, message: 'Tomogram ready' },
  health: {
    bundle: { label: '3D map', state: 'ok', detail: 'active / aaaaaaaa' },
    localization: { label: 'FAST-LIO', state: 'ok', detail: '18 Hz / 42 ms' },
    tf: { label: 'TF', state: 'ok', detail: 'map → odom → base_link' },
    pct: { label: 'PCT', state: 'ok', detail: 'preview 86 ms' },
    scan: { label: 'SCAN', state: 'ok', detail: 'frozen / B-spline fresh' },
    command: { label: 'Command', state: 'ok', detail: '1 publisher / ACK 31 ms' },
    lease: { label: 'Lease', state: 'ok', detail: 'operator / 1.8 s' },
    safety: { label: 'Safety', state: 'ok', detail: 'E-stop clear / watchdogs ok' },
  },
  blocked_reason: null,
};

type Validation =
  | { ok: true; value: ThreeDNavigationSnapshot }
  | { ok: false; reason: string };

const sha = (value: unknown) => typeof value === 'string' && /^[0-9a-f]{64}$/.test(value);
const finitePoint = (point: Point3) =>
  Array.isArray(point) && point.length === 3 && point.every(Number.isFinite);

export function validateThreeDNavigation(
  snapshot: ThreeDNavigationSnapshot,
  now = Date.now(),
): Validation {
  if (
    !Number.isInteger(snapshot.sequence) ||
    !Number.isFinite(snapshot.stamp_ms) ||
    !Number.isFinite(snapshot.valid_for_ms) ||
    snapshot.valid_for_ms <= 0
  ) return { ok: false, reason: 'invalid_snapshot' };
  if (now > snapshot.stamp_ms + snapshot.valid_for_ms) {
    return { ok: false, reason: 'expired' };
  }
  const bundle = snapshot.active_bundle.bundle_sha256;
  if (
    !sha(bundle) ||
    snapshot.global.bundle_sha256 !== bundle ||
    snapshot.local.bundle_sha256 !== bundle ||
    (snapshot.preview && snapshot.preview.bundle_sha256 !== bundle)
  ) return { ok: false, reason: 'map_version_mismatch' };
  if (
    snapshot.global.frame !== 'map' ||
    snapshot.local.frame !== 'base_link' ||
    snapshot.preview?.frame !== 'map'
  ) return { ok: false, reason: 'frame_mismatch' };
  const geometry = [
    ...snapshot.global.points,
    ...snapshot.local.points,
    ...snapshot.local.path,
    ...(snapshot.preview?.points ?? []),
  ];
  if (
    !geometry.every(finitePoint) ||
    ![snapshot.robot.x, snapshot.robot.y, snapshot.robot.z, snapshot.robot.yaw].every(Number.isFinite) ||
    (snapshot.preview &&
      (!sha(snapshot.preview.route_sha256) ||
        !finitePoint(snapshot.preview.target) ||
        now > snapshot.preview.stamp_ms + snapshot.preview.valid_for_ms))
  ) return { ok: false, reason: 'nonfinite' };
  return { ok: true, value: snapshot };
}

interface LoadOptions {
  search: string;
  fetchImpl?: typeof fetch;
  websocketFactory?: (url: string) => WebSocket;
}

export async function loadThreeDNavigation(
  options: LoadOptions,
): Promise<ThreeDNavigationSnapshot> {
  if (new URLSearchParams(options.search).get('fixture') === '1') {
    return fixtureNavigation;
  }
  throw new Error('live_3d_state_requires_authenticated_session');
}
