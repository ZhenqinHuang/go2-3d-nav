import { validateThreeDNavigation } from '../fixtures/threeDNavigation';
import type {
  HealthKey,
  HealthItem,
  NavigationPhase,
  RoutePreview,
  ThreeDNavigationSnapshot,
} from '../types/ThreeDNavigation';

interface ConfirmationInput {
  phase: NavigationPhase;
  lease: boolean;
  health: Record<HealthKey, HealthItem>;
  preview: RoutePreview | null;
  activeBundleSha: string;
  now: number;
}

export function canConfirmGoal(input: ConfirmationInput): boolean {
  const preview = input.preview;
  return input.phase === 'GOAL_DRAFT' &&
    input.lease &&
    Object.values(input.health).every((item) => item.state === 'ok') &&
    preview !== null &&
    preview.bundle_sha256 === input.activeBundleSha &&
    /^[0-9a-f]{64}$/.test(preview.route_sha256) &&
    preview.target.every(Number.isFinite) &&
    input.now <= preview.stamp_ms + preview.valid_for_ms;
}

export function confirmationFor(preview: RoutePreview) {
  return {
    routeId: preview.route_id,
    routeSha256: preview.route_sha256,
    bundleSha256: preview.bundle_sha256,
  };
}

export function viewFor(snapshot: ThreeDNavigationSnapshot, now = Date.now()) {
  const validation = validateThreeDNavigation(snapshot, now);
  if (!validation.ok) {
    return {
      globalGeometry: [],
      globalRoute: [],
      localGeometry: [],
      localPath: [],
      blockedReason: validation.reason,
    };
  }
  return {
    globalGeometry: snapshot.global.points,
    globalRoute: snapshot.preview?.points ?? [],
    localGeometry: snapshot.local.points,
    localPath: snapshot.local.path,
    blockedReason: snapshot.blocked_reason,
  };
}
