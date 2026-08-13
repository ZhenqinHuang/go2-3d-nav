export type Point3 = [number, number, number];

export type NavigationPhase =
  | 'IDLE'
  | 'MAPPING'
  | 'SAVING_MAP'
  | 'BUILDING_TOMOGRAM'
  | 'ACTIVATING_MAP'
  | 'STARTING_3D_STACK'
  | 'NAV_READY'
  | 'PREVIEWING'
  | 'GOAL_DRAFT'
  | 'CONFIRMING'
  | 'NAVIGATING'
  | 'ARRIVED'
  | 'CANCELLING'
  | 'SAFE_STOP'
  | 'FAULT';

export type HealthState = 'ok' | 'warning' | 'blocked' | 'unavailable';
export type HealthKey =
  | 'bundle'
  | 'localization'
  | 'tf'
  | 'pct'
  | 'scan'
  | 'command'
  | 'lease'
  | 'safety';

export interface HealthItem {
  label: string;
  state: HealthState;
  detail: string;
}

export interface ActiveBundle {
  bundle_id: string;
  bundle_sha256: string;
  tomogram_sha256: string;
}

export interface RoutePreview {
  route_id: string;
  route_sha256: string;
  bundle_sha256: string;
  target: Point3;
  layer: number;
  frame: 'map';
  points: Point3[];
  stamp_ms: number;
  valid_for_ms: number;
}

export interface MappingProgress {
  phase: 'idle' | 'mapping' | 'saving' | 'building' | 'activating' | 'ready' | 'fault';
  percent: number;
  message: string;
}

export interface ThreeDNavigationSnapshot {
  sequence: number;
  stamp_ms: number;
  valid_for_ms: number;
  phase: NavigationPhase;
  active_bundle: ActiveBundle;
  global: {
    frame: 'map';
    bundle_sha256: string;
    points: Point3[];
  };
  local: {
    frame: 'base_link';
    bundle_sha256: string;
    points: Point3[];
    path: Point3[];
  };
  robot: { x: number; y: number; z: number; yaw: number };
  preview: RoutePreview | null;
  mapping: MappingProgress;
  health: Record<HealthKey, HealthItem>;
  blocked_reason: string | null;
}

export interface GoalDraft {
  x: number;
  y: number;
  z: number;
  layer: number;
}

export interface NavigationStatus {
  phase: NavigationPhase;
  running: boolean;
  ready: boolean;
  active_bundle: string | null;
  bundle_sha256: string | null;
  scan_healthy?: boolean;
  processes: Record<string, boolean>;
  last_error: string | null;
}
