import type {
  GoalDraft,
  NavigationStatus,
  RoutePreview,
} from '../types/ThreeDNavigation';

export interface Pose2D {
  x: number;
  y: number;
  z?: number;
  yaw: number;
}

export interface ManualVelocity {
  vx: number;
  vy: number;
  vyaw: number;
}

export interface ConsoleState {
  battery_percent: number | null;
  control_ready: boolean;
  gateway_link: 'online' | 'offline';
  localization_ready: boolean;
  tf_ready?: boolean;
  scan_healthy?: boolean;
  active_source: 'idle' | 'manual' | 'nav' | string;
  estop_latched: boolean;
  posture: 'standing' | 'lying' | 'unknown' | string;
  command_pending: boolean;
  block_reason: string | null;
  last_ack_age_sec: number | null;
  motion_mode: string;
  velocity: ManualVelocity;
  odometry: Pose2D;
  navigation: NavigationStatus;
  control_lease_held: boolean;
  nav_active: boolean;
  manual_command_active: boolean;
}

export interface MapArtifact {
  name: string;
  bytes: number;
  modified?: string;
}

export interface MappingStatus {
  mapping_running: boolean;
  mapping_owned: boolean;
  lidar_running: boolean;
  session_pcd: string | null;
  last_pcd: MapArtifact | null;
  message: string;
  pointclouds: MapArtifact[];
  maps: MapArtifact[];
  active_bundle?: string | null;
  phase?: string;
}

export interface NavigationMapPair {
  map_name: string;
  pcd_name: string;
  modified?: string;
}

export type NavigationSystemStatus = NavigationStatus;

interface LoginResponse {
  ok: boolean;
  csrf_token: string;
}

export class ConsoleClient {
  private csrfToken = '';
  private readonly fetchImpl: typeof fetch;

  constructor(fetchImpl?: typeof fetch) {
    this.fetchImpl = fetchImpl ?? globalThis.fetch.bind(globalThis);
  }

  async login(username: string, password: string): Promise<void> {
    const result = await this.request<LoginResponse>('/api/login', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ username, password }),
    });
    if (!result.csrf_token) {
      throw new Error('登录响应缺少安全令牌');
    }
    this.csrfToken = result.csrf_token;
  }

  async logout(): Promise<void> {
    await this.mutate('/api/logout');
    this.csrfToken = '';
  }

  getState(): Promise<ConsoleState> {
    return this.request<ConsoleState>('/api/state');
  }

  acquireControl(): Promise<void> {
    return this.mutate('/api/control/acquire');
  }

  releaseControl(): Promise<void> {
    return this.mutate('/api/control/release');
  }

  manual(command: ManualVelocity): Promise<void> {
    return this.mutate('/api/control/manual', command);
  }

  setPosture(posture: 'stand' | 'lie', confirm = false): Promise<void> {
    return this.mutate('/api/control/posture', { posture, confirm });
  }

  emergencyStop(): Promise<void> {
    return this.mutate('/api/control/emergency-stop');
  }

  resetEmergencyStop(): Promise<void> {
    return this.mutate('/api/control/reset-emergency-stop');
  }

  cancelNavigation(): Promise<void> {
    return this.mutate('/api/navigation/cancel');
  }

  navigationSystemStatus(): Promise<NavigationSystemStatus> {
    return this.request('/api/navigation/system/status');
  }

  startNavigationSystem(activeBundle: string): Promise<NavigationSystemStatus> {
    return this.mutate('/api/navigation/system/start', { active_bundle: activeBundle });
  }

  stopNavigationSystem(): Promise<NavigationSystemStatus> {
    return this.mutate('/api/navigation/system/stop');
  }

  async previewGoal(goal: GoalDraft): Promise<RoutePreview> {
    const result = await this.mutate<Omit<RoutePreview, 'frame' | 'stamp_ms' | 'valid_for_ms'>>(
      '/api/navigation/goal/preview',
      goal,
    ) as Omit<RoutePreview, 'frame' | 'stamp_ms' | 'valid_for_ms'> & { expires_in_sec?: number };
    return {
      ...result,
      frame: 'map',
      stamp_ms: Date.now(),
      valid_for_ms: Math.max(0, result.expires_in_sec ?? 0) * 1_000,
    };
  }

  confirmGoal(
    routeId: string,
    routeSha256: string,
    bundleSha256: string,
  ): Promise<NavigationSystemStatus> {
    return this.mutate('/api/navigation/goal', {
      route_id: routeId,
      route_sha256: routeSha256,
      bundle_sha256: bundleSha256,
    });
  }

  setInitialPose(pose: Pose2D): Promise<void> {
    return this.mutate('/api/localization/initialpose', pose);
  }

  mappingStatus(): Promise<MappingStatus> {
    return this.request('/api/mapping/status');
  }

  startMapping(): Promise<MappingStatus> {
    return this.mutate('/api/mapping/start');
  }

  stopMapping(): Promise<MappingStatus> {
    return this.mutate('/api/mapping/stop');
  }

  mappingMapBundle(mapName: string): Promise<Blob> {
    return this.requestBlob(
      `/api/mapping/maps/${encodeURIComponent(mapName)}/bundle`,
    );
  }

  stateSocketUrl(location: Location = window.location): string {
    return this.websocketUrl('/ws/state', location);
  }

  rosSocketUrl(location: Location = window.location): string {
    return this.websocketUrl('/ws/ros', location);
  }

  private async mutate<T = void>(path: string, body?: unknown): Promise<T> {
    if (!this.csrfToken) {
      throw new Error('会话已失效，请重新登录');
    }
    return this.request<T>(path, {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json',
        'X-CSRF-Token': this.csrfToken,
      },
      body: body === undefined ? undefined : JSON.stringify(body),
    });
  }

  private async request<T = unknown>(
    path: string,
    init?: RequestInit,
  ): Promise<T> {
    if (!path.startsWith('/api/')) {
      throw new Error('仅允许同源控制台 API');
    }
    const response = await this.fetchImpl(path, {
      credentials: 'same-origin',
      ...init,
    });
    let data: unknown = {};
    try {
      data = await response.json();
    } catch {
      data = {};
    }
    if (!response.ok) {
      const message = this.responseMessage(data) ?? `请求失败 (${response.status})`;
      throw new Error(message);
    }
    if (
      typeof data === 'object' &&
      data !== null &&
      'ok' in data &&
      'code' in data &&
      'data' in data
    ) {
      return data.data as T;
    }
    return data as T;
  }

  private async requestBlob(path: string): Promise<Blob> {
    if (!path.startsWith('/api/')) {
      throw new Error('仅允许同源控制台 API');
    }
    const response = await this.fetchImpl(path, {
      credentials: 'same-origin',
    });
    if (!response.ok) {
      let message = `请求失败 (${response.status})`;
      try {
        const data = await response.json();
        message = this.responseMessage(data) ?? message;
      } catch {
        // Keep the status-based fallback for a non-JSON error response.
      }
      throw new Error(message);
    }
    return response.blob();
  }

  private websocketUrl(path: '/ws/state' | '/ws/ros', location: Location): string {
    const scheme = location.protocol === 'https:' ? 'wss:' : 'ws:';
    return `${scheme}//${location.host}${path}`;
  }

  private responseMessage(data: unknown): string | null {
    if (typeof data !== 'object' || data === null) return null;
    if ('message' in data && typeof data.message === 'string') {
      return data.message;
    }
    if ('error' in data && typeof data.error === 'string') {
      return data.error;
    }
    return null;
  }
}
