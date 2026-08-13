import { useEffect, useMemo, useRef, useState } from 'react';
import * as THREE from 'three';
import { toast } from 'react-toastify';
import type { ConsoleClient, ConsoleState } from '../api/consoleClient';
import type { Point3, ThreeDNavigationSnapshot } from '../types/ThreeDNavigation';
import type { RosbridgeConnection } from '../utils/RosbridgeConnection';
import { decodePointCloud2 } from '../utils/pointCloud2';
import { GoalConfirmation } from './GoalConfirmation';
import { ThreeDHealthStrip } from './ThreeDHealthStrip';
import { canConfirmGoal, confirmationFor, viewFor } from './threeDConsolePolicy';
import { SystemLogPanel } from './SystemLogPanel';
import './MapView.css';

interface MapViewProps {
  connection: RosbridgeConnection | null;
  client: ConsoleClient;
  hasControlLease: boolean;
  fixtureSnapshot?: ThreeDNavigationSnapshot;
}

const emptySha = '0'.repeat(64);

function liveSnapshot(status: Awaited<ReturnType<ConsoleClient['navigationSystemStatus']>>, state: ConsoleState): ThreeDNavigationSnapshot {
  const now = Date.now();
  const bundleSha = status.bundle_sha256 ?? emptySha;
  const ok = (value: boolean, detail: string) => ({
    state: value ? 'ok' as const : 'unavailable' as const,
    detail,
  });
  return {
    sequence: now,
    stamp_ms: now,
    valid_for_ms: 2_500,
    phase: status.phase,
    active_bundle: {
      bundle_id: status.active_bundle ?? 'unavailable',
      bundle_sha256: bundleSha,
      tomogram_sha256: emptySha,
    },
    global: { frame: 'map', bundle_sha256: bundleSha, points: [] },
    local: { frame: 'base_link', bundle_sha256: bundleSha, points: [], path: [] },
    robot: {
      x: state.odometry.x,
      y: state.odometry.y,
      z: state.odometry.z ?? 0,
      yaw: state.odometry.yaw,
    },
    preview: null,
    mapping: { phase: 'idle', percent: 0, message: 'No map generation in progress' },
    health: {
      bundle: { label: '3D map', ...ok(Boolean(status.bundle_sha256), status.active_bundle ?? 'unavailable') },
      localization: { label: 'FAST-LIO', ...ok(state.localization_ready, state.localization_ready ? 'fresh' : 'unavailable') },
      tf: { label: 'TF', ...ok(state.tf_ready === true, state.tf_ready ? 'chain ready' : 'unavailable') },
      pct: { label: 'PCT', ...ok(status.phase !== 'FAULT', status.last_error ?? 'ready') },
      scan: { label: 'SCAN', ...ok(status.scan_healthy === true, status.scan_healthy ? 'fresh' : 'unavailable') },
      command: { label: 'Command', ...ok(state.control_ready && state.gateway_link === 'online', state.gateway_link) },
      lease: { label: 'Lease', ...ok(state.control_lease_held, state.control_lease_held ? 'held' : 'required') },
      safety: { label: 'Safety', ...ok(!state.estop_latched, state.estop_latched ? 'E-stop latched' : 'clear') },
    },
    blocked_reason: status.last_error,
  };
}

function pathPoints(message: unknown): Point3[] {
  const poses = (message as { poses?: Array<{ pose?: { position?: { x?: number; y?: number; z?: number } } }> }).poses;
  if (!Array.isArray(poses)) return [];
  return poses.flatMap(({ pose }) => {
    const point = [pose?.position?.x, pose?.position?.y, pose?.position?.z ?? 0];
    return point.every(Number.isFinite) ? [point as Point3] : [];
  });
}

export function MapView({ connection, client, hasControlLease, fixtureSnapshot }: MapViewProps) {
  const fixture = Boolean(fixtureSnapshot);
  const [snapshot, setSnapshot] = useState<ThreeDNavigationSnapshot | null>(fixtureSnapshot ?? null);
  const [busy, setBusy] = useState(false);

  useEffect(() => {
    if (fixture || !connection) return;
    let active = true;
    const refresh = async () => {
      try {
        const [status, state] = await Promise.all([
          client.navigationSystemStatus(),
          client.getState(),
        ]);
        if (!active) return;
        setSnapshot((current) => {
          const next = liveSnapshot(status, state);
          if (current?.active_bundle.bundle_sha256 === next.active_bundle.bundle_sha256) {
            next.global.points = current.global.points;
            next.local.points = current.local.points;
            next.local.path = current.local.path;
            next.preview = current.preview;
          }
          return next;
        });
      } catch {
        if (active) setSnapshot(null);
      }
    };
    void refresh();
    const timer = window.setInterval(() => void refresh(), 1_000);
    const unsubscribeRoute = connection.subscribe(
      '/go2_3d_nav/initial_path',
      'nav_msgs/msg/Path',
      (message) => setSnapshot((current) => current ? {
        ...current,
        preview: current.preview ? { ...current.preview, points: pathPoints(message) } : null,
      } : current),
    );
    const unsubscribeLocal = connection.subscribe(
      '/go2_3d_nav/planning/bspline',
      'nav_msgs/msg/Path',
      (message) => setSnapshot((current) => current ? {
        ...current,
        local: { ...current.local, path: pathPoints(message) },
      } : current),
    );
    const unsubscribeCloud = connection.subscribe(
      '/cloud_registered',
      'sensor_msgs/msg/PointCloud2',
      (message) => {
        const cloud = decodePointCloud2(message, { decimation: 8, maxPoints: 3_000 });
        if (!cloud) return;
        const points: Point3[] = [];
        for (let index = 0; index < cloud.points.length; index += 3) {
          points.push([cloud.points[index]!, cloud.points[index + 1]!, cloud.points[index + 2]!]);
        }
        setSnapshot((current) => current ? {
          ...current,
          local: { ...current.local, points },
        } : current);
      },
    );
    return () => {
      active = false;
      window.clearInterval(timer);
      unsubscribeRoute();
      unsubscribeLocal();
      unsubscribeCloud();
    };
  }, [client, connection, fixture]);

  const now = fixture ? fixtureSnapshot!.stamp_ms + 100 : Date.now();
  const view = snapshot ? viewFor(snapshot, now) : null;

  const draftGoal = async (x: number, y: number) => {
    if (fixture || !snapshot) return;
    setBusy(true);
    try {
      const preview = await client.previewGoal({ x, y, z: snapshot.robot.z, layer: 0 });
      setSnapshot((current) => current ? { ...current, phase: 'GOAL_DRAFT', preview } : current);
    } catch (error) {
      toast.error(error instanceof Error ? error.message : 'PCT preview failed');
    } finally {
      setBusy(false);
    }
  };

  const confirm = async () => {
    if (!snapshot?.preview) return;
    if (fixture) {
      setSnapshot({ ...snapshot, phase: 'NAVIGATING' });
      return;
    }
    setBusy(true);
    try {
      const binding = confirmationFor(snapshot.preview);
      const status = await client.confirmGoal(
        binding.routeId,
        binding.routeSha256,
        binding.bundleSha256,
      );
      setSnapshot({ ...snapshot, phase: status.phase });
      toast.success('3D navigation started');
    } catch (error) {
      toast.error(error instanceof Error ? error.message : 'Goal confirmation failed');
    } finally {
      setBusy(false);
    }
  };

  if (!snapshot || !view) {
    return <section className="three-d-unavailable">3D navigation telemetry unavailable</section>;
  }

  const confirmEnabled = fixture || canConfirmGoal({
    phase: snapshot.phase,
    lease: hasControlLease,
    health: snapshot.health,
    preview: snapshot.preview,
    activeBundleSha: snapshot.active_bundle.bundle_sha256,
    now,
  });

  return (
    <div className="MapView three-d-workspace">
      <header className="three-d-titlebar">
        <div><span>PCT + SCAN</span><h1>3D Navigation Console</h1></div>
        <b className={`phase phase-${snapshot.phase.toLowerCase()}`}>{snapshot.phase}</b>
        <small>bundle {snapshot.active_bundle.bundle_id} · {snapshot.active_bundle.bundle_sha256.slice(0, 12)}</small>
      </header>
      <section className="three-d-views">
        <ScenePanel
          title="Global View"
          subtitle="active PCD preview · PCT route · map"
          points={view.globalGeometry}
          path={view.globalRoute}
          robot={[snapshot.robot.x, snapshot.robot.y, snapshot.robot.z]}
          goal={snapshot.preview?.target ?? null}
          unavailable={view.blockedReason ?? (view.globalGeometry.length ? null : 'global map unavailable')}
          onGoal={(x, y) => void draftGoal(x, y)}
        />
        <ScenePanel
          title="Local View"
          subtitle="rolling cloud · SCAN B-spline · base_link"
          points={view.localGeometry}
          path={view.localPath}
          robot={[0, 0, 0]}
          goal={null}
          unavailable={view.blockedReason ?? (view.localGeometry.length ? null : 'local cloud unavailable')}
        />
      </section>
      <ThreeDHealthStrip health={snapshot.health} />
      <section className="three-d-bottom-row">
        <div className="mapping-progress">
          <span>MAP PIPELINE · {snapshot.mapping.phase.toUpperCase()}</span>
          <progress max="100" value={snapshot.mapping.percent} />
          <b>{snapshot.mapping.message}</b>
        </div>
        <GoalConfirmation
          preview={snapshot.preview}
          enabled={confirmEnabled}
          fixture={fixture}
          busy={busy}
          onConfirm={() => void confirm()}
        />
      </section>
      {view.blockedReason && <div className="three-d-blocked">Blocked: {view.blockedReason}</div>}
      {connection && <SystemLogPanel connection={connection} />}
    </div>
  );
}

function ScenePanel({ title, subtitle, points, path, robot, goal, unavailable, onGoal }: {
  title: string;
  subtitle: string;
  points: Point3[];
  path: Point3[];
  robot: Point3;
  goal: Point3 | null;
  unavailable: string | null;
  onGoal?: (x: number, y: number) => void;
}) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const bounds = useMemo(() => {
    const geometry = [...points, ...path, robot, ...(goal ? [goal] : [])];
    const xs = geometry.map((point) => point[0]);
    const ys = geometry.map((point) => point[1]);
    const minX = Math.min(...xs, -2);
    const maxX = Math.max(...xs, 2);
    const minY = Math.min(...ys, -2);
    const maxY = Math.max(...ys, 2);
    return { cx: (minX + maxX) / 2, cy: (minY + maxY) / 2, span: Math.max(maxX - minX, maxY - minY, 4) * 1.25 };
  }, [goal, path, points, robot]);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    const scene = new THREE.Scene();
    const camera = new THREE.OrthographicCamera(-bounds.span / 2, bounds.span / 2, bounds.span / 2, -bounds.span / 2, 0.01, 100);
    camera.position.set(bounds.cx, bounds.cy, 20);
    camera.lookAt(bounds.cx, bounds.cy, 0);
    const grid = new THREE.GridHelper(bounds.span, 12, 0x21425e, 0x14273b);
    grid.rotation.x = Math.PI / 2;
    grid.position.set(bounds.cx, bounds.cy, -0.02);
    scene.add(grid);
    if (points.length) {
      const geometry = new THREE.BufferGeometry().setFromPoints(points.map((point) => new THREE.Vector3(...point)));
      scene.add(new THREE.Points(geometry, new THREE.PointsMaterial({ color: 0x5f7891, size: bounds.span / 210 })));
    }
    if (path.length > 1) {
      const geometry = new THREE.BufferGeometry().setFromPoints(path.map((point) => new THREE.Vector3(...point)));
      scene.add(new THREE.Line(geometry, new THREE.LineBasicMaterial({ color: title.startsWith('Global') ? 0x22d3ee : 0xfbbf24 })));
    }
    const robotMesh = new THREE.Mesh(
      new THREE.CircleGeometry(bounds.span / 65, 24),
      new THREE.MeshBasicMaterial({ color: 0x34d399 }),
    );
    robotMesh.position.set(...robot);
    scene.add(robotMesh);
    if (goal) {
      const goalMesh = new THREE.Mesh(
        new THREE.RingGeometry(bounds.span / 90, bounds.span / 55, 24),
        new THREE.MeshBasicMaterial({ color: 0xfb7185, side: THREE.DoubleSide }),
      );
      goalMesh.position.set(...goal);
      scene.add(goalMesh);
    }
    const resize = () => {
      const width = canvas.clientWidth || 1;
      const height = canvas.clientHeight || 1;
      renderer.setSize(width, height, false);
      const aspect = width / height;
      camera.left = -bounds.span * aspect / 2;
      camera.right = bounds.span * aspect / 2;
      camera.updateProjectionMatrix();
      renderer.render(scene, camera);
    };
    const observer = new ResizeObserver(resize);
    observer.observe(canvas);
    resize();
    return () => {
      observer.disconnect();
      scene.traverse((object) => {
        if ('geometry' in object) (object as THREE.Mesh).geometry?.dispose();
        if ('material' in object) {
          const material = (object as THREE.Mesh).material;
          (Array.isArray(material) ? material : [material]).forEach((item) => item?.dispose());
        }
      });
      renderer.dispose();
    };
  }, [bounds, goal, path, points, robot, title]);

  return (
    <article className="scene-panel">
      <header><div><h2>{title}</h2><span>{subtitle}</span></div><b>{points.length.toLocaleString()} PTS</b></header>
      <canvas
        ref={canvasRef}
        onClick={onGoal ? (event) => {
          const rect = event.currentTarget.getBoundingClientRect();
          const aspect = rect.width / rect.height;
          onGoal(
            bounds.cx + ((event.clientX - rect.left) / rect.width - 0.5) * bounds.span * aspect,
            bounds.cy - ((event.clientY - rect.top) / rect.height - 0.5) * bounds.span,
          );
        } : undefined}
      />
      {unavailable && <div className="scene-unavailable">UNAVAILABLE · {unavailable}</div>}
    </article>
  );
}
