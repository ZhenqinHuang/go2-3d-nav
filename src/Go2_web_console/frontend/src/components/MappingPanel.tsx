import { useCallback, useEffect, useState } from 'react';
import { toast } from 'react-toastify';
import type {
  ConsoleClient,
  MappingStatus,
} from '../api/consoleClient';
import type { RosbridgeConnection } from '../utils/RosbridgeConnection';
import { LiveMappingPreview } from './LiveMappingPreview';
import './MappingPanel.css';


interface MappingPanelProps {
  client: ConsoleClient;
  connection: RosbridgeConnection;
  docked?: boolean;
}

type MappingAction = 'start' | 'build' | null;

const formatBytes = (bytes: number): string => {
  if (bytes < 1024 * 1024) return `${Math.max(1, Math.round(bytes / 1024))} KB`;
  return `${(bytes / 1024 / 1024).toFixed(1)} MB`;
};

const operatorMessage = (error: unknown): string => {
  const message = error instanceof Error ? error.message : '操作失败';
  if (message === 'control lease required') {
    return '网页手动运动需要先接管控制';
  }
  return message;
};

export function MappingPanel({ client, connection, docked = false }: MappingPanelProps) {
  const [expanded, setExpanded] = useState(false);
  const [status, setStatus] = useState<MappingStatus | null>(null);
  const [busy, setBusy] = useState<MappingAction>(null);

  const refresh = useCallback(async () => {
    setStatus(await client.mappingStatus());
  }, [client]);

  useEffect(() => {
    void refresh().catch(() => undefined);
    const timer = window.setInterval(() => {
      void refresh().catch(() => undefined);
    }, 2500);
    return () => window.clearInterval(timer);
  }, [refresh]);

  const run = async (
    action: Exclude<MappingAction, null>,
    operation: () => Promise<MappingStatus>,
    success: string,
  ) => {
    setBusy(action);
    try {
      setStatus(await operation());
      toast.success(success);
    } catch (error) {
      toast.error(operatorMessage(error));
      await refresh().catch(() => undefined);
    } finally {
      setBusy(null);
    }
  };

  const foreignFastlio = Boolean(
    status?.mapping_running && !status?.mapping_owned,
  );

  const panelExpanded = docked || expanded;

  return (
    <aside className={`${panelExpanded ? 'mapping-panel expanded' : 'mapping-panel'}${docked ? ' docked' : ''}`}>
      {!docked && <button
        type="button"
        className="mapping-panel-toggle"
        aria-expanded={expanded}
        onClick={() => setExpanded((value) => !value)}
      >
        <span
          className={
            status?.mapping_running
              ? 'mapping-status-dot active'
              : 'mapping-status-dot'
          }
        />
        {status?.mapping_running ? '建图中' : '建图工具'}
      </button>}

      {panelExpanded && (
        <section className="mapping-panel-card" aria-label="建图工具">
          <header>
            <div>
              <span className="mapping-eyebrow">MID360S · FAST-LIO2</span>
              <h2>手动建图</h2>
            </div>
            {!docked && <button
              type="button"
              className="mapping-close"
              aria-label="关闭建图工具"
              onClick={() => setExpanded(false)}
            >
              ×
            </button>}
          </header>

          <div className="mapping-device-row">
            <span>
              <i className={status?.lidar_running ? 'online' : ''} />
              雷达 {status?.lidar_running ? '在线' : '未运行'}
            </span>
            <span>
              <i className={status?.mapping_running ? 'mapping' : ''} />
              FAST-LIO2 {status?.mapping_running ? '运行中' : '已停止'}
            </span>
          </div>

          <p className={foreignFastlio ? 'mapping-message warning' : 'mapping-message'}>
            {foreignFastlio
              ? '检测到外部 FAST-LIO 进程。请先停止当前定位，再从这里开始建图。'
              : status?.message ?? '正在读取建图状态…'}
          </p>

          <LiveMappingPreview
            active={Boolean(status?.mapping_owned)}
            client={client}
            connection={connection}
            sessionKey={status?.session_pcd ?? null}
          />

          <ol className="mapping-steps">
            <li className={status?.mapping_running ? 'current' : ''}>
              <span>1</span>
              <div><b>开始建图</b><small>可使用官方手柄或网页控制，缓慢走一圈并回到起点</small></div>
            </li>
            <li className={status?.last_pcd ? 'done' : ''}>
              <span>2</span>
              <div><b>保存 PCD</b><small>停止采集并保存独立点云</small></div>
            </li>
            <li className={status?.active_bundle ? 'done' : ''}>
              <span>3</span>
              <div><b>生成 Tomogram</b><small>校验并激活不可变 3D bundle，随后启动 PCT + SCAN</small></div>
            </li>
          </ol>

          {(status?.session_pcd || status?.last_pcd) && (
            <div className="mapping-file">
              <span>{status.session_pcd ?? status.last_pcd?.name}</span>
              {status.last_pcd && <b>{formatBytes(status.last_pcd.bytes)}</b>}
            </div>
          )}

          <div className="mapping-actions">
            {!status?.mapping_owned ? (
              <button
                type="button"
                className="primary"
                disabled={busy !== null || Boolean(status?.mapping_running)}
                onClick={() => void run(
                  'start',
                  () => client.startMapping(),
                  '建图已开始，可使用官方手柄移动 Go2',
                )}
              >
                {busy === 'start' ? '正在启动…' : '开始建图'}
              </button>
            ) : (
              <button
                type="button"
                className="danger"
                disabled={busy !== null}
                onClick={() => void run(
                'build',
                () => client.stopMapping(),
                  'Tomogram 已生成，3D 导航栈正在启动',
                )}
              >
                {busy === 'build' ? '正在保存并生成 Tomogram…' : '结束建图并生成 Tomogram'}
              </button>
            )}
          </div>

          {status?.active_bundle && (
            <p className="mapping-result">
              Active bundle：<b>{status.active_bundle}</b>
            </p>
          )}
          <p className="mapping-safety">
            生成失败会保留上一版 active bundle；完成后等待导航就绪再选择目标。
          </p>
        </section>
      )}
    </aside>
  );
}
