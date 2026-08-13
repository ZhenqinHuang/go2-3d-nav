import { useCallback, useEffect, useState } from 'react';
import { toast } from 'react-toastify';
import type { ConsoleClient, NavigationSystemStatus } from '../api/consoleClient';
import './NavigationSystemPanel.css';

export function NavigationSystemPanel({ client, onStatusChange }: {
  client: ConsoleClient;
  onStatusChange: (status: NavigationSystemStatus | null) => void;
}) {
  const [status, setStatus] = useState<NavigationSystemStatus | null>(null);
  const [busy, setBusy] = useState(false);
  const apply = useCallback((next: NavigationSystemStatus) => {
    setStatus(next);
    onStatusChange(next);
  }, [onStatusChange]);
  const refresh = useCallback(async () => {
    try { apply(await client.navigationSystemStatus()); }
    catch { onStatusChange(null); }
  }, [apply, client, onStatusChange]);
  useEffect(() => {
    void refresh();
    const timer = window.setInterval(() => void refresh(), 2_000);
    return () => window.clearInterval(timer);
  }, [refresh]);
  const stop = async () => {
    setBusy(true);
    try { apply(await client.stopNavigationSystem()); toast.info('3D navigation stopped'); }
    catch (error) { toast.error(error instanceof Error ? error.message : 'Stop failed'); }
    finally { setBusy(false); }
  };
  return (
    <section className="navigation-system-panel" aria-label="3D navigation system">
      <div className="navigation-system-title">
        <div><b>PCT + SCAN</b><span>{status?.active_bundle ?? 'No active 3D bundle'}</span></div>
        <i className={status?.phase === 'NAV_READY' ? 'ready' : ''}>{status?.phase ?? 'UNAVAILABLE'}</i>
      </div>
      <div className="navigation-system-checks">
        {Object.entries(status?.processes ?? {}).map(([name, ready]) => (
          <span key={name} className={ready ? 'ready' : ''}><i />{name}</span>
        ))}
      </div>
      {status?.running && <button type="button" disabled={busy} onClick={() => void stop()}>
        {busy ? 'Stopping…' : 'Freeze and stop 3D stack'}
      </button>}
      <p className={status?.last_error ? 'error' : ''}>{status?.last_error ?? 'Waiting for 3D health gates'}</p>
    </section>
  );
}
