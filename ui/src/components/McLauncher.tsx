import { useEffect, useRef, useState } from 'react';
import { useI18n } from '../core/i18n';

const labels = {
  stopped: 'Start MC',
  starting: 'Starting MC',
  running: 'MC running',
  error: 'Retry MC',
};
type McStatus = { state: keyof typeof labels; message?: string };

export function McLauncher() {
  const { t } = useI18n();
  const [status, setStatus] = useState<McStatus>();
  const pending = useRef<AbortController | null>(null);

  async function request(start = false) {
    if (pending.current && !pending.current.signal.aborted && !start) return;
    pending.current?.abort();
    const controller = new AbortController();
    pending.current = controller;
    if (start) setStatus({ state: 'starting' });
    try {
      const response = await fetch('/api/mc', {
        method: start ? 'POST' : 'GET',
        signal: controller.signal,
        headers: start ? { 'X-Anakin-MC': 'start' } : {},
        cache: 'no-store',
      });
      if (response.status === 404 || response.headers?.get('content-type')?.includes('text/html')) {
        if (!controller.signal.aborted) setStatus(undefined);
        return;
      }
      if (!response.ok) throw new Error();
      const next = await response.json();
      if (!Object.hasOwn(labels, next?.state)) throw new Error();
      if (!controller.signal.aborted) setStatus(next);
    } catch {
      if (!controller.signal.aborted)
        setStatus({ state: 'error', message: 'MC supervisor unavailable' });
    } finally {
      if (pending.current === controller) pending.current = null;
    }
  }

  useEffect(() => {
    void request();
    return () => pending.current?.abort();
  }, []);
  const available = Boolean(status);
  useEffect(() => {
    if (!available) return;
    const timer = window.setInterval(() => void request(), 2000);
    return () => window.clearInterval(timer);
  }, [available]);

  if (!status) return null;
  const running = status.state === 'running';
  return (
    <button
      className={`mission-web-control ${running ? 'active' : ''}`}
      disabled={running || status.state === 'starting'}
      onClick={() => void request(true)}
      title={t(status.message || 'Start local MC without requesting robot control')}
      aria-live="polite"
    >
      {t(labels[status.state])}
    </button>
  );
}
