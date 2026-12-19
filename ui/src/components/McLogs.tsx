import { useEffect, useLayoutEffect, useRef, useState } from 'react';
import { createPortal } from 'react-dom';
import { ScrollText, X } from 'lucide-react';
import { useI18n } from '../core/i18n';

type LogTail = { lines: string[]; truncated: boolean };

export function McLogs() {
  const { t } = useI18n();
  const [tail, setTail] = useState<LogTail>();
  const [failed, setFailed] = useState(false);
  const [open, setOpen] = useState(false);
  const [follow, setFollow] = useState(true);
  const toggle = useRef<HTMLButtonElement>(null);
  const output = useRef<HTMLPreElement>(null);

  // Discover the log endpoint independently of the optional MC start service.
  useEffect(() => {
    if (open && !follow) return;
    const controller = new AbortController();
    let timer: number;
    async function read() {
      try {
        const response = await fetch('/api/mc/logs', {
          signal: controller.signal,
          cache: 'no-store',
        });
        if (
          response.status === 404 ||
          response.headers?.get('content-type')?.includes('text/html')
        ) {
          if (!controller.signal.aborted) {
            setTail(undefined);
            setFailed(false);
            setOpen(false);
          }
          return;
        }
        if (!response.ok) throw new Error();
        const data = await response.json();
        if (
          !Array.isArray(data?.lines) ||
          !data.lines.every((line: unknown) => typeof line === 'string') ||
          typeof data.truncated !== 'boolean'
        )
          throw new Error();
        if (controller.signal.aborted) return;
        setTail(data);
        setFailed(false);
      } catch {
        if (controller.signal.aborted) return;
        setFailed(true);
      }
      if (open) timer = window.setTimeout(read, 1500);
    }
    void read();
    return () => {
      controller.abort();
      window.clearTimeout(timer);
    };
  }, [open, follow]);

  useLayoutEffect(() => {
    if (open && follow && output.current) output.current.scrollTop = output.current.scrollHeight;
  }, [open, follow, tail]);

  function close() {
    setOpen(false);
    setFollow(true);
    toggle.current?.focus();
  }

  useEffect(() => {
    if (!open) return;
    output.current?.focus();
    function key(event: KeyboardEvent) {
      if (event.key === 'Escape') close();
    }
    window.addEventListener('keydown', key);
    return () => window.removeEventListener('keydown', key);
  }, [open]);

  if (!tail && !failed) return null;
  return (
    <>
      <button
        ref={toggle}
        className="mission-web-control mc-log-toggle"
        aria-expanded={open}
        aria-label={t('MC logs')}
        title={t('MC logs')}
        onClick={() => (open ? close() : setOpen(true))}
      >
        <ScrollText size={14} />
        <span>{t('MC logs')}</span>
      </button>
      {open &&
        createPortal(
          <section className="mc-log-panel" aria-label={t('MC logs')}>
            <div className="mc-log-toolbar">
              <strong>{t('MC logs')}</strong>
              <label>
                <input
                  type="checkbox"
                  checked={follow}
                  onChange={(e) => setFollow(e.target.checked)}
                />
                {t('Follow latest')}
              </label>
              <button aria-label={t('Close MC logs')} onClick={close}>
                <X size={16} />
              </button>
            </div>
            <div className="mc-log-info" role="status">
              {tail?.truncated ? t('Showing recent lines only') : t('Current run')}
              {!follow && <span>{t('Refresh paused')}</span>}
              {failed && <span>{t('Could not refresh MC logs')}</span>}
            </div>
            <pre
              ref={output}
              tabIndex={0}
              onScroll={(event) => {
                const el = event.currentTarget;
                if (el.scrollHeight - el.clientHeight - el.scrollTop > 8) setFollow(false);
              }}
            >
              {tail?.lines.length ? tail.lines.join('\n') : t('No MC output yet')}
            </pre>
          </section>,
          document.body,
        )}
    </>
  );
}
