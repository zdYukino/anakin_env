// @vitest-environment jsdom
import { afterEach, expect, it, vi } from 'vitest';
import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { McLogs } from '../src/components/McLogs';
import { McLauncher } from '../src/components/McLauncher';
import { setLanguage } from '../src/core/i18n';

afterEach(() => {
  cleanup();
  vi.useRealTimers();
  vi.unstubAllGlobals();
  setLanguage('en');
});

const ok = (data: object) => ({ ok: true, json: async () => data });
const tail = (lines: string[], truncated = false) => ok({ lines, truncated });

it('hides unsupported endpoints', async () => {
  vi.stubGlobal('fetch', vi.fn().mockResolvedValue({ ok: false, status: 404 }));
  await act(async () => {
    render(
      <>
        <McLauncher />
        <McLogs />
      </>,
    );
  });
  expect(screen.queryByRole('button')).toBeNull();
});

it('recovers MC status polling after a transient gateway failure', async () => {
  vi.useFakeTimers();
  const fetch = vi
    .fn()
    .mockResolvedValueOnce(ok({ state: 'stopped' }))
    .mockRejectedValueOnce(new Error('offline'))
    .mockResolvedValueOnce(ok({ state: 'running' }));
  vi.stubGlobal('fetch', fetch);
  await act(async () => {
    render(<McLauncher />);
  });
  await act(async () => {
    await vi.advanceTimersByTimeAsync(2000);
  });
  expect(screen.getByRole('button', { name: 'Retry MC' })).toBeTruthy();
  await act(async () => {
    await vi.advanceTimersByTimeAsync(2000);
  });
  expect(screen.getByRole('button', { name: 'MC running' })).toBeTruthy();
});

it('polls logs separately, preserves the last good lines on error and pauses when requested', async () => {
  vi.useFakeTimers();
  const fetch = vi
    .fn()
    .mockResolvedValueOnce(tail([]))
    .mockResolvedValueOnce(tail([]))
    .mockResolvedValueOnce(tail(['<error>'], true))
    .mockRejectedValueOnce(new Error('offline'))
    .mockResolvedValue(tail(['resumed']));
  vi.stubGlobal('fetch', fetch);
  await act(async () => {
    render(<McLogs />);
  });
  expect(fetch).toHaveBeenCalledWith(
    '/api/mc/logs',
    expect.objectContaining({ cache: 'no-store' }),
  );
  await act(async () => {
    fireEvent.click(screen.getByRole('button', { name: 'MC logs' }));
  });
  expect(screen.getByText('No MC output yet')).toBeTruthy();
  await act(async () => {
    await vi.advanceTimersByTimeAsync(1500);
  });
  expect(screen.getByText('Showing recent lines only')).toBeTruthy();
  await act(async () => {
    await vi.advanceTimersByTimeAsync(1500);
  });
  expect(screen.getByText('Could not refresh MC logs')).toBeTruthy();
  expect(screen.getByText('<error>')).toBeTruthy();
  fireEvent.click(screen.getByRole('checkbox'));
  await act(async () => {
    await vi.advanceTimersByTimeAsync(4000);
  });
  expect(fetch).toHaveBeenCalledTimes(4);
  await act(async () => {
    fireEvent.click(screen.getByRole('checkbox'));
  });
  expect(screen.getByText('resumed')).toBeTruthy();
  await act(async () => {
    fireEvent.keyDown(window, { key: 'Escape' });
  });
  expect(screen.queryByRole('region')).toBeNull();
});

it('localizes the log viewer independently of the launcher', async () => {
  setLanguage('zh-CN');
  vi.stubGlobal('fetch', vi.fn().mockResolvedValue(tail(['[INFO] MC'])));
  render(<McLogs />);
  fireEvent.click(await screen.findByRole('button', { name: 'MC 日志' }));
  expect(await screen.findByText('[INFO] MC')).toBeTruthy();
  fireEvent.click(screen.getByRole('button', { name: '关闭 MC 日志' }));
});
