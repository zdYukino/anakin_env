// @vitest-environment jsdom
import { afterEach, expect, it, vi } from 'vitest';
import { cleanup, fireEvent, render, screen } from '@testing-library/react';
import { McLauncher } from '../src/components/McLauncher';

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});

it('starts MC only on click and disables the running process button', async () => {
  const fetch = vi.fn()
    .mockResolvedValueOnce({ ok: true, json: async () => ({ state: 'stopped' }) })
    .mockResolvedValueOnce({ ok: true, json: async () => ({ state: 'running' }) });
  vi.stubGlobal('fetch', fetch);
  render(<McLauncher />);
  const button = await screen.findByRole('button', { name: 'Start MC' });
  expect(fetch).toHaveBeenCalledTimes(1);
  expect(fetch).toHaveBeenCalledWith('/api/mc', expect.objectContaining({ method: 'GET' }));
  fireEvent.click(button);
  const running = await screen.findByRole('button', { name: 'MC running' });
  expect(running.hasAttribute('disabled')).toBe(true);
  expect(fetch).toHaveBeenLastCalledWith('/api/mc', expect.objectContaining({
    method: 'POST', headers: { 'X-Anakin-MC': 'start' },
  }));
});
