// @vitest-environment jsdom
import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import App from '../src/App';
import { telemetry, TelemetryStore } from '../src/core/telemetry';
import { decodeControlState } from '../src/core/control';
import { setLanguage } from '../src/core/i18n';

vi.mock('../src/components/RobotViewer', () => ({ RobotViewer: () => null }));
vi.mock('../src/components/Chart', () => ({ TelemetryChart: () => null }));
class Socket {
  static OPEN = 1;
  readyState = 1;
  bufferedAmount = 0;
  sent: Record<string, unknown>[] = [];
  send(text: string) {
    this.sent.push(JSON.parse(text));
  }
  close() {
    this.readyState = 3;
  }
}
const status = (overrides: Record<string, unknown> = {}) => ({
  v: 1,
  kind: 'control_state',
  available: true,
  enabled: true,
  owned: false,
  pending: false,
  leased: false,
  environment: 'env-session',
  active_source: 'none',
  mode: 'real',
  state: 'disarmed',
  requested_state: 'disarmed',
  moving: false,
  height: 0.78,
  timeout_ms: 250,
  message: '',
  actions: {
    disarmed: true,
    align: true,
    hold: false,
    asap_loco: false,
    asap_cr7: false,
    clear_fault: false,
    emergency_stop: true,
    motion_toggle: true,
    height_up: true,
    height_down: true,
  },
  ...overrides,
});
let socket: Socket;
beforeEach(() => {
  vi.useFakeTimers();
  vi.stubGlobal('WebSocket', Socket);
  vi.stubGlobal('PointerEvent', MouseEvent);
  vi.stubGlobal(
    'fetch',
    vi.fn().mockResolvedValue({ ok: true, json: async () => ({ joint_names: [] }) }),
  );
  localStorage.clear();
  setLanguage('en');
  telemetry.reset('ros2');
  telemetry.connection = 'CONNECTED';
  socket = new Socket();
  telemetry.socket = socket as unknown as WebSocket;
  telemetry.packet(status());
});
afterEach(() => {
  cleanup();
  telemetry.dispose();
  vi.useRealTimers();
  vi.unstubAllGlobals();
});

it('requires explicit activation and honors authoritative actions instead of the historical robot frame', () => {
  render(<App />);
  expect(screen.getByRole('complementary', { name: 'Real-time joint angles' })).toBeTruthy();
  expect(socket.sent).toHaveLength(0);
  fireEvent.click(screen.getByRole('button', { name: 'Web control' }));
  expect(socket.sent[0].operation).toBe('activate');
  act(() => telemetry.packet(status({ owned: true, leased: true, active_source: 'web' })));
  const commands = screen.getByRole('complementary', { name: 'Web commands' });
  expect(screen.queryByRole('complementary', { name: 'Real-time joint angles' })).toBeNull();
  expect(
    (within(commands).getByRole('button', { name: 'hold' }) as HTMLButtonElement).disabled,
  ).toBe(true);
  fireEvent.click(within(commands).getByRole('button', { name: 'align' }));
  expect(socket.sent.at(-1)?.action).toBe('align');
  const count = socket.sent.filter((packet) => packet.action === 'align').length;
  act(() => vi.advanceTimersByTime(100));
  expect(socket.sent.filter((packet) => packet.action === 'align')).toHaveLength(count);
  fireEvent.click(screen.getByRole('button', { name: 'Disable web control' }));
  expect(socket.sent.at(-1)?.operation).toBe('release');
  expect(screen.getByRole('complementary', { name: 'Real-time joint angles' })).toBeTruthy();
});

it('keeps Foundation requests distinct from active state and follows mode height capabilities', () => {
  const actions = {
    ...status().actions,
    foundationloco: true,
    asap_loco: true,
    asap_cr7: true,
    height_up: false,
    height_down: false,
  };
  const live = (overrides: Record<string, unknown> = {}) =>
    status({ owned: true, leased: true, active_source: 'web', actions, ...overrides });
  telemetry.activateWeb();
  telemetry.packet(live({ state: 'hold', requested_state: 'hold' }));
  render(<App />);
  const commands = screen.getByRole('complementary', { name: 'Web commands' });
  const state = () => within(commands).getByText('Current state').querySelector('b')?.textContent;
  const requested = () =>
    within(commands).getByText('Requested state').querySelector('b')?.textContent;
  fireEvent.click(within(commands).getByRole('button', { name: 'FoundationLoco' }));
  expect(socket.sent.at(-1)?.action).toBe('foundationloco');
  expect(state()).toBe('hold');
  expect(requested()).toBe('hold');

  act(() =>
    telemetry.packet(
      live({
        state: 'preparing',
        requested_state: 'foundationloco',
        actions: { ...actions, foundationloco: false, asap_loco: false, asap_cr7: false },
      }),
    ),
  );
  expect(state()).toBe('preparing');
  expect(requested()).toBe('FoundationLoco');
  act(() => telemetry.packet(live({ state: 'foundationloco', requested_state: 'foundationloco' })));
  expect(state()).toBe('FoundationLoco');
  const sent = socket.sent.length;
  for (const name of ['height_up', 'height_down']) {
    const button = within(commands).getByRole('button', { name }) as HTMLButtonElement;
    expect(button.disabled).toBe(true);
    fireEvent.click(button);
  }
  expect(socket.sent).toHaveLength(sent);
  fireEvent.click(within(commands).getByRole('button', { name: 'asap_loco' }));
  expect(socket.sent.at(-1)?.action).toBe('asap_loco');
  fireEvent.click(within(commands).getByRole('button', { name: 'asap_cr7' }));
  expect(socket.sent.at(-1)?.action).toBe('asap_cr7');

  act(() => {
    setLanguage('zh-CN');
    telemetry.packet(
      live({
        state: 'fault',
        requested_state: 'foundationloco',
        actions: {
          ...actions,
          foundationloco: false,
          asap_loco: false,
          asap_cr7: false,
          clear_fault: true,
        },
      }),
    );
  });
  expect(within(commands).getByText('故障')).toBeTruthy();
  expect(within(commands).getByText('请求状态').querySelector('b')?.textContent).toBe(
    'FoundationLoco',
  );
  expect(
    (within(commands).getByRole('button', { name: 'FoundationLoco' }) as HTMLButtonElement)
      .disabled,
  ).toBe(true);

  act(() => {
    setLanguage('en');
    telemetry.packet(
      live({
        state: 'asap_loco',
        requested_state: 'asap_loco',
        actions: { ...actions, height_up: true, height_down: true },
      }),
    );
  });
  const height = within(commands).getByRole('button', { name: 'height_up' }) as HTMLButtonElement;
  expect(height.disabled).toBe(false);
  fireEvent.click(height);
  expect(socket.sent.at(-1)?.action).toBe('height_up');
});

it('opens a floating Joy, uses shoulder combinations, and clears axes/buttons when closed or unfocused', () => {
  telemetry.activateWeb();
  telemetry.packet(status({ owned: true, leased: true, active_source: 'web' }));
  render(<App />);
  fireEvent.click(screen.getByRole('button', { name: 'Open virtual Joy' }));
  const joy = screen.getByRole('dialog', { name: 'Virtual Joy' });
  fireEvent.click(within(joy).getByRole('button', { name: 'RB / R1' }));
  fireEvent.pointerDown(within(joy).getByRole('button', { name: 'X' }), {
    button: 0,
    pointerId: 1,
  });
  expect(telemetry.webInput.shoulders).toBe(2);
  expect(telemetry.webInput.buttons[2]).toBe(true);
  fireEvent.pointerCancel(within(joy).getByRole('button', { name: 'X' }), { pointerId: 1 });
  expect(telemetry.webInput.buttons[2]).toBe(false);
  const stick = within(joy).getByRole('group', { name: 'Left stick' });
  vi.spyOn(stick, 'getBoundingClientRect').mockReturnValue({
    left: 0,
    top: 0,
    width: 112,
    height: 112,
  } as DOMRect);
  fireEvent.pointerDown(stick, { button: 0, pointerId: 2, clientX: 56, clientY: 16 });
  expect(telemetry.webInput.axes[1]).toBe(1);
  fireEvent.pointerUp(stick, { pointerId: 2 });
  expect(telemetry.webInput.axes).toEqual([0, 0, 0, 0]);
  fireEvent.click(within(joy).getByRole('button', { name: 'Close virtual Joy' }));
  expect(telemetry.webInput.shoulders).toBe(0);
  act(() => window.dispatchEvent(new Event('blur')));
  expect(telemetry.webRequested).toBe(false);
  expect(socket.sent.at(-1)?.operation).toBe('release');
});

it('releases on missing control heartbeats, source changes and history without automatically reactivating', () => {
  telemetry.activateWeb();
  telemetry.packet(status({ owned: true, leased: true }));
  vi.advanceTimersByTime(300);
  expect(telemetry.webRequested).toBe(false);
  telemetry.packet(status());
  expect(telemetry.webActive).toBe(false);
  telemetry.activateWeb();
  telemetry.packet(status({ owned: true, leased: true }));
  telemetry.seek(0);
  expect(telemetry.webRequested).toBe(false);
  telemetry.live();
  telemetry.packet(status());
  telemetry.activateWeb();
  telemetry.reset('demo');
  expect(telemetry.webRequested).toBe(false);
  expect(telemetry.control).toBeUndefined();
  expect(telemetry.activateWeb()).toBe(false);
});

it('rejects malformed control state and never allows a second or disconnected client to command', () => {
  expect(decodeControlState(status({ actions: { align: 'yes' } }))).toBeUndefined();
  const other = new TelemetryStore();
  other.source = 'ros2';
  other.connection = 'CONNECTED';
  other.socket = socket as unknown as WebSocket;
  other.packet(status({ leased: true }));
  expect(other.activateWeb()).toBe(false);
  expect(other.command('align')).toBe(false);
  telemetry.activateWeb();
  telemetry.packet(status({ owned: true, leased: true }));
  telemetry.packet(status({ available: false, owned: false, leased: false }));
  expect(telemetry.webRequested).toBe(false);
  expect(telemetry.command('align')).toBe(false);
  other.dispose();
});

it('waits for activation across an older periodic status and bounds the wait', () => {
  expect(telemetry.activateWeb()).toBe(true);
  telemetry.packet(status());
  expect(telemetry.webRequested).toBe(true);
  expect(telemetry.webActive).toBe(false);
  telemetry.packet(status({ pending: true }));
  telemetry.packet(status({ owned: true, leased: true }));
  expect(telemetry.webActive).toBe(true);
  telemetry.packet(status());
  expect(telemetry.webRequested).toBe(false);
  telemetry.activateWeb();
  vi.advanceTimersByTime(300);
  expect(telemetry.webRequested).toBe(false);
  expect(socket.sent.at(-1)?.operation).toBe('release');
});

it('reports factory mode and local permission separately from browser ownership', () => {
  const send = (factory: string, local: boolean, valid = true, id?: number) =>
    telemetry.packet(status({
      runtime_mode: 'real',
      factory_mode: factory,
      factory_fsm_id: id,
      factory_mode_valid: valid,
      authority_owned: local,
      owned: !local,
      enabled: false,
    }));
  const topic = '/anakin/state';
  for (const t of [1, 1.5]) {
    telemetry.ingest({ topic, t, values: {} });
    telemetry.snapshot({ topic, t, clock: 'source', data: { sdk_publish_count: 500 * t } });
  }
  send('ai', false);
  render(<App />);
  expect(screen.getByText('Factory motion mode')).toBeTruthy();
  expect(screen.getByText('Control owner')).toBeTruthy();
  expect(screen.getByText('Factory motion state')).toBeTruthy();
  for (const [id, label] of [[0, 'Zero torque'], [1, 'Damping'], [500, 'Locomotion (Start)'], [999, 'UNKNOWN']] as const) {
    act(() => send('ai', false, true, id));
    expect(screen.getByText(`${label} · FSM ${id}`)).toBeTruthy();
  }
  act(() => send('ai', false));
  expect(screen.queryByText(/ · FSM /)).toBeNull();
  expect(screen.getByText('ai')).toBeTruthy();
  expect(screen.getByText('UNITREE')).toBeTruthy();
  expect(screen.getByText('LOWCMD RATE')).toBeTruthy();
  expect(screen.getByText('500.0')).toBeTruthy();
  expect(screen.queryByText('BASE HEIGHT')).toBeNull();
  telemetry.mode = 'HISTORY';
  expect(telemetry.authority.owner).toBe('UNKNOWN');
  telemetry.mode = 'LIVE';
  act(() => telemetry.packet(status({ runtime_mode: 'sim' })));
  expect(telemetry.authority.owner).toBe('UNKNOWN');
  act(() => telemetry.packet(status({ runtime_mode: 'sim', mode: 'sim', factory_mode: 'ai',
    factory_mode_valid: true, factory_fsm_id: 0, authority_owned: false })));
  expect(telemetry.authority).toEqual({ factory: 'ai', owner: 'UNITREE', fsmId: 0 });
  act(() => send('', true));
  expect(screen.getByText('ANAKIN (LOCAL)')).toBeTruthy();
  act(() => send('', false));
  expect(screen.getByText('UNCLAIMED')).toBeTruthy();
  act(() => send('ai', true));
  expect(screen.getByText('AUTHORITY CONFLICT')).toBeTruthy();
  act(() => send('', false, false));
  expect(telemetry.authority.owner).toBe('UNKNOWN');
  act(() => send('ai', false));
  act(() => vi.advanceTimersByTime(400));
  expect(telemetry.authority.owner).toBe('UNKNOWN');
  fireEvent.click(screen.getByRole('button', { name: 'Workbench' }));
  expect(screen.getByText('LOWCMD RATE')).toBeTruthy();
  expect(screen.queryByText('BASE HEIGHT')).toBeNull();
});

it('routes simulator buttons, combinations, sticks and keyboard through LowState only', () => {
  telemetry.activateWeb();
  telemetry.packet(status({ owned: true, leased: true, sim_remote: true, mode: 'sim', runtime_mode: 'sim' }));
  render(<App />);
  fireEvent.click(screen.getByRole('button', { name: 'Open virtual Joy' }));
  expect(socket.sent.at(-1)).toMatchObject({ operation: 'remote', keys: 0, axes: [0, 0, 0, 0] });
  const joy = within(screen.getByRole('dialog', { name: 'Virtual Joy' }));
  const button = (name: string) => joy.getByRole('button', { name });
  const keys = ['R1', 'L1', 'Start', 'Select', 'R2', 'L2', 'F1', 'F3',
    'A', 'B', 'X', 'Y', '↑', '→', '↓', '←'];
  keys.forEach((name, bit) => {
    if (bit < 2) fireEvent.click(button(name));
    else fireEvent.pointerDown(button(name), { button: 0, pointerId: 1 });
    expect(socket.sent.at(-1)).toMatchObject({ operation: 'remote', keys: 1 << bit });
    if (bit < 2) fireEvent.click(button(name));
    else fireEvent.pointerUp(button(name), { pointerId: 1 });
    expect(socket.sent.at(-1)?.keys).toBe(0);
  });
  const codes = ['KeyD', 'KeyS', 'KeyJ', 'KeyI', 'KeyQ', 'KeyE', 'KeyX'];
  for (const code of codes) fireEvent.keyDown(window, { code });
  act(() => vi.advanceTimersByTime(60));
  expect(socket.sent.at(-1)).toMatchObject({ operation: 'remote', axes: [1, -1, -1, 1], keys: 0x403 });
  for (const code of codes) fireEvent.keyUp(window, { code });
  expect(socket.sent.at(-1)).toMatchObject({ axes: [0, 0, 0, 0], keys: 0 });
  expect(socket.sent.slice(1).every((packet) => packet.operation === 'remote')).toBe(true);
  fireEvent.click(button('Close virtual Joy'));
  expect(socket.sent.at(-1)).toMatchObject({ operation: 'input', axes: [0, 0, 0, 0] });
});

it('does not replay held simulator inputs after a direct state command', () => {
  telemetry.activateWeb();
  telemetry.packet(status({ owned: true, leased: true, sim_remote: true, mode: 'sim', runtime_mode: 'sim' }));
  render(<App />);
  fireEvent.click(screen.getByRole('button', { name: 'Open virtual Joy' }));
  fireEvent.keyDown(window, { code: 'KeyW' });
  fireEvent.keyDown(window, { code: 'KeyE' });
  expect(socket.sent.at(-1)).toMatchObject({ operation: 'remote', keys: 1, axes: [0, 1, 0, 0] });
  const commands = screen.getByRole('complementary', { name: 'Web commands' });
  const first = socket.sent.length;
  fireEvent.click(within(commands).getByRole('button', { name: 'disarmed' }));
  expect(screen.queryByRole('dialog', { name: 'Virtual Joy' })).toBeNull();
  act(() => vi.advanceTimersByTime(120));
  const after = socket.sent.slice(first);
  expect(after.filter((packet) => packet.action === 'disarmed')).toHaveLength(1);
  expect(after.length).toBeGreaterThan(1);
  for (const packet of after) {
    expect(packet).toMatchObject({ operation: 'input', axes: [0, 0, 0, 0], shoulders: 0 });
  }
});
