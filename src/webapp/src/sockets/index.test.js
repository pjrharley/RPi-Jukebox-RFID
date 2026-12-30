import { initSockets, socketRequest } from './index';
import {
  afterEach,
  beforeEach,
  describe,
  expect,
  test,
  vi,
} from 'vitest';

vi.mock('uuid', () => ({
  v4: () => 'request-id',
}));

class FakeWebSocket {
  static instances = [];

  constructor(url) {
    this.url = url;
    this.readyState = 0;
    this.sent = [];
    FakeWebSocket.instances.push(this);
  }

  open() {
    this.readyState = 1;
    this.onopen();
  }

  message(message) {
    this.onmessage({ data: JSON.stringify(message) });
  }

  send(message) {
    this.sent.push(JSON.parse(message));
  }

  close() {
    this.readyState = 3;
    if (this.onclose) {
      this.onclose();
    }
  }
}

const rpcResponse = (body, options = {}) => ({
  ok: options.ok ?? true,
  status: options.status ?? 200,
  text: vi.fn().mockResolvedValue(JSON.stringify(body)),
});

describe('socketRequest', () => {
  beforeEach(() => {
    global.fetch = vi.fn();
  });

  afterEach(() => {
    vi.useRealTimers();
    delete global.fetch;
  });

  test('posts RPC requests and returns the result', async () => {
    fetch.mockResolvedValue(rpcResponse({
      id: 'request-id',
      result: 12,
    }));

    await expect(
      socketRequest('volume', 'ctrl', 'get_volume', { channel: 1 })
    ).resolves.toBe(12);

    expect(fetch).toHaveBeenCalledWith('/api/v1/rpc', expect.objectContaining({
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
    }));
    expect(JSON.parse(fetch.mock.calls[0][1].body)).toEqual({
      id: 'request-id',
      package: 'volume',
      plugin: 'ctrl',
      method: 'get_volume',
      kwargs: { channel: 1 },
    });
  });

  test('returns RPC and HTTP errors', async () => {
    fetch.mockResolvedValueOnce(rpcResponse({
      id: 'request-id',
      error: { message: 'plugin failed' },
    }));
    await expect(socketRequest('p', 'f', null, {})).rejects.toBe('plugin failed');

    fetch.mockResolvedValueOnce(rpcResponse(
      { error: 'bad request' },
      { ok: false, status: 400 },
    ));
    await expect(socketRequest('p', 'f', null, {}))
      .rejects.toBe('RPC request failed with HTTP 400.');
  });

  test('rejects mismatched response IDs', async () => {
    fetch.mockResolvedValue(rpcResponse({
      id: 'different-id',
      result: null,
    }));

    await expect(socketRequest('p', 'f', null, {}))
      .rejects.toBe('Received RPC response ID does not match sender ID.');
  });

  test('aborts requests after 15 seconds', async () => {
    vi.useFakeTimers();
    fetch.mockImplementation((url, { signal }) => (
      new Promise((resolve, reject) => {
        signal.addEventListener('abort', () => {
          const error = new Error('aborted');
          error.name = 'AbortError';
          reject(error);
        });
      })
    ));

    const request = socketRequest('p', 'f', null, {});
    const rejection = expect(request).rejects.toBe('Request timed out');
    await vi.advanceTimersByTimeAsync(15000);

    await rejection;
  });
});

describe('initSockets', () => {
  beforeEach(() => {
    vi.useFakeTimers();
    FakeWebSocket.instances = [];
    global.WebSocket = FakeWebSocket;
  });

  afterEach(() => {
    vi.useRealTimers();
    delete global.WebSocket;
  });

  test('subscribes, decodes events, and applies revocations', () => {
    let state = {};
    const setState = updater => {
      state = updater(state);
    };
    const cleanup = initSockets({
      events: ['player'],
      setState,
    });
    const socket = FakeWebSocket.instances[0];

    expect(socket.url).toBe('ws://localhost/api/v1/events');
    socket.open();
    expect(socket.sent).toEqual([{
      type: 'subscribe',
      topics: ['player'],
    }]);

    socket.message({
      type: 'event',
      topic: 'player.status',
      data: false,
    });
    expect(state).toEqual({ 'player.status': false });

    socket.message({
      type: 'revoke',
      topic: 'player.status',
    });
    expect(state).toEqual({});

    cleanup();
    expect(socket.sent[1]).toEqual({
      type: 'unsubscribe',
      topics: ['player'],
    });
  });

  test('reconnects with exponential delay and resubscribes', () => {
    const cleanup = initSockets({
      events: ['core', 'volume'],
      setState: vi.fn(),
    });
    const first = FakeWebSocket.instances[0];
    first.open();
    first.close();

    vi.advanceTimersByTime(999);
    expect(FakeWebSocket.instances).toHaveLength(1);
    vi.advanceTimersByTime(1);
    expect(FakeWebSocket.instances).toHaveLength(2);

    const second = FakeWebSocket.instances[1];
    second.open();
    expect(second.sent).toEqual([{
      type: 'subscribe',
      topics: ['core', 'volume'],
    }]);

    cleanup();
  });

  const setVisibility = (state) => {
    Object.defineProperty(document, 'visibilityState', { configurable: true, get: () => state });
    document.dispatchEvent(new Event('visibilitychange'));
  };

  test('reopens the connection when the page is shown after a while in the background', () => {
    const cleanup = initSockets({ events: ['rfid'], setState: vi.fn() });
    const first = FakeWebSocket.instances[0];
    first.open();

    // A short switch away keeps the connection
    setVisibility('hidden');
    vi.advanceTimersByTime(5000);
    setVisibility('visible');
    expect(FakeWebSocket.instances).toHaveLength(1);

    // After a longer time the connection may be dead without the page knowing
    setVisibility('hidden');
    vi.advanceTimersByTime(10000);
    setVisibility('visible');
    expect(first.readyState).toBe(3);
    expect(FakeWebSocket.instances).toHaveLength(2);
    const second = FakeWebSocket.instances[1];
    second.open();
    expect(second.sent).toEqual([{ type: 'subscribe', topics: ['rfid'] }]);

    // The replaced connection is detached: nothing it receives reaches the page
    expect(first.onmessage).toBeNull();
    expect(first.onopen).toBeNull();

    cleanup();
    setVisibility('visible');
  });

  test('gives up a connection attempt that does not open and retries', () => {
    const cleanup = initSockets({ events: ['core'], setState: vi.fn() });
    const stuck = FakeWebSocket.instances[0];

    vi.advanceTimersByTime(10000);
    expect(stuck.readyState).toBe(3);
    expect(stuck.onmessage).toBeNull();
    vi.advanceTimersByTime(1000);
    expect(FakeWebSocket.instances).toHaveLength(2);

    FakeWebSocket.instances[1].open();
    expect(FakeWebSocket.instances[1].sent).toEqual([{ type: 'subscribe', topics: ['core'] }]);
    cleanup();
  });

  test('reconnects a visible page that hears nothing for a minute', () => {
    const setState = vi.fn();
    setVisibility('visible');
    const cleanup = initSockets({ events: ['host'], setState });
    const first = FakeWebSocket.instances[0];
    first.open();

    // Regular messages keep the connection
    for (let i = 0; i < 8; i += 1) {
      vi.advanceTimersByTime(15000);
      first.message({ type: 'event', topic: 'host.temperature.cpu', data: '45' });
    }
    expect(FakeWebSocket.instances).toHaveLength(1);

    // A minute of silence: the connection is replaced at the next check
    vi.advanceTimersByTime(60000);
    expect(first.readyState).toBe(3);
    expect(FakeWebSocket.instances).toHaveLength(2);
    cleanup();
  });

  test('a hidden page keeps a silent connection', () => {
    const cleanup = initSockets({ events: ['host'], setState: vi.fn() });
    FakeWebSocket.instances[0].open();
    setVisibility('hidden');
    vi.advanceTimersByTime(120000);
    expect(FakeWebSocket.instances).toHaveLength(1);
    cleanup();
    setVisibility('visible');
  });

  test('reconnects at once when the page is shown or the network returns while waiting to retry', () => {
    const cleanup = initSockets({ events: ['core'], setState: vi.fn() });
    FakeWebSocket.instances[0].open();
    FakeWebSocket.instances[0].close();
    expect(FakeWebSocket.instances).toHaveLength(1);

    setVisibility('visible');
    expect(FakeWebSocket.instances).toHaveLength(2);

    FakeWebSocket.instances[1].open();
    window.dispatchEvent(new Event('online'));
    expect(FakeWebSocket.instances).toHaveLength(3);
    FakeWebSocket.instances[2].open();
    // The pending retry was cancelled: no extra connection later
    vi.advanceTimersByTime(30000);
    expect(FakeWebSocket.instances).toHaveLength(3);

    cleanup();
  });
});
