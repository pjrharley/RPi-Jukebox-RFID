import { v4 as uuidv4 } from 'uuid';

import {
  PUBSUB_ENDPOINT,
  REQRES_ENDPOINT,
} from '../config';
import {
  decodeMessage,
  decodePubSubMessage,
  encodeMessage,
  preparePayload
} from './utils';

const REQUEST_TIMEOUT_MS = 15000;
const RECONNECT_MIN_MS = 1000;
const RECONNECT_MAX_MS = 30000;
// Phones and sleeping laptops drop connections without telling the page: after this long
// in the background, the connection is reopened when the page is shown again
const STALE_AFTER_HIDDEN_MS = 10000;
// A connection attempt that has not opened after this long is given up and retried
const CONNECT_TIMEOUT_MS = 10000;
// The box publishes regularly (e.g. the CPU temperature every few seconds): a visible page that
// hears nothing for this long reconnects, as its connection is broken without the page knowing
const SILENT_AFTER_MS = 60000;
const WATCHDOG_INTERVAL_MS = 15000;

let eventSocket = null;
let reconnectTimer = null;
let reconnectDelay = RECONNECT_MIN_MS;
const eventListeners = new Set();
let hiddenSince = null;
let lifecycleListening = false;
let lastMessageAt = 0;
let watchdogTimer = null;

const currentTopics = () => (
  new Set(
    Array.from(eventListeners)
      .flatMap(({ events }) => events)
  )
);

const sendSubscription = (type, topics) => {
  if (eventSocket === null || eventSocket.readyState !== 1 || topics.length === 0) {
    return;
  }
  eventSocket.send(encodeMessage({ type, topics }));
};

const eventSocketUrl = () => {
  const url = new URL(PUBSUB_ENDPOINT, window.location.href);
  url.protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
  return url.toString();
};

const dispatchEvent = (message) => {
  const { type, topic, data, error } = decodePubSubMessage(message);
  if (error) {
    console.error(`[Events]: ${error}`);
    return;
  }

  eventListeners.forEach(({ setState, events }) => {
    if (!events.some(subscription => topic.startsWith(subscription))) {
      return;
    }

    if (type === 'revoke') {
      setState(state => {
        const nextState = { ...state };
        delete nextState[topic];
        return nextState;
      });
    }
    else {
      setState(state => ({ ...state, [topic]: data }));
    }
  });
};

function scheduleReconnect() {
  if (reconnectTimer !== null || eventListeners.size === 0) {
    return;
  }
  reconnectTimer = setTimeout(() => {
    reconnectTimer = null;
    connectEventSocket();
  }, reconnectDelay);
  reconnectDelay = Math.min(reconnectDelay * 2, RECONNECT_MAX_MS);
}

// Detach a connection from the page and close it: nothing it does later reaches the page,
// even if the browser keeps it open
function dropSocket(socket) {
  socket.onopen = null;
  socket.onmessage = null;
  socket.onerror = null;
  socket.onclose = null;
  try {
    socket.close();
  }
  catch {
    // Closing a broken connection may fail; it is detached anyway
  }
}

function connectEventSocket() {
  if (
    eventListeners.size === 0 ||
    (eventSocket !== null && [0, 1].includes(eventSocket.readyState))
  ) {
    return;
  }

  const socket = new WebSocket(eventSocketUrl());
  eventSocket = socket;

  setTimeout(() => {
    if (eventSocket === socket && socket.readyState === 0) {
      eventSocket = null;
      dropSocket(socket);
      scheduleReconnect();
    }
  }, CONNECT_TIMEOUT_MS);

  socket.onopen = () => {
    if (eventSocket !== socket) {
      return;
    }
    reconnectDelay = RECONNECT_MIN_MS;
    lastMessageAt = Date.now();
    sendSubscription('subscribe', Array.from(currentTopics()));
  };

  socket.onmessage = ({ data }) => {
    if (eventSocket === socket) {
      lastMessageAt = Date.now();
      dispatchEvent(data);
    }
  };

  socket.onerror = () => {
    if (eventSocket === socket && socket.readyState < 2) {
      socket.close();
    }
  };

  socket.onclose = () => {
    if (eventSocket !== socket) {
      return;
    }
    eventSocket = null;
    scheduleReconnect();
  };
}

// Close the current connection, if any, and open a new one now
function reconnectNow() {
  if (eventListeners.size === 0) {
    return;
  }
  if (reconnectTimer !== null) {
    clearTimeout(reconnectTimer);
    reconnectTimer = null;
  }
  reconnectDelay = RECONNECT_MIN_MS;
  if (eventSocket !== null) {
    const socket = eventSocket;
    eventSocket = null;
    dropSocket(socket);
  }
  connectEventSocket();
}

const checkSilence = () => {
  if (
    eventSocket !== null &&
    eventSocket.readyState === 1 &&
    document.visibilityState !== 'hidden' &&
    Date.now() - lastMessageAt >= SILENT_AFTER_MS
  ) {
    reconnectNow();
  }
};

const startWatchdog = () => {
  if (watchdogTimer === null && typeof document !== 'undefined') {
    watchdogTimer = setInterval(checkSilence, WATCHDOG_INTERVAL_MS);
  }
};

const stopWatchdog = () => {
  if (watchdogTimer !== null) {
    clearInterval(watchdogTimer);
    watchdogTimer = null;
  }
};

const handleVisibilityChange = () => {
  if (document.visibilityState === 'hidden') {
    hiddenSince = Date.now();
    return;
  }
  const wasHiddenFor = hiddenSince === null ? 0 : Date.now() - hiddenSince;
  hiddenSince = null;
  if (wasHiddenFor >= STALE_AFTER_HIDDEN_MS || eventSocket === null) {
    reconnectNow();
  }
};

const listenToPageLifecycle = () => {
  if (lifecycleListening || typeof document === 'undefined') {
    return;
  }
  lifecycleListening = true;
  document.addEventListener('visibilitychange', handleVisibilityChange);
  window.addEventListener('online', reconnectNow);
};

const initSockets = ({ setState, events = [] }) => {
  const previousTopics = currentTopics();
  const listener = { setState, events: [...events] };
  eventListeners.add(listener);
  listenToPageLifecycle();
  startWatchdog();
  const addedTopics = events.filter(topic => !previousTopics.has(topic));

  connectEventSocket();
  sendSubscription('subscribe', addedTopics);

  return () => {
    eventListeners.delete(listener);
    const remainingTopics = currentTopics();
    const removedTopics = events.filter(topic => !remainingTopics.has(topic));
    sendSubscription('unsubscribe', removedTopics);

    if (eventListeners.size === 0) {
      stopWatchdog();
      if (reconnectTimer !== null) {
        clearTimeout(reconnectTimer);
        reconnectTimer = null;
      }
      if (eventSocket !== null) {
        const socket = eventSocket;
        eventSocket = null;
        dropSocket(socket);
      }
    }
  };
};

const socketRequest = async (_package, plugin, method, kwargs) => {
  const requestId = uuidv4();
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), REQUEST_TIMEOUT_MS);
  const payload = preparePayload(
    requestId,
    _package,
    plugin,
    method,
    kwargs,
  );

  try {
    const response = await fetch(REQRES_ENDPOINT, {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json',
      },
      body: encodeMessage(payload),
      signal: controller.signal,
    });
    const body = await response.text();

    if (!response.ok) {
      return Promise.reject(`RPC request failed with HTTP ${response.status}.`);
    }

    const { id, error, result } = decodeMessage(body);
    if (error && error.message) {
      return Promise.reject(error.message);
    }
    if (id !== requestId) {
      return Promise.reject('Received RPC response ID does not match sender ID.');
    }
    return result;
  }
  catch (error) {
    if (error && error.name === 'AbortError') {
      return Promise.reject('Request timed out');
    }
    throw error;
  }
  finally {
    clearTimeout(timeout);
  }
};

export {
  initSockets,
  socketRequest,
};
