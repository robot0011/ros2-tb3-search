import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { Topic } from 'roslib';

const PRESETS = [
  { label: 'red box', text: 'cari kotak merah' },
  { label: 'blue box', text: 'cari kotak biru' },
  { label: 'green cylinder', text: 'cari silinder hijau' },
  { label: 'blue cylinder', text: 'cari silinder biru' },
  { label: 'yellow cylinder', text: 'cari silinder kuning' },
  { label: 'orange box', text: 'cari kotak oranye' },
];

const ACTIVE_STATES = new Set(['navigating', 'spinning']);
const STATE_LABELS = {
  idle: 'Idle',
  navigating: 'Navigating',
  spinning: 'Scanning',
  found: 'Found',
  not_found: 'Not found',
  canceled: 'Stopped',
  error: 'Error',
};

function stateChipClass(state) {
  if (state === 'found') return 'chip chip-ok';
  if (state === 'navigating' || state === 'spinning') return 'chip chip-warn';
  if (state === 'not_found' || state === 'error') return 'chip chip-err';
  if (state === 'canceled') return 'chip chip-wait';
  return 'chip';
}

function messageClass(message) {
  const classes = ['chat-msg', message.role];
  if (message.state === 'found') classes.push('chat-found');
  else if (message.state === 'error' || message.state === 'not_found') {
    classes.push('chat-err');
  } else if (message.state === 'canceled') classes.push('chat-canceled');
  else if (message.state === 'navigating' || message.state === 'spinning') {
    classes.push('chat-active');
  }
  return classes.join(' ');
}

const GREETING =
  'Hi! I am TB3, your search robot. Tell me what to find — try ' +
  '"cari kotak merah" or "find blue cylinder", or type "stop" to cancel.';

function colorDot(color) {
  switch (color) {
    case 'red':
      return '#ef4444';
    case 'green':
      return '#22c55e';
    case 'blue':
      return '#3b82f6';
    case 'yellow':
      return '#eab308';
    case 'orange':
      return '#f97316';
    default:
      return '#94a3b8';
  }
}

export default function SearchPanel({ ros, connected, videoBase }) {
  const [status, setStatus] = useState(null);
  const [detections, setDetections] = useState([]);
  const [text, setText] = useState('');
  const [lastError, setLastError] = useState('');
  const [imageNonce, setImageNonce] = useState(0);
  const [messages, setMessages] = useState(() => [
    { id: 0, role: 'bot', state: 'idle', text: GREETING },
  ]);
  const commandTopicRef = useRef(null);
  const imageLoadedRef = useRef(false);
  const messageIdRef = useRef(1);
  const lastStatusKeyRef = useRef('');
  const awaitingCommandRef = useRef('');
  const chatLogRef = useRef(null);
  const [imageLive, setImageLive] = useState(false);

  const pushMessage = useCallback((message) => {
    setMessages((previous) => [
      ...previous.slice(-79),
      { id: messageIdRef.current++, ...message },
    ]);
  }, []);

  useEffect(() => {
    if (!ros) {
      commandTopicRef.current = null;
      return undefined;
    }
    const commandTopic = new Topic({
      ros,
      name: '/search_command',
      messageType: 'std_msgs/msg/String',
    });
    commandTopicRef.current = commandTopic;

    const statusTopic = new Topic({
      ros,
      name: '/search_status',
      messageType: 'std_msgs/msg/String',
    });
    statusTopic.subscribe((message) => {
      let payload;
      try {
        payload = JSON.parse(message.data);
      } catch {
        return; // Ignore malformed status frames.
      }
      setStatus(payload);

      const state = payload.state || '';
      const textValue = (payload.message || '').trim();
      if (!textValue || state === 'idle') return;

      // Wait for the status produced after our chat command so stale periodic
      // status frames from a previous mission do not appear as replies.
      const pending = awaitingCommandRef.current;
      if (pending) {
        if ((payload.command || '') !== pending) return;
        awaitingCommandRef.current = '';
      }

      const key = `${state}|${textValue}|${payload.command || ''}`;
      if (key === lastStatusKeyRef.current) return;
      lastStatusKeyRef.current = key;
      pushMessage({ role: 'bot', state, text: textValue });
    });

    const detectionsTopic = new Topic({
      ros,
      name: '/perception/detections',
      messageType: 'std_msgs/msg/String',
    });
    detectionsTopic.subscribe((message) => {
      try {
        const payload = JSON.parse(message.data);
        setDetections(payload.detections || []);
      } catch {
        // Ignore malformed detection frames.
      }
    });

    return () => {
      commandTopicRef.current = null;
      try {
        statusTopic.unsubscribe();
        detectionsTopic.unsubscribe();
      } catch {
        // already closed
      }
    };
  }, [ros, pushMessage]);

  const publishCommand = useCallback(
    (payload, chatText) => {
      const topic = commandTopicRef.current;
      const trimmed = (chatText || '').trim();
      if (!topic) {
        setLastError('Not connected to rosbridge');
        pushMessage({
          role: 'bot',
          state: 'error',
          text: 'Not connected to rosbridge yet. Waiting for reconnection…',
        });
        return false;
      }
      // The mission manager reports stop words (stop/batal/berhenti/cancel)
      // with command "stop"; keep that as the expected status command.
      const words = trimmed
        .toLowerCase()
        .replace(/[^a-z0-9]+/g, ' ')
        .trim()
        .split(/\s+/);
      const isStop =
        words.includes('stop') ||
        words.includes('batal') ||
        words.includes('berhenti') ||
        words.includes('cancel');
      awaitingCommandRef.current = isStop ? 'stop' : trimmed;
      lastStatusKeyRef.current = '';
      if (trimmed) {
        pushMessage({ role: 'user', text: trimmed });
      }
      topic.publish({ data: JSON.stringify(payload) });
      setLastError('');
      return true;
    },
    [pushMessage]
  );

  const sendText = useCallback(
    (value) => {
      const trimmed = value.trim();
      if (!trimmed) {
        setLastError('Type a request first, e.g. "cari kotak merah"');
        return false;
      }
      return publishCommand({ text: trimmed }, trimmed);
    },
    [publishCommand]
  );

  const handleSubmit = useCallback(
    (event) => {
      event.preventDefault();
      if (sendText(text)) setText('');
    },
    [sendText, text]
  );

  const handleStop = useCallback(() => {
    publishCommand({ action: 'stop' }, 'stop');
  }, [publishCommand]);

  useEffect(() => {
    const log = chatLogRef.current;
    if (log) log.scrollTop = log.scrollHeight;
  }, [messages]);

  const state = status?.state || 'idle';
  const active = ACTIVE_STATES.has(state);
  const target = status?.target || {};
  const rooms = status?.rooms || [];
  const memory = status?.memory || [];
  const found = status?.found;

  const videoSrc = useMemo(() => {
    if (!videoBase) return '';
    const base = videoBase.replace(/\/$/, '');
    return `${base}/stream?topic=/perception/annotated&type=mjpeg&width=640&quality=75&_=${imageNonce}`;
  }, [videoBase, imageNonce]);

  useEffect(() => {
    imageLoadedRef.current = false;
    setImageLive(false);
    const timer = setTimeout(() => {
      if (!imageLoadedRef.current) setImageLive(false);
    }, 4000);
    return () => clearTimeout(timer);
  }, [videoSrc]);

  const sortedMemory = [...memory].sort(
    (a, b) => b.confidence - a.confidence || b.count - a.count
  );

  return (
    <section className="card search-card">
      <div className="card-head">
        <div>
          <h2>Object Search</h2>
          <p className="muted">
            Chat with the robot → room-by-room Nav2 + 360° perception scan
          </p>
        </div>
        <span className={stateChipClass(state)}>
          {STATE_LABELS[state] || state}
        </span>
      </div>

      <div className="search-top">
        <div className="search-chat">
          <div
            className="chat-log"
            ref={chatLogRef}
            role="log"
            aria-live="polite"
            aria-label="Object search assistant conversation"
          >
            {messages.map((message) => (
              <div key={message.id} className={messageClass(message)}>
                {message.role === 'bot' && (
                  <span className="chat-bot-tag" aria-hidden="true">
                    TB3
                  </span>
                )}
                <span>{message.text}</span>
              </div>
            ))}
          </div>

          <form className="chat-composer" onSubmit={handleSubmit}>
            <input
              type="text"
              className="search-input"
              value={text}
              onChange={(event) => setText(event.target.value)}
              placeholder='Chat with the robot: "cari kotak merah" / "find blue cylinder"'
              aria-label="Chat message to the search robot"
              autoComplete="off"
              disabled={!connected}
            />
            <button
              type="submit"
              className="btn btn-primary"
              disabled={!connected}
            >
              Send
            </button>
            <button
              type="button"
              className="btn btn-danger"
              disabled={!connected || !active}
              onClick={handleStop}
            >
              Stop
            </button>
          </form>

          <div className="preset-row chat-quick">
            <span className="stat-label">Quick asks</span>
            <div className="preset-buttons">
              {PRESETS.map((preset) => (
                <button
                  key={preset.text}
                  type="button"
                  className="btn btn-small"
                  disabled={!connected}
                  onClick={() => sendText(preset.text)}
                >
                  {preset.label}
                </button>
              ))}
            </div>
          </div>
          <p className="hint">
            Ask in Indonesian or English, e.g. <code>cari kotak merah</code>,{' '}
            <code>tolong carikan silinder biru</code>, or <code>find green
            cylinder</code>; say <code>stop</code> to cancel. The offline
            parser maps colour + shape (kotak/box, silinder/cylinder) to a
            deterministic mission; Nav2 and the C++ search node stay in
            control of the robot.
          </p>
          {lastError && <p className="nav-message status-text-failed">{lastError}</p>}
        </div>

        <div className="search-annotated">
          <div className="camera-frame">
            <img
              key={videoSrc}
              src={videoSrc}
              alt="Annotated perception stream"
              onLoad={() => {
                imageLoadedRef.current = true;
                setImageLive(true);
              }}
              onError={() => setImageLive(false)}
            />
            {!imageLive && (
              <div className="camera-overlay">
                <span>Waiting for annotated perception stream…</span>
              </div>
            )}
          </div>
          <div className="detection-strip">
            {detections.length === 0 ? (
              <span className="hint">No colour blobs in the current frame.</span>
            ) : (
              detections.map((det, index) => (
                <span
                  key={`${det.color}-${det.shape}-${index}`}
                  className="detection-chip"
                >
                  <i style={{ background: colorDot(det.color) }} />
                  {det.color} {det.shape}
                  <em>{Math.round((det.confidence || 0) * 100)}%</em>
                </span>
              ))
            )}
          </div>
        </div>
      </div>

      <div className="search-body">
        <div className="search-status-panel">
          <div className="search-summary">
            <div>
              <span className="stat-label">Request</span>
              <strong>{status?.command || '—'}</strong>
            </div>
            <div>
              <span className="stat-label">Target</span>
              <strong>
                {target.label ? (
                  <>
                    <i
                      className="detection-dot"
                      style={{ background: colorDot(target.color) }}
                    />
                    {target.label}
                  </>
                ) : (
                  '—'
                )}
              </strong>
            </div>
            <div>
              <span className="stat-label">Room</span>
              <strong>{status?.current_room || '—'}</strong>
            </div>
          </div>

          {status?.message && (
            <p
              className={`nav-message ${
                state === 'found'
                  ? 'status-text-succeeded'
                  : state === 'error' || state === 'not_found'
                  ? 'status-text-failed'
                  : ''
              }`}
            >
              {status.message}
            </p>
          )}

          <div className="room-list">
            {rooms.map((room) => (
              <span
                key={room.name}
                className={`room-pill ${
                  room.current ? 'current' : room.visited ? 'visited' : ''
                }`}
              >
                {room.name}
              </span>
            ))}
          </div>

          {found && (
            <div className="found-box">
              <span className="stat-label">Confirmed finding</span>
              <strong>
                <i
                  className="detection-dot"
                  style={{ background: colorDot(found.color) }}
                />
                {found.color} {found.shape} in {found.room}
              </strong>
              <span className="hint">
                confidence {Math.round((found.confidence || 0) * 100)}% ·
                bearing {Number(found.bearing_deg || 0).toFixed(1)}° · robot
                pose ({Number(found.robot_x || 0).toFixed(2)},{' '}
                {Number(found.robot_y || 0).toFixed(2)})
              </span>
            </div>
          )}
        </div>

        <div className="search-memory-panel">
          <div className="memory-head">
            <span className="stat-label">Semantic memory ({memory.length})</span>
            <button
              type="button"
              className="btn btn-small"
              onClick={() => setImageNonce((value) => value + 1)}
            >
              Reload stream
            </button>
          </div>
          {sortedMemory.length === 0 ? (
            <p className="hint">
              Detections collected while each room is scanned will appear here
              with the room name, confidence and bearing.
            </p>
          ) : (
            <div className="memory-list">
              {sortedMemory.map((item) => (
                <div
                  key={`${item.room}-${item.color}-${item.shape}`}
                  className="memory-row"
                >
                  <span className="memory-label">
                    <i
                      className="detection-dot"
                      style={{ background: colorDot(item.color) }}
                    />
                    {item.color} {item.shape}
                  </span>
                  <span className="memory-room">{item.room}</span>
                  <span className="memory-conf">
                    {Math.round((item.confidence || 0) * 100)}%
                  </span>
                  <span className="memory-bearing">
                    {Number(item.bearing_deg || 0).toFixed(0)}°
                  </span>
                  <span className="memory-count">×{item.count}</span>
                </div>
              ))}
            </div>
          )}
        </div>
      </div>
    </section>
  );
}
