import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { Topic } from 'roslib';

const DEFAULT_TARGETS = [
  { id: 'box_a', label: 'Box A', color: 'red', shape: 'box' },
  { id: 'box_b', label: 'Box B', color: 'blue', shape: 'box' },
  { id: 'box_c', label: 'Box C', color: 'green', shape: 'box' },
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
  const [commandError, setCommandError] = useState('');
  const [imageNonce, setImageNonce] = useState(0);
  const commandTopicRef = useRef(null);
  const imageLoadedRef = useRef(false);
  const [imageLive, setImageLive] = useState(false);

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
      try {
        setStatus(JSON.parse(message.data));
      } catch {
        // Ignore malformed status frames.
      }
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
  }, [ros]);

  const publishCommand = useCallback((payload) => {
    const topic = commandTopicRef.current;
    if (!topic) {
      setCommandError('Not connected to rosbridge');
      return false;
    }
    topic.publish({ data: JSON.stringify(payload) });
    setCommandError('');
    return true;
  }, []);

  const startSearch = useCallback(
    (targetId) => {
      publishCommand({ action: 'search', target: targetId });
    },
    [publishCommand]
  );

  const handleStop = useCallback(() => {
    publishCommand({ action: 'stop' });
  }, [publishCommand]);

  const state = status?.state || 'idle';
  const active = ACTIVE_STATES.has(state);
  const target = status?.target || {};
  const targets =
    Array.isArray(status?.targets) && status.targets.length > 0
      ? status.targets
      : DEFAULT_TARGETS;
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
            Pick a box → room-by-room Nav2 + 360° OpenCV perception scan
          </p>
        </div>
        <span className={stateChipClass(state)}>
          {STATE_LABELS[state] || state}
        </span>
      </div>

      <div className="search-top">
        <div className="search-targets">
          <div className="target-grid">
            {targets.map((item) => (
              <button
                key={item.id}
                type="button"
                className={`target-button ${
                  target.id === item.id ? 'selected' : ''
                }`}
                disabled={!connected || active}
                onClick={() => startSearch(item.id)}
              >
                <span
                  className="target-dot"
                  style={{ background: colorDot(item.color) }}
                />
                <span className="target-text">
                  <strong>{item.label}</strong>
                  <span>
                    {item.color} {item.shape}
                  </span>
                </span>
              </button>
            ))}
          </div>

          <button
            type="button"
            className="btn btn-danger search-stop"
            disabled={!connected || !active}
            onClick={handleStop}
          >
            Stop search
          </button>

          {commandError && (
            <p className="nav-message status-text-failed">{commandError}</p>
          )}
          <p className="hint">
            Each button publishes a target id (<code>box_a</code>,{' '}
            <code>box_b</code>, <code>box_c</code>) to{' '}
            <code>/search_command</code>. The C++ mission manager drives the
            rooms with Nav2, scans 360° with OpenCV colour/shape perception,
            keeps every detection in semantic memory and stops when the box is
            found — or reports <code>not_found</code> after all five rooms.
          </p>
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
              <span className="stat-label">Command</span>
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
                {found.label ? `${found.label} · ` : ''}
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
