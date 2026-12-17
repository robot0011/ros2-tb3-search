import { useCallback, useEffect, useRef, useState } from 'react';
import { Topic } from 'roslib';

const KEY_DIRECTIONS = {
  w: 'forward',
  W: 'forward',
  ArrowUp: 'forward',
  s: 'backward',
  S: 'backward',
  ArrowDown: 'backward',
  a: 'left',
  A: 'left',
  ArrowLeft: 'left',
  d: 'right',
  D: 'right',
  ArrowRight: 'right',
};

export default function TeleopPanel({
  ros,
  resetNonce,
  onTeleopStart,
}) {
  const [linearSpeed, setLinearSpeed] = useState(0.15);
  const [angularSpeed, setAngularSpeed] = useState(0.9);
  const [activeDirs, setActiveDirs] = useState([]);

  const topicRef = useRef(null);
  const dirsRef = useRef(new Set());
  const timerRef = useRef(null);
  const speedRef = useRef({ linear: 0.15, angular: 0.9 });
  const onTeleopStartRef = useRef(onTeleopStart);

  useEffect(() => {
    onTeleopStartRef.current = onTeleopStart;
  }, [onTeleopStart]);

  const publishCommand = useCallback(() => {
    const topic = topicRef.current;
    if (!topic) return;
    const dirs = dirsRef.current;
    const forward = dirs.has('forward') ? 1 : 0;
    const backward = dirs.has('backward') ? 1 : 0;
    const left = dirs.has('left') ? 1 : 0;
    const right = dirs.has('right') ? 1 : 0;
    const linear = (forward - backward) * speedRef.current.linear;
    const angular = (left - right) * speedRef.current.angular;
    topic.publish({
      linear: { x: linear, y: 0, z: 0 },
      angular: { x: 0, y: 0, z: angular },
    });
  }, []);

  const stopAll = useCallback(() => {
    dirsRef.current.clear();
    if (timerRef.current) {
      clearInterval(timerRef.current);
      timerRef.current = null;
    }
    setActiveDirs([]);
    const topic = topicRef.current;
    if (topic) {
      topic.publish({
        linear: { x: 0, y: 0, z: 0 },
        angular: { x: 0, y: 0, z: 0 },
      });
    }
  }, []);

  const addDirection = useCallback(
    (dir) => {
      if (!topicRef.current) return;
      if (dirsRef.current.size === 0) {
        onTeleopStartRef.current?.();
      }
      dirsRef.current.add(dir);
      setActiveDirs(Array.from(dirsRef.current));
      publishCommand();
      if (!timerRef.current) {
        timerRef.current = setInterval(publishCommand, 100);
      }
    },
    [publishCommand]
  );

  const removeDirection = useCallback(
    (dir) => {
      if (!dirsRef.current.has(dir)) return;
      dirsRef.current.delete(dir);
      setActiveDirs(Array.from(dirsRef.current));
      if (dirsRef.current.size === 0) {
        stopAll();
      } else {
        publishCommand();
      }
    },
    [publishCommand, stopAll]
  );

  useEffect(() => {
    if (!ros) {
      topicRef.current = null;
      stopAll();
      return undefined;
    }
    const topic = new Topic({
      ros,
      name: '/cmd_vel_raw',
      messageType: 'geometry_msgs/msg/Twist',
    });
    topicRef.current = topic;
    return () => {
      stopAll();
      try {
        topic.unadvertise();
      } catch {
        // rosbridge connection may already be gone
      }
      topicRef.current = null;
    };
  }, [ros, stopAll]);

  useEffect(() => {
    if (resetNonce > 0) stopAll();
  }, [resetNonce, stopAll]);

  useEffect(() => {
    const isTypingTarget = (target) => {
      if (!target || !(target instanceof HTMLElement)) return false;
      const tag = target.tagName;
      return (
        tag === 'INPUT' ||
        tag === 'TEXTAREA' ||
        tag === 'SELECT' ||
        target.isContentEditable
      );
    };
    const onKeyDown = (event) => {
      if (isTypingTarget(event.target)) return;
      if (event.ctrlKey || event.metaKey || event.altKey) return;
      const dir = KEY_DIRECTIONS[event.key];
      if (dir) {
        event.preventDefault();
        if (!event.repeat) addDirection(dir);
      } else if (event.code === 'Space') {
        event.preventDefault();
        stopAll();
      }
    };
    const onKeyUp = (event) => {
      const dir = KEY_DIRECTIONS[event.key];
      if (dir) {
        event.preventDefault();
        removeDirection(dir);
      }
    };
    const onBlur = () => stopAll();
    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    window.addEventListener('blur', onBlur);
    return () => {
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
      window.removeEventListener('blur', onBlur);
    };
  }, [addDirection, removeDirection, stopAll]);

  const applySpeeds = (nextLinear, nextAngular) => {
    speedRef.current = { linear: nextLinear, angular: nextAngular };
    if (dirsRef.current.size > 0) publishCommand();
  };

  const onLinearChange = (event) => {
    const value = Number(event.target.value);
    setLinearSpeed(value);
    applySpeeds(value, angularSpeed);
  };

  const onAngularChange = (event) => {
    const value = Number(event.target.value);
    setAngularSpeed(value);
    applySpeeds(linearSpeed, value);
  };

  const bindHold = (dir) => ({
    onPointerDown: (event) => {
      event.preventDefault();
      if (event.currentTarget.setPointerCapture) {
        try {
          event.currentTarget.setPointerCapture(event.pointerId);
        } catch {
          // pointer capture can fail for synthetic events
        }
      }
      addDirection(dir);
    },
    onPointerUp: () => removeDirection(dir),
    onPointerCancel: () => removeDirection(dir),
    onLostPointerCapture: () => removeDirection(dir),
    onContextMenu: (event) => event.preventDefault(),
  });

  const isActive = (dir) => activeDirs.includes(dir);
  const connected = Boolean(ros);

  return (
    <section className="card teleop-card">
      <div className="card-head">
        <div>
          <h2>Teleop</h2>
          <p className="muted">Publishes <code>/cmd_vel_raw</code> through the safety gate</p>
        </div>
        <span className={`chip ${connected ? 'chip-ok' : 'chip-wait'}`}>
          {connected ? 'Ready' : 'Offline'}
        </span>
      </div>

      <div className="teleop-body">
        <div className="dpad" aria-label="Drive controls">
          <span />
          <button
            type="button"
            className={`dpad-btn ${isActive('forward') ? 'active' : ''}`}
            aria-label="Drive forward"
            disabled={!connected}
            {...bindHold('forward')}
          >
            ▲
          </button>
          <span />
          <button
            type="button"
            className={`dpad-btn ${isActive('left') ? 'active' : ''}`}
            aria-label="Turn left"
            disabled={!connected}
            {...bindHold('left')}
          >
            ◀
          </button>
          <button
            type="button"
            className="dpad-btn stop"
            aria-label="Stop"
            disabled={!connected}
            onClick={stopAll}
          >
            ■
          </button>
          <button
            type="button"
            className={`dpad-btn ${isActive('right') ? 'active' : ''}`}
            aria-label="Turn right"
            disabled={!connected}
            {...bindHold('right')}
          >
            ▶
          </button>
          <span />
          <button
            type="button"
            className={`dpad-btn ${isActive('backward') ? 'active' : ''}`}
            aria-label="Drive backward"
            disabled={!connected}
            {...bindHold('backward')}
          >
            ▼
          </button>
          <span />
        </div>

        <div className="teleop-sliders">
          <label className="slider-row">
            <span>Linear</span>
            <input
              type="range"
              min="0.05"
              max="0.25"
              step="0.01"
              value={linearSpeed}
              onChange={onLinearChange}
            />
            <output>{linearSpeed.toFixed(2)} m/s</output>
          </label>
          <label className="slider-row">
            <span>Angular</span>
            <input
              type="range"
              min="0.2"
              max="1.5"
              step="0.1"
              value={angularSpeed}
              onChange={onAngularChange}
            />
            <output>{angularSpeed.toFixed(1)} rad/s</output>
          </label>
          <p className="hint">
            Hold a button, or use <kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> /
            arrows; <kbd>Space</kbd> stops. Starting teleop cancels an active Nav2
            goal.
          </p>
        </div>
      </div>
    </section>
  );
}
