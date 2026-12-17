import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { Action, Service } from 'roslib';
import CameraPanel from './components/CameraPanel.jsx';
import GazeboPanel from './components/GazeboPanel.jsx';
import MapPanel from './components/MapPanel.jsx';
import NavPanel from './components/NavPanel.jsx';
import SearchPanel from './components/SearchPanel.jsx';
import TeleopPanel from './components/TeleopPanel.jsx';
import { useRos } from './useRos.js';

const CONNECTION_LABELS = {
  connecting: 'Connecting',
  connected: 'Connected',
  disconnected: 'Reconnecting',
  error: 'Connection error',
};

function normalizeNumber(value) {
  const number = Number(value);
  return Number.isFinite(number) ? number : null;
}

function parseFeedback(values) {
  const feedback = values?.feedback ?? values ?? {};
  return {
    distance: normalizeNumber(feedback.distance_remaining),
    recoveries: normalizeNumber(feedback.number_of_recoveries),
  };
}

function defaultNavState() {
  return {
    status: 'idle',
    goal: null,
    distance: null,
    recoveries: null,
    message: '',
  };
}

export default function App() {
  const params = useMemo(() => new URLSearchParams(window.location.search), []);
  const host = window.location.hostname || 'localhost';
  const wsProtocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
  const httpProtocol = window.location.protocol === 'https:' ? 'https:' : 'http:';
  const rosUrl =
    params.get('rosbridge') || `${wsProtocol}//${host}:${params.get('rosbridge_port') || 9090}`;
  const videoBase =
    params.get('video') || `${httpProtocol}//${host}:${params.get('video_port') || 8080}`;

  const { ros, status: rosStatus, lastError } = useRos(rosUrl);

  const [nav, setNav] = useState(defaultNavState);
  const [resetNonce, setResetNonce] = useState(0);
  const [resetNotice, setResetNotice] = useState(null);

  const actionRef = useRef(null);
  const activeGoalRef = useRef(null);
  const runSeqRef = useRef(0);
  const guardTimerRef = useRef(null);
  const resetNoticeTimerRef = useRef(null);

  const clearGuardTimer = useCallback(() => {
    if (guardTimerRef.current) {
      clearTimeout(guardTimerRef.current);
      guardTimerRef.current = null;
    }
  }, []);

  useEffect(() => {
    runSeqRef.current += 1;
    activeGoalRef.current = null;
    clearGuardTimer();
    setNav(defaultNavState());
    if (!ros) {
      actionRef.current = null;
      return undefined;
    }
    actionRef.current = new Action({
      ros,
      name: '/navigate_to_pose',
      actionType: 'nav2_msgs/action/NavigateToPose',
    });
    return () => {
      actionRef.current = null;
      activeGoalRef.current = null;
      runSeqRef.current += 1;
      clearGuardTimer();
    };
  }, [ros, clearGuardTimer]);

  useEffect(() => {
    return () => {
      clearGuardTimer();
      if (resetNoticeTimerRef.current) clearTimeout(resetNoticeTimerRef.current);
    };
  }, [clearGuardTimer]);

  const sendGoal = useCallback(
    (x, y, yaw = 0) => {
      const action = actionRef.current;
      if (!action) return;
      const runId = runSeqRef.current + 1;
      runSeqRef.current = runId;
      activeGoalRef.current = null;
      clearGuardTimer();

      const goal = { x, y, yaw };
      setNav({
        status: 'sending',
        goal,
        distance: null,
        recoveries: null,
        message: '',
      });

      const isCurrent = () => runSeqRef.current === runId;
      const message = {
        pose: {
          header: { frame_id: 'map' },
          pose: {
            position: { x, y, z: 0 },
            orientation: {
              x: 0,
              y: 0,
              z: Math.sin(yaw / 2),
              w: Math.cos(yaw / 2),
            },
          },
        },
      };

      const failedCallback = (error) => {
        if (!isCurrent()) return;
        clearGuardTimer();
        activeGoalRef.current = null;
        const text = String(error || 'Action failed');
        const canceled = /cancel/i.test(text);
        setNav((prev) => ({
          ...prev,
          status: canceled ? 'canceled' : 'failed',
          message: canceled ? 'Goal canceled' : text,
        }));
      };

      const resultCallback = () => {
        if (!isCurrent()) return;
        clearGuardTimer();
        activeGoalRef.current = null;
        setNav((prev) => ({
          ...prev,
          status: 'succeeded',
          distance: 0,
          message: 'Goal reached',
        }));
      };

      const feedbackCallback = (values) => {
        if (!isCurrent()) return;
        clearGuardTimer();
        const feedback = parseFeedback(values);
        setNav((prev) => ({
          ...prev,
          status: 'active',
          distance: feedback.distance ?? prev.distance,
          recoveries: feedback.recoveries ?? prev.recoveries,
          message: '',
        }));
      };

      const goalId = action.sendGoal(
        message,
        resultCallback,
        feedbackCallback,
        failedCallback
      );

      if (!goalId) {
        failedCallback('Action client is not ready');
        return;
      }
      activeGoalRef.current = { id: goalId, runId };

      // rosbridge does not report an unadvertised action server as an error
      // immediately; fail loudly if Nav2 never answers.
      guardTimerRef.current = setTimeout(() => {
        if (!isCurrent()) return;
        try {
          action.cancelGoal(goalId);
        } catch {
          // ignore
        }
        activeGoalRef.current = null;
        runSeqRef.current += 1;
        setNav((prev) => ({
          ...prev,
          status: 'failed',
          message: 'No response from /navigate_to_pose (is Nav2 running?)',
        }));
      }, 8000);
    },
    [clearGuardTimer]
  );

  const cancelGoal = useCallback(() => {
    const action = actionRef.current;
    const active = activeGoalRef.current;
    if (!action || !active) return;
    action.cancelGoal(active.id);
    setNav((prev) => ({
      ...prev,
      status: 'canceling',
      message: 'Cancellation requested',
    }));
  }, []);

  const handleTeleopStart = useCallback(() => {
    if (activeGoalRef.current) cancelGoal();
  }, [cancelGoal]);

  const handleReset = useCallback(() => {
    if (!ros) return;
    const service = new Service({
      ros,
      name: '/reset_robot',
      serviceType: 'std_srvs/srv/Trigger',
    });
    if (resetNoticeTimerRef.current) clearTimeout(resetNoticeTimerRef.current);
    service.callService(
      {},
      (response) => {
        clearGuardTimer();
        activeGoalRef.current = null;
        runSeqRef.current += 1;
        setNav(defaultNavState());
        setResetNonce((value) => value + 1);
        const ok = response?.success !== false;
        setResetNotice({
          error: !ok,
          text: ok
            ? response?.message || 'Robot respawned and AMCL re-seeded'
            : `Reset failed: ${response?.message || 'unknown error'}`,
        });
        resetNoticeTimerRef.current = setTimeout(() => setResetNotice(null), 5000);
      },
      (error) => {
        setResetNotice({ error: true, text: `Reset failed: ${error}` });
        resetNoticeTimerRef.current = setTimeout(() => setResetNotice(null), 5000);
      }
    );
  }, [ros, clearGuardTimer]);

  const connectionLabel = CONNECTION_LABELS[rosStatus] || rosStatus;

  return (
    <div className="app-shell">
      <header className="topbar">
        <div className="brand">
          <div className="brand-mark" aria-hidden="true">
            <svg viewBox="0 0 32 32" width="24" height="24">
              <circle cx="16" cy="17" r="9" fill="none" stroke="white" strokeWidth="2.4" />
              <path d="M16 8l5 13-5-3.2L11 21z" fill="white" />
            </svg>
          </div>
          <div>
            <h1>TB3 Search Console</h1>
            <p>TurtleBot3 Waffle Pi · multi-room natural-language object search</p>
          </div>
        </div>
        <div className="conn-info">
          <span className={`conn-pill ${rosStatus}`}>
            <span className="dot" />
            {connectionLabel}
          </span>
          <code className="conn-url" title="rosbridge WebSocket URL">
            {rosUrl}
          </code>
        </div>
      </header>

      {rosStatus !== 'connected' && (
        <div className="banner">
          <strong>Waiting for rosbridge.</strong> Start the web bridge with{' '}
          <code>ros2 launch tb3_web web.launch.py</code> or the full headless
          stack with <code>make web</code>. Reconnecting to <code>{rosUrl}</code>
          {lastError ? ` (${lastError})` : ''}…
        </div>
      )}

      <main className="layout">
        <div className="top-grid">
          <MapPanel
            ros={ros}
            goal={nav.goal}
            navStatus={nav.status}
            onGoalClick={sendGoal}
            resetNonce={resetNonce}
          />
          <CameraPanel videoBase={videoBase} />
        </div>
        <GazeboPanel videoBase={videoBase} ros={ros} />
        <SearchPanel ros={ros} connected={Boolean(ros)} videoBase={videoBase} />
        <div className="controls-grid">
          <TeleopPanel
            ros={ros}
            resetNonce={resetNonce}
            onTeleopStart={handleTeleopStart}
          />
          <NavPanel
            nav={nav}
            connected={Boolean(ros)}
            onCancel={cancelGoal}
            onReset={handleReset}
            onQuickGoal={sendGoal}
            resetNotice={resetNotice}
          />
        </div>
      </main>
    </div>
  );
}
