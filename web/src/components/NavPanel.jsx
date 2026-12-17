const STATUS_LABELS = {
  idle: 'Idle',
  sending: 'Sending goal',
  active: 'Navigating',
  canceling: 'Canceling',
  succeeded: 'Goal reached',
  failed: 'Failed',
  canceled: 'Canceled',
};

const QUICK_GOALS = [
  { label: 'Main 0, 0', x: 0.0, y: 0.0 },
  { label: 'Meeting -3.75, 2.9', x: -3.75, y: 2.9 },
  { label: 'Manager 3.9, 2.75', x: 3.9, y: 2.75 },
  { label: 'Storage 3.55, -2.95', x: 3.55, y: -2.95 },
  { label: 'Pantry -3.95, -2.6', x: -3.95, y: -2.6 },
];

export default function NavPanel({
  nav,
  connected,
  onCancel,
  onReset,
  onQuickGoal,
  resetNotice,
}) {
  const status = nav.status || 'idle';
  const label = STATUS_LABELS[status] || status;
  const busy = status === 'sending' || status === 'active';
  const goal = nav.goal;

  return (
    <section className="card nav-card">
      <div className="card-head">
        <div>
          <h2>Navigation</h2>
          <p className="muted">Nav2 <code>NavigateToPose</code> action</p>
        </div>
        <span className={`chip nav-status status-${status}`}>{label}</span>
      </div>

      <div className="nav-stats">
        <div>
          <span className="stat-label">Goal</span>
          <strong>
            {goal
              ? `${goal.x.toFixed(2)}, ${goal.y.toFixed(2)} m`
              : 'Click the map'}
          </strong>
        </div>
        <div>
          <span className="stat-label">Remaining</span>
          <strong>
            {Number.isFinite(nav.distance)
              ? `${nav.distance.toFixed(2)} m`
              : '—'}
          </strong>
        </div>
        <div>
          <span className="stat-label">Recoveries</span>
          <strong>{Number.isFinite(nav.recoveries) ? nav.recoveries : '—'}</strong>
        </div>
      </div>

      {nav.message && (
        <p className={`nav-message status-text-${status}`}>{nav.message}</p>
      )}
      {resetNotice && (
        <p
          className={`nav-message ${
            resetNotice.error ? 'status-text-failed' : 'status-text-succeeded'
          }`}
        >
          {resetNotice.text}
        </p>
      )}

      <div className="quick-goals">
        <span className="stat-label">Quick goals</span>
        <div className="quick-goal-row">
          {QUICK_GOALS.map((item) => (
            <button
              key={item.label}
              type="button"
              className="btn btn-small"
              disabled={!connected}
              onClick={() => onQuickGoal(item.x, item.y, 0)}
            >
              {item.label}
            </button>
          ))}
        </div>
      </div>

      <div className="nav-actions">
        <button
          type="button"
          className="btn btn-danger"
          disabled={!connected || !busy}
          onClick={onCancel}
        >
          Cancel goal
        </button>
        <button
          type="button"
          className="btn"
          disabled={!connected}
          onClick={onReset}
        >
          Reset robot
        </button>
      </div>
      <p className="hint">
        Reset calls <code>/reset_robot</code>: respawns at the origin, clears teleop
        and re-seeds AMCL.
      </p>
    </section>
  );
}
