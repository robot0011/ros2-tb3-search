import { useCallback, useEffect, useRef, useState } from 'react';
import { Service } from 'roslib';

const GAZEBO_TOPIC = '/spectator/image_raw';
const SPECTATOR_ENTITY = 'spectator_camera';
const SPECTATOR_SERVICE = '/world/tb3_world/set_pose';
const SPECTATOR_SERVICE_TYPE = 'ros_gz_interfaces/srv/SetEntityPose';

// Initial pose of spectator_camera in tb3_world.world (five-room office):
// position (0, -9.15, 8.52) with pitch 0.75 and yaw pi/2, aimed at the
// origin (distance 12.5). The orbit target is the point where the optical
// axis hits the ground plane, so the default frame matches the world file
// until the user moves the view.
const INITIAL_VIEW = {
  yaw: Math.PI / 2,
  pitch: 0.75,
  distance: 12.5,
  target: { x: 0, y: 0, z: 0 },
};

const TOP_VIEW = {
  yaw: Math.PI / 2,
  pitch: 1.44,
  distance: 16,
  target: { x: 0, y: 0, z: 0 },
};

function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}

function normalizeView(view) {
  return {
    ...view,
    pitch: clamp(view.pitch, 0.12, 1.48),
    distance: clamp(view.distance, 2.2, 17),
    target: {
      x: clamp(view.target.x, -10, 10),
      y: clamp(view.target.y, -10, 10),
      z: view.target.z,
    },
  };
}

// Gazebo camera looks along local +X. RPY (roll 0, pitch, yaw) therefore has
// forward = (cos(yaw)cos(pitch), sin(yaw)cos(pitch), -sin(pitch)).
function cameraToPose(view) {
  const { yaw, pitch, distance, target } = view;
  const cp = Math.cos(pitch);
  const sp = Math.sin(pitch);
  const cy = Math.cos(yaw);
  const sy = Math.sin(yaw);
  const syh = Math.sin(yaw / 2);
  const cyh = Math.cos(yaw / 2);
  const sph = Math.sin(pitch / 2);
  const cph = Math.cos(pitch / 2);
  return {
    position: {
      x: target.x - distance * cy * cp,
      y: target.y - distance * sy * cp,
      z: target.z + distance * sp,
    },
    orientation: {
      x: -syh * sph,
      y: cyh * sph,
      z: syh * cph,
      w: cyh * cph,
    },
  };
}

export default function GazeboPanel({ videoBase, ros }) {
  const [nonce, setNonce] = useState(0);
  const [loaded, setLoaded] = useState(false);
  const [error, setError] = useState(false);
  const [dragging, setDragging] = useState(null);
  const [poseError, setPoseError] = useState('');
  const [view, setView] = useState(INITIAL_VIEW);
  const imgRef = useRef(null);
  const frameRef = useRef(null);
  const poseServiceRef = useRef(null);
  const viewRef = useRef(INITIAL_VIEW);
  const latestViewRef = useRef(INITIAL_VIEW);
  const sendTimerRef = useRef(null);
  const dragRef = useRef(null);

  const base = videoBase.replace(/\/$/, '');
  // Keep '/' literal: web_video_server matches the topic query without URL
  // decoding, so an encoded %2F would never find the stream.
  const streamUrl = `${base}/stream?topic=${GAZEBO_TOPIC}&type=mjpeg&width=1280&quality=82&_=${nonce}`;

  useEffect(() => {
    setLoaded(false);
    setError(false);
    const frameTimer = setTimeout(() => {
      const img = imgRef.current;
      if (img && img.naturalWidth > 0) setLoaded(true);
    }, 1500);
    const failTimer = setTimeout(() => {
      const img = imgRef.current;
      if (!img || img.naturalWidth === 0) {
        setError(true);
        setLoaded(false);
      }
    }, 5000);
    return () => {
      clearTimeout(frameTimer);
      clearTimeout(failTimer);
    };
  }, [streamUrl]);

  useEffect(() => {
    poseServiceRef.current = ros
      ? new Service({
          ros,
          name: SPECTATOR_SERVICE,
          serviceType: SPECTATOR_SERVICE_TYPE,
        })
      : null;
    return () => {
      poseServiceRef.current = null;
    };
  }, [ros]);

  useEffect(
    () => () => {
      if (sendTimerRef.current !== null) clearTimeout(sendTimerRef.current);
    },
    [],
  );

  const queuePose = useCallback((nextView) => {
    latestViewRef.current = nextView;
    if (sendTimerRef.current !== null) return;
    sendTimerRef.current = setTimeout(() => {
      sendTimerRef.current = null;
      const service = poseServiceRef.current;
      if (!service) return;
      service.callService(
        {
          entity: { name: SPECTATOR_ENTITY },
          pose: cameraToPose(latestViewRef.current),
        },
        (response) => {
          if (response?.success === false) {
            setPoseError('Gazebo rejected the camera pose');
          } else {
            setPoseError('');
          }
        },
        (callError) => {
          setPoseError(
            callError?.message ||
              'Camera control unavailable — restart the web stack with make web',
          );
        },
      );
    }, 70);
  }, []);

  const updateView = useCallback(
    (updater, { send = true } = {}) => {
      const previous = viewRef.current;
      const raw =
        typeof updater === 'function' ? updater(previous) : updater;
      const next = normalizeView(raw);
      viewRef.current = next;
      setView(next);
      if (send) queuePose(next);
    },
    [queuePose],
  );

  useEffect(() => {
    const frame = frameRef.current;
    if (!frame) return undefined;
    const onWheel = (event) => {
      event.preventDefault();
      const factor = Math.exp(event.deltaY * 0.0012);
      updateView((previous) => ({
        ...previous,
        distance: previous.distance * factor,
      }));
    };
    frame.addEventListener('wheel', onWheel, { passive: false });
    return () => frame.removeEventListener('wheel', onWheel);
  }, [updateView]);

  const handlePointerDown = (event) => {
    if (
      event.pointerType === 'mouse' &&
      event.button !== 0 &&
      event.button !== 1 &&
      event.button !== 2
    ) {
      return;
    }
    const pan =
      event.shiftKey || event.button === 1 || event.button === 2;
    event.currentTarget.setPointerCapture?.(event.pointerId);
    dragRef.current = {
      pointerId: event.pointerId,
      mode: pan ? 'pan' : 'orbit',
      lastX: event.clientX,
      lastY: event.clientY,
    };
    setDragging(pan ? 'pan' : 'orbit');
    event.preventDefault();
  };

  const handlePointerMove = (event) => {
    const drag = dragRef.current;
    if (!drag || drag.pointerId !== event.pointerId) return;
    const dx = event.clientX - drag.lastX;
    const dy = event.clientY - drag.lastY;
    if (dx === 0 && dy === 0) return;
    drag.lastX = event.clientX;
    drag.lastY = event.clientY;

    if (drag.mode === 'orbit') {
      updateView((previous) => ({
        ...previous,
        yaw: previous.yaw - dx * 0.006,
        pitch: previous.pitch - dy * 0.005,
      }));
      return;
    }

    updateView((previous) => {
      const scale = previous.distance * 0.0017;
      const fx = Math.cos(previous.yaw);
      const fy = Math.sin(previous.yaw);
      const rx = Math.sin(previous.yaw);
      const ry = -Math.cos(previous.yaw);
      return {
        ...previous,
        target: {
          x: previous.target.x - rx * dx * scale + fx * dy * scale,
          y: previous.target.y - ry * dx * scale + fy * dy * scale,
          z: previous.target.z,
        },
      };
    });
  };

  const endDrag = (event) => {
    if (dragRef.current?.pointerId !== event.pointerId) return;
    dragRef.current = null;
    setDragging(null);
    try {
      event.currentTarget.releasePointerCapture?.(event.pointerId);
    } catch {
      // Pointer capture may already have been released by the browser.
    }
  };

  const resetView = () => {
    updateView({
      ...INITIAL_VIEW,
      target: { ...INITIAL_VIEW.target },
    });
  };

  const showTopView = () => {
    updateView({
      ...TOP_VIEW,
      target: { ...TOP_VIEW.target },
    });
  };

  return (
    <section className="card gazebo-card">
      <div className="card-head">
        <div>
          <h2>Gazebo environment</h2>
          <p className="muted">
            Live spectator view of <code>tb3_world</code> from Gazebo Sim
          </p>
        </div>
        <span
          className={`chip ${
            error ? 'chip-err' : loaded ? 'chip-ok' : 'chip-wait'
          }`}
        >
          {error ? 'Unavailable' : loaded ? 'Live' : 'Connecting…'}
        </span>
      </div>

      <div
        ref={frameRef}
        className={`gazebo-frame${dragging ? ` is-${dragging}` : ''}`}
        onPointerDown={handlePointerDown}
        onPointerMove={handlePointerMove}
        onPointerUp={endDrag}
        onPointerCancel={endDrag}
        onContextMenu={(event) => event.preventDefault()}
        title="Drag to orbit · Shift-drag or right-drag to pan · Wheel to zoom"
      >
        <img
          ref={imgRef}
          key={streamUrl}
          src={streamUrl}
          alt="Live Gazebo view of the TurtleBot3 arena"
          draggable={false}
          onLoad={() => {
            setLoaded(true);
            setError(false);
          }}
          onError={() => {
            setError(true);
            setLoaded(false);
          }}
        />
        {!loaded && !error && (
          <div className="camera-overlay">
            <span>Waiting for Gazebo frames…</span>
          </div>
        )}
        {error && (
          <div className="camera-overlay camera-error">
            <strong>No Gazebo environment stream</strong>
            <span>
              The dashboard bridges <code>/spectator/image_raw</code> from
              Gazebo. Start the stack with <code>make web</code>, or restart{' '}
              <code>make web-bridge</code> while Gazebo is running.
            </span>
            <button
              type="button"
              className="btn btn-small"
              onClick={() => setNonce((value) => value + 1)}
            >
              Retry stream
            </button>
          </div>
        )}
      </div>

      <div className="gazebo-toolbar">
        <p className="hint gazebo-help">
          Drag to orbit · Shift/right-drag to pan · Wheel to zoom
        </p>
        <div className="gazebo-actions">
          <button
            type="button"
            className="btn btn-small"
            aria-label="Zoom in"
            onClick={() =>
              updateView((previous) => ({
                ...previous,
                distance: previous.distance * 0.85,
              }))
            }
          >
            +
          </button>
          <button
            type="button"
            className="btn btn-small"
            aria-label="Zoom out"
            onClick={() =>
              updateView((previous) => ({
                ...previous,
                distance: previous.distance / 0.85,
              }))
            }
          >
            −
          </button>
          <button type="button" className="btn btn-small" onClick={resetView}>
            Reset view
          </button>
          <button type="button" className="btn btn-small" onClick={showTopView}>
            Top view
          </button>
        </div>
      </div>
      {poseError && (
        <p className="hint gazebo-pose-error" role="status">
          {poseError}
        </p>
      )}
      <p className="hint camera-url">
        {base}/stream?topic={GAZEBO_TOPIC} · <code>spectator_camera</code> ·{' '}
        {(view.distance).toFixed(1)} m
      </p>
    </section>
  );
}
