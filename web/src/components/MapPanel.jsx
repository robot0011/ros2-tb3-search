import { useCallback, useEffect, useRef, useState } from 'react';
import { Topic } from 'roslib';

const MAP_SCALE = 4;
const COLORS = {
  free: [226, 232, 240],
  occupied: [15, 23, 42],
  unknown: [148, 163, 184],
};

function normalizeFrame(frame) {
  return String(frame || '').replace(/^\//, '');
}

function quatToYaw(q) {
  if (!q) return 0;
  const { x = 0, y = 0, z = 0, w = 1 } = q;
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
}

function decodeGridData(data, expectedLength) {
  if (Array.isArray(data) || ArrayBuffer.isView(data)) return data;
  if (typeof data === 'string') {
    try {
      const binary = atob(data);
      const out = new Int8Array(Math.min(binary.length, expectedLength));
      for (let i = 0; i < out.length; i += 1) {
        const byte = binary.charCodeAt(i);
        out[i] = byte > 127 ? byte - 256 : byte;
      }
      return out;
    } catch {
      return new Int8Array(expectedLength);
    }
  }
  return new Int8Array(expectedLength);
}

function renderOccupancyGrid(info, data) {
  const width = info.width;
  const height = info.height;
  const bytes = decodeGridData(data, width * height);
  const offscreen = document.createElement('canvas');
  offscreen.width = width;
  offscreen.height = height;
  const ctx = offscreen.getContext('2d');
  const image = ctx.createImageData(width, height);

  for (let gy = 0; gy < height; gy += 1) {
    const canvasRow = height - 1 - gy;
    for (let gx = 0; gx < width; gx += 1) {
      const raw = Number(bytes[gy * width + gx]);
      const value = raw > 127 ? raw - 256 : raw;
      const color =
        value < 0 ? COLORS.unknown : value >= 50 ? COLORS.occupied : COLORS.free;
      const idx = (canvasRow * width + gx) * 4;
      image.data[idx] = color[0];
      image.data[idx + 1] = color[1];
      image.data[idx + 2] = color[2];
      image.data[idx + 3] = 255;
    }
  }

  ctx.putImageData(image, 0, 0);
  return offscreen;
}

function worldToCanvas(wx, wy, info) {
  const { width, height, resolution, origin } = info;
  const yaw = quatToYaw(origin.orientation);
  const dx = wx - origin.position.x;
  const dy = wy - origin.position.y;
  const lx = Math.cos(yaw) * dx + Math.sin(yaw) * dy;
  const ly = -Math.sin(yaw) * dx + Math.cos(yaw) * dy;
  return {
    x: (lx / resolution) * MAP_SCALE,
    y: (height - ly / resolution) * MAP_SCALE,
  };
}

function canvasToWorld(px, py, info) {
  const { width, height, resolution, origin } = info;
  const gx = Math.min(width, Math.max(0, px / MAP_SCALE));
  const gy = Math.min(height, Math.max(0, height - py / MAP_SCALE));
  const lx = gx * resolution;
  const ly = gy * resolution;
  const yaw = quatToYaw(origin.orientation);
  return {
    x: origin.position.x + Math.cos(yaw) * lx - Math.sin(yaw) * ly,
    y: origin.position.y + Math.sin(yaw) * lx + Math.cos(yaw) * ly,
  };
}

function compose2d(a, b) {
  const cos = Math.cos(a.yaw);
  const sin = Math.sin(a.yaw);
  return {
    x: a.x + cos * b.x - sin * b.y,
    y: a.y + sin * b.x + cos * b.y,
    yaw: a.yaw + b.yaw,
  };
}

function goalColor(status) {
  if (status === 'succeeded') return '#16a34a';
  if (status === 'failed') return '#dc2626';
  if (status === 'canceled' || status === 'canceling') return '#64748b';
  return '#f97316';
}

export default function MapPanel({
  ros,
  goal,
  navStatus,
  onGoalClick,
  resetNonce,
}) {
  const canvasRef = useRef(null);
  const mapRef = useRef(null);
  const planRef = useRef([]);
  const poseRef = useRef(null);
  const mapToOdomRef = useRef(null);
  const odomToBaseRef = useRef(null);
  const amclPoseRef = useRef(null);
  const goalRef = useRef(goal);
  const navStatusRef = useRef(navStatus);
  const drawRef = useRef(null);
  const rafRef = useRef(null);
  const lastPoseUiRef = useRef(0);

  const [mapInfo, setMapInfo] = useState(null);
  const [poseUi, setPoseUi] = useState(null);

  const scheduleDraw = useCallback(() => {
    if (rafRef.current != null) return;
    rafRef.current = requestAnimationFrame(() => {
      rafRef.current = null;
      drawRef.current?.();
    });
  }, []);

  useEffect(() => {
    goalRef.current = goal;
    navStatusRef.current = navStatus;
    scheduleDraw();
  }, [goal, navStatus, scheduleDraw]);

  useEffect(() => {
    if (resetNonce > 0) {
      planRef.current = [];
      amclPoseRef.current = null;
      scheduleDraw();
    }
  }, [resetNonce, scheduleDraw]);

  // Draw the map, global plan, goal marker and robot pose from refs so the
  // high-rate TF stream does not trigger a React render per message.
  drawRef.current = () => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    const map = mapRef.current;

    if (!map) {
      ctx.fillStyle = '#0b1220';
      ctx.fillRect(0, 0, canvas.width, canvas.height);
      return;
    }

    const { info, offscreen } = map;
    const expectedWidth = info.width * MAP_SCALE;
    const expectedHeight = info.height * MAP_SCALE;
    if (canvas.width !== expectedWidth) canvas.width = expectedWidth;
    if (canvas.height !== expectedHeight) canvas.height = expectedHeight;

    ctx.imageSmoothingEnabled = false;
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.drawImage(offscreen, 0, 0, canvas.width, canvas.height);

    // 1 m reference grid on top of the occupancy cells.
    if (info.resolution > 0) {
      const cellStep = Math.max(1, Math.round(1 / info.resolution));
      const stepPx = cellStep * MAP_SCALE;
      if (stepPx >= 24) {
        ctx.strokeStyle = 'rgba(15, 23, 42, 0.10)';
        ctx.lineWidth = 1;
        for (let x = 0; x <= info.width; x += cellStep) {
          ctx.beginPath();
          ctx.moveTo(x * MAP_SCALE, 0);
          ctx.lineTo(x * MAP_SCALE, canvas.height);
          ctx.stroke();
        }
        for (let y = 0; y <= info.height; y += cellStep) {
          ctx.beginPath();
          ctx.moveTo(0, y * MAP_SCALE);
          ctx.lineTo(canvas.width, y * MAP_SCALE);
          ctx.stroke();
        }
      }
    }

    // Global plan from Nav2 (/plan).
    const path = planRef.current;
    if (path.length > 1) {
      ctx.save();
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.85)';
      ctx.lineWidth = Math.max(5, canvas.width / 110);
      ctx.beginPath();
      path.forEach((point, index) => {
        const p = worldToCanvas(point.x, point.y, info);
        if (index === 0) ctx.moveTo(p.x, p.y);
        else ctx.lineTo(p.x, p.y);
      });
      ctx.stroke();
      ctx.strokeStyle = '#0284c7';
      ctx.lineWidth = Math.max(2.5, canvas.width / 260);
      ctx.stroke();
      ctx.restore();
    }

    // Goal marker.
    const activeGoal = goalRef.current;
    if (activeGoal) {
      const p = worldToCanvas(activeGoal.x, activeGoal.y, info);
      const color = goalColor(navStatusRef.current);
      const radius = Math.max(7, canvas.width * 0.018);
      ctx.save();
      ctx.translate(p.x, p.y);
      ctx.strokeStyle = color;
      ctx.fillStyle = 'rgba(255, 255, 255, 0.92)';
      ctx.lineWidth = Math.max(2.5, canvas.width / 220);
      ctx.beginPath();
      ctx.arc(0, 0, radius, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(-radius * 0.5, 0);
      ctx.lineTo(radius * 0.5, 0);
      ctx.moveTo(0, -radius * 0.5);
      ctx.lineTo(0, radius * 0.5);
      ctx.stroke();
      const yaw = activeGoal.yaw || 0;
      const len = radius * 2.4;
      ctx.rotate(-yaw);
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(len, 0);
      ctx.lineTo(len - radius * 0.6, -radius * 0.4);
      ctx.moveTo(len, 0);
      ctx.lineTo(len - radius * 0.6, radius * 0.4);
      ctx.stroke();
      ctx.restore();
    }

    // Robot pose (map -> odom -> base_footprint composed in JS).
    const pose = poseRef.current;
    if (pose) {
      const p = worldToCanvas(pose.x, pose.y, info);
      const radius = Math.max(9, (0.17 / info.resolution) * MAP_SCALE);
      ctx.save();
      ctx.translate(p.x, p.y);
      ctx.shadowColor = 'rgba(14, 165, 233, 0.55)';
      ctx.shadowBlur = radius * 0.9;
      ctx.fillStyle = '#0ea5e9';
      ctx.beginPath();
      ctx.arc(0, 0, radius * 0.72, 0, Math.PI * 2);
      ctx.fill();
      ctx.shadowBlur = 0;
      ctx.strokeStyle = '#f8fafc';
      ctx.lineWidth = Math.max(2, radius * 0.14);
      ctx.stroke();
      ctx.rotate(-pose.yaw);
      ctx.fillStyle = '#f8fafc';
      ctx.beginPath();
      ctx.moveTo(radius * 1.05, 0);
      ctx.lineTo(radius * 0.25, -radius * 0.42);
      ctx.lineTo(radius * 0.25, radius * 0.42);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    }
  };

  useEffect(() => {
    if (!ros) {
      mapRef.current = null;
      planRef.current = [];
      poseRef.current = null;
      mapToOdomRef.current = null;
      odomToBaseRef.current = null;
      amclPoseRef.current = null;
      setMapInfo(null);
      setPoseUi(null);
      scheduleDraw();
      return undefined;
    }

    const subscriptions = [];

    const updatePose = () => {
      const mapToOdom = mapToOdomRef.current;
      const odomToBase = odomToBaseRef.current;
      let pose = null;

      if (mapToOdom && odomToBase) {
        pose = { ...compose2d(mapToOdom, odomToBase), source: 'TF' };
      } else if (odomToBase) {
        pose = { ...odomToBase, source: 'odom' };
      } else if (amclPoseRef.current) {
        pose = { ...amclPoseRef.current, source: 'AMCL' };
      }

      if (!pose) return;
      poseRef.current = pose;
      const now = performance.now();
      if (now - lastPoseUiRef.current > 180) {
        lastPoseUiRef.current = now;
        setPoseUi(pose);
      }
      scheduleDraw();
    };

    const handleTf = (msg) => {
      const transforms = msg?.transforms || [];
      for (const entry of transforms) {
        const parent = normalizeFrame(entry.header?.frame_id);
        const child = normalizeFrame(entry.child_frame_id);
        const transform = entry.transform;
        if (!transform) continue;
        const data = {
          x: transform.translation?.x || 0,
          y: transform.translation?.y || 0,
          yaw: quatToYaw(transform.rotation),
        };
        if (parent === 'map' && child === 'odom') mapToOdomRef.current = data;
        else if (parent === 'odom' && child === 'base_footprint') {
          odomToBaseRef.current = data;
        }
      }
      updatePose();
    };

    const tfTopic = new Topic({
      ros,
      name: '/tf',
      messageType: 'tf2_msgs/msg/TFMessage',
    });
    tfTopic.subscribe(handleTf);
    subscriptions.push(tfTopic);

    const tfStaticTopic = new Topic({
      ros,
      name: '/tf_static',
      messageType: 'tf2_msgs/msg/TFMessage',
      latch: true,
    });
    tfStaticTopic.subscribe(handleTf);
    subscriptions.push(tfStaticTopic);

    const amclTopic = new Topic({
      ros,
      name: '/amcl_pose',
      messageType: 'geometry_msgs/msg/PoseWithCovarianceStamped',
    });
    amclTopic.subscribe((msg) => {
      const p = msg?.pose?.pose;
      if (!p) return;
      amclPoseRef.current = {
        x: p.position?.x || 0,
        y: p.position?.y || 0,
        yaw: quatToYaw(p.orientation),
      };
      updatePose();
    });
    subscriptions.push(amclTopic);

    const mapTopic = new Topic({
      ros,
      name: '/map',
      messageType: 'nav_msgs/msg/OccupancyGrid',
      throttle_rate: 500,
      queue_length: 1,
    });
    mapTopic.subscribe((msg) => {
      const info = msg?.info;
      if (!info || !info.width || !info.height) return;
      const offscreen = renderOccupancyGrid(info, msg.data);
      mapRef.current = { info, offscreen };
      setMapInfo({
        width: info.width,
        height: info.height,
        resolution: info.resolution,
        origin: info.origin,
      });
      scheduleDraw();
    });
    subscriptions.push(mapTopic);

    const planTopic = new Topic({
      ros,
      name: '/plan',
      messageType: 'nav_msgs/msg/Path',
      throttle_rate: 100,
    });
    planTopic.subscribe((msg) => {
      const poses = msg?.poses || [];
      planRef.current = poses
        .map((entry) => entry?.pose?.position)
        .filter(Boolean)
        .map((position) => ({ x: position.x, y: position.y }));
      scheduleDraw();
    });
    subscriptions.push(planTopic);

    return () => {
      subscriptions.forEach((topic) => {
        try {
          topic.unsubscribe();
        } catch {
          // rosbridge connection may already be gone
        }
      });
    };
  }, [ros, scheduleDraw]);

  useEffect(() => {
    return () => {
      if (rafRef.current != null) cancelAnimationFrame(rafRef.current);
    };
  }, []);

  const handleCanvasClick = (event) => {
    const canvas = canvasRef.current;
    const map = mapRef.current;
    if (!canvas || !map) return;
    const rect = canvas.getBoundingClientRect();
    if (!rect.width || !rect.height) return;
    const px = ((event.clientX - rect.left) / rect.width) * canvas.width;
    const py = ((event.clientY - rect.top) / rect.height) * canvas.height;
    const world = canvasToWorld(px, py, map.info);
    const pose = poseRef.current;
    const yaw = pose
      ? Math.atan2(world.y - pose.y, world.x - pose.x)
      : 0;
    onGoalClick(world.x, world.y, yaw);
  };

  const mapMeta = mapInfo
    ? `${(mapInfo.width * mapInfo.resolution).toFixed(1)} × ${(
        mapInfo.height * mapInfo.resolution
      ).toFixed(1)} m · ${mapInfo.resolution.toFixed(2)} m/cell`
    : 'Waiting for /map…';

  return (
    <section className="card map-card">
      <div className="card-head">
        <div>
          <h2>Map</h2>
          <p className="muted">Click anywhere on the map to send a Nav2 goal</p>
        </div>
        <div className="map-meta">
          <span className={`chip ${mapInfo ? 'chip-ok' : 'chip-wait'}`}>
            {mapMeta}
          </span>
          <span className={`chip ${poseUi ? 'chip-ok' : 'chip-wait'}`}>
            {poseUi
              ? `Pose ${poseUi.x.toFixed(2)}, ${poseUi.y.toFixed(
                  2
                )} m · ${((poseUi.yaw * 180) / Math.PI).toFixed(0)}°`
              : 'Waiting for pose…'}
          </span>
        </div>
      </div>

      <div className={`map-wrap ${mapInfo ? '' : 'map-empty'}`}>
        <canvas
          ref={canvasRef}
          width={480}
          height={480}
          onClick={handleCanvasClick}
          aria-label="Occupancy map, click to send a navigation goal"
        />
        {!mapInfo && (
          <div className="map-placeholder">
            <strong>No map yet</strong>
            <span>
              Start the stack with{' '}
              <code>ros2 launch tb3_nav nav.launch.py gui:=false rviz:=false</code>
            </span>
          </div>
        )}
        {mapInfo && (
          <div className="map-hint">
            <span className="legend-dot robot" /> robot
            <span className="legend-dot goal" /> goal
            <span className="legend-dot plan" /> plan
          </div>
        )}
      </div>
    </section>
  );
}
