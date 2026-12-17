import { useEffect, useRef, useState } from 'react';

const CAMERA_TOPIC = '/camera/image_raw';

export default function CameraPanel({ videoBase }) {
  const [nonce, setNonce] = useState(0);
  const [loaded, setLoaded] = useState(false);
  const [error, setError] = useState(false);
  const imgRef = useRef(null);

  const base = videoBase.replace(/\/$/, '');
  // Keep '/' literal in the topic query: web_video_server matches it without
  // URL-decoding, so encodeURIComponent would produce %2F... and never stream.
  const streamUrl = `${base}/stream?topic=${CAMERA_TOPIC}&type=mjpeg&width=640&quality=80&_=${nonce}`;

  useEffect(() => {
    setLoaded(false);
    setError(false);
    // MJPEG stays an open multipart response, so load/naturalWidth behaviour
    // differs between browsers. Check for a decoded frame, and show a clear
    // unavailable state if nothing arrives (for example camera:=false).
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
    }, 4000);
    return () => {
      clearTimeout(frameTimer);
      clearTimeout(failTimer);
    };
  }, [streamUrl]);

  return (
    <section className="card camera-card">
      <div className="card-head">
        <div>
          <h2>Camera</h2>
          <p className="muted">MJPEG from <code>web_video_server</code></p>
        </div>
        <span
          className={`chip ${
            error ? 'chip-err' : loaded ? 'chip-ok' : 'chip-wait'
          }`}
        >
          {error ? 'Unavailable' : loaded ? 'Live' : 'Connecting…'}
        </span>
      </div>

      <div className="camera-frame">
        <img
          ref={imgRef}
          key={streamUrl}
          src={streamUrl}
          alt="Live camera stream from the TurtleBot3"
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
            <span>Waiting for camera frames…</span>
          </div>
        )}
        {error && (
          <div className="camera-overlay camera-error">
            <strong>No camera stream</strong>
            <span>
              Start the stack with <code>camera:=true</code> or run{' '}
              <code>make web</code> (headless Nav2 + camera).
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
      <p className="hint camera-url">{base}/stream?topic={CAMERA_TOPIC}</p>
    </section>
  );
}
