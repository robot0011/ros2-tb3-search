import { useEffect, useRef, useState } from 'react';
import { Ros } from 'roslib';

/**
 * Owns one rosbridge WebSocket and reconnects with a short delay when it
 * closes (for example while tb3_web or Nav2 is being restarted).
 */
export function useRos(url) {
  const [ros, setRos] = useState(null);
  const [status, setStatus] = useState('connecting');
  const [lastError, setLastError] = useState('');
  const rosRef = useRef(null);

  useEffect(() => {
    let alive = true;
    let retryTimer = null;
    let connection = null;

    const open = () => {
      if (!alive) return;
      setStatus('connecting');
      setLastError('');
      const candidate = new Ros();
      connection = candidate;
      rosRef.current = candidate;

      candidate.on('connection', () => {
        if (!alive) {
          candidate.close();
          return;
        }
        setRos(candidate);
        setStatus('connected');
        setLastError('');
      });

      candidate.on('error', (event) => {
        if (!alive) return;
        const detail =
          event?.message || (typeof event === 'string' ? event : 'WebSocket error');
        setLastError(detail);
      });

      candidate.on('close', () => {
        if (!alive) return;
        setRos((current) => (current === candidate ? null : current));
        setStatus('disconnected');
        retryTimer = setTimeout(open, 2000);
      });

      Promise.resolve(candidate.connect(url)).catch((err) => {
        if (!alive) return;
        setLastError(err?.message || 'Could not connect to rosbridge');
      });
    };

    open();

    return () => {
      alive = false;
      if (retryTimer) clearTimeout(retryTimer);
      if (connection) {
        try {
          connection.close();
        } catch {
          // already closed
        }
      }
      rosRef.current = null;
    };
  }, [url]);

  return { ros, status, lastError };
}
