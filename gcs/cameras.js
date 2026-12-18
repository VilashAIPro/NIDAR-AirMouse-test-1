/**
 * NIDAR 2026-27 — Multi-Sensor Camera Feed Renderer
 * Renders real incoming camera frames from WebSocket telemetry or direct IP /
 * Phone Camera streams (MJPEG or periodic JPEG snapshot), and displays clean
 * offline/waiting status when no stream is active.
 */

class CameraFeedRenderer {
  constructor() {
    this.state = {
      connected: false,
      phase: 'disconnected',
    };
    this.frames = {
      front: null,
      downward: null,
    };
    this.streams = {
      front: null,
      downward: null,
    };
    this.onStreamStatusChange = null;
  }

  updateState(partial) {
    Object.assign(this.state, partial);
  }

  normalizeStreamUrl(rawInput, mode = 'auto') {
    let input = String(rawInput || '').trim();
    if (!input) return null;

    if (!/^https?:\/\//i.test(input)) {
      input = `http://${input}`;
    }

    try {
      const parsed = new URL(input);
      if (!parsed.port && !parsed.pathname.replace(/\//g, '')) {
        parsed.port = '8080';
      }
      if (parsed.pathname === '/' || parsed.pathname === '') {
        parsed.pathname = mode === 'snapshot' ? '/shot.jpg' : '/video';
      }
      return parsed.toString();
    } catch {
      return input;
    }
  }

  connectIpStream(channel, rawInput, mode = 'auto', options = {}) {
    this.disconnectIpStream(channel, true);
    const url = this.normalizeStreamUrl(rawInput, mode);
    if (!url) return null;

    const username = String(options.username || '');
    const password = String(options.password || '');
    const useProxy = Boolean(options.useProxy || username || password);

    const resolvedMode =
      mode === 'snapshot' || (mode === 'auto' && /\.(jpe?g|png|webp)(\?.*)?$/i.test(url))
        ? 'snapshot'
        : 'mjpeg';

    const fetchUrl = useProxy
      ? `/api/cam-proxy?url=${encodeURIComponent(url)}&user=${encodeURIComponent(username)}&pass=${encodeURIComponent(password)}`
      : url;

    const img = new Image();
    img.decoding = 'async';

    const streamInfo = {
      channel,
      url,
      fetchUrl,
      mode: resolvedMode,
      useProxy,
      status: 'connecting', // 'connecting' | 'live' | 'error'
      errorMsg: '',
      img,
      hasFrame: false,
      timerId: null,
    };

    const notify = () => {
      if (typeof this.onStreamStatusChange === 'function') {
        this.onStreamStatusChange(channel, { ...streamInfo });
      }
    };

    img.onload = () => {
      if (this.streams[channel] !== streamInfo) return;
      const wasLive = streamInfo.status === 'live';
      streamInfo.status = 'live';
      streamInfo.hasFrame = true;
      streamInfo.errorMsg = '';
      if (!wasLive) notify();
    };

    img.onerror = () => {
      if (this.streams[channel] !== streamInfo) return;
      streamInfo.status = 'error';
      streamInfo.errorMsg = useProxy
        ? 'Check IP, port, username/password, or Wi-Fi'
        : 'Check phone IP, port, and Wi-Fi connection';
      notify();
    };

    this.streams[channel] = streamInfo;
    notify();

    if (resolvedMode === 'snapshot') {
      const loadSnap = () => {
        if (this.streams[channel] !== streamInfo) return;
        const sep = fetchUrl.includes('?') ? '&' : '?';
        img.src = `${fetchUrl}${sep}_t=${Date.now()}`;
      };
      loadSnap();
      streamInfo.timerId = setInterval(loadSnap, 120);
    } else {
      img.src = fetchUrl;
    }

    return streamInfo;
  }

  disconnectIpStream(channel, silent = false) {
    const existing = this.streams[channel];
    if (!existing) return;
    if (existing.timerId) {
      clearInterval(existing.timerId);
    }
    try {
      existing.img.onload = null;
      existing.img.onerror = null;
      existing.img.src = '';
    } catch {
      // Ignore cleanup errors
    }
    this.streams[channel] = null;
    if (!silent && typeof this.onStreamStatusChange === 'function') {
      this.onStreamStatusChange(channel, null);
    }
  }

  getStreamInfo(channel) {
    return this.streams[channel] || null;
  }

  updateFrames(frameMap) {
    if (!frameMap || typeof frameMap !== 'object') return;
    ['front', 'downward'].forEach((key) => {
      const src = frameMap[key];
      if (!src) return;
      if (typeof src === 'string') {
        const img = new Image();
        img.onload = () => {
          this.frames[key] = img;
        };
        img.src = src;
      } else if (src instanceof HTMLImageElement || src instanceof HTMLCanvasElement) {
        this.frames[key] = src;
      }
    });
  }

  clearFrames() {
    this.frames = { front: null, downward: null };
  }

  tick() {
    const canvases = document.querySelectorAll('canvas[data-sim-cam]');
    canvases.forEach((canvas) => {
      const rect = canvas.getBoundingClientRect();
      if (rect.width < 10 || rect.height < 10) return;

      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const targetW = Math.floor(rect.width * dpr);
      const targetH = Math.floor(rect.height * dpr);
      if (canvas.width !== targetW || canvas.height !== targetH) {
        canvas.width = targetW;
        canvas.height = targetH;
      }

      const ctx = canvas.getContext('2d');
      ctx.save();
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

      const type = canvas.dataset.simCam;
      const stream = this.streams[type];

      if (stream) {
        if (stream.hasFrame && stream.img.complete && (stream.img.naturalWidth || stream.img.width) > 0) {
          this._drawImageCover(ctx, stream.img, rect.width, rect.height);
          this._drawStreamBadge(ctx, rect.width, rect.height, stream);
        } else {
          this._drawStreamStatus(ctx, rect.width, rect.height, stream);
        }
      } else {
        const frame = this.state.connected ? this.frames[type] : null;
        if (frame) {
          this._drawImageCover(ctx, frame, rect.width, rect.height);
        } else {
          this._drawStandbyCam(ctx, rect.width, rect.height, type);
        }
      }
      ctx.restore();
    });
  }

  _drawImageCover(ctx, img, w, h) {
    const iw = img.naturalWidth || img.width || w;
    const ih = img.naturalHeight || img.height || h;
    const scale = Math.max(w / iw, h / ih);
    const dw = iw * scale;
    const dh = ih * scale;
    ctx.drawImage(img, (w - dw) / 2, (h - dh) / 2, dw, dh);
  }

  _drawStreamBadge(ctx, w, h, stream) {
    ctx.fillStyle = 'rgba(8, 11, 17, 0.72)';
    ctx.fillRect(6, h - 22, Math.min(w - 12, 240), 16);
    ctx.fillStyle = '#4ade80';
    ctx.font = '600 9px "JetBrains Mono", monospace';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    ctx.fillText(`PHONE CAM LIVE • ${stream.mode.toUpperCase()}`, 10, h - 14);
  }

  _drawStreamStatus(ctx, w, h, stream) {
    ctx.fillStyle = '#06080d';
    ctx.fillRect(0, 0, w, h);

    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';

    if (stream.status === 'error') {
      ctx.fillStyle = '#f87171';
      ctx.font = '700 10.5px "JetBrains Mono", monospace';
      ctx.fillText('PHONE STREAM UNREACHABLE', w / 2, h / 2 - 10);
      ctx.fillStyle = 'rgba(148, 163, 184, 0.85)';
      ctx.font = '500 9.5px "Inter", sans-serif';
      ctx.fillText(stream.url, w / 2, h / 2 + 6);
      ctx.fillStyle = 'rgba(100, 116, 139, 0.85)';
      ctx.fillText(stream.errorMsg || 'Verify IP & port', w / 2, h / 2 + 21);
    } else {
      ctx.fillStyle = '#38bdf8';
      ctx.font = '700 10.5px "JetBrains Mono", monospace';
      ctx.fillText('CONNECTING PHONE CAMERA...', w / 2, h / 2 - 6);
      ctx.fillStyle = 'rgba(148, 163, 184, 0.8)';
      ctx.font = '500 9px "Inter", sans-serif';
      ctx.fillText(stream.url, w / 2, h / 2 + 10);
    }
  }

  _drawStandbyCam(ctx, w, h, type) {
    ctx.fillStyle = '#06080d';
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = 'rgba(30, 41, 59, 0.35)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, h / 2); ctx.lineTo(w, h / 2);
    ctx.moveTo(w / 2, 0); ctx.lineTo(w / 2, h);
    ctx.stroke();

    const tag = type === 'downward' ? 'OPTICAL FLOW' : 'RGB-D';
    ctx.fillStyle = 'rgba(148, 163, 184, 0.68)';
    ctx.font = '700 10px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';

    if (!this.state.connected) {
      ctx.fillText(`NO VIDEO SIGNAL (${tag})`, w / 2, h / 2 - 6);
      ctx.fillStyle = 'rgba(100, 116, 139, 0.75)';
      ctx.font = '500 9px "Inter", sans-serif';
      ctx.fillText(
        type === 'front' ? 'Click PHONE CAM or connect drone' : 'Connect drone to start live feed',
        w / 2,
        h / 2 + 10
      );
    } else {
      ctx.fillText(`AWAITING STREAM (${tag})`, w / 2, h / 2 - 6);
      ctx.fillStyle = 'rgba(100, 116, 139, 0.75)';
      ctx.font = '500 9px "Inter", sans-serif';
      ctx.fillText('Waiting for live camera frames', w / 2, h / 2 + 10);
    }
  }
}

window.CameraFeedRenderer = CameraFeedRenderer;
