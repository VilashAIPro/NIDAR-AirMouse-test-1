const http = require('http');
const https = require('https');
const fs = require('fs');
const path = require('path');
const crypto = require('crypto');
const net = require('net');

const PORT = Number(process.env.PORT) || 8080;
const ROOT = __dirname;

const MIME_TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'application/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
  '.jpg': 'image/jpeg',
  '.ico': 'image/x-icon',
};

function md5(str) {
  return crypto.createHash('md5').update(str).digest('hex');
}

function parseDigestChallenge(header) {
  const params = {};
  const regex = /([a-zA-Z0-9_-]+)=("([^"]*)"|([^,\s]*))/g;
  let match;
  while ((match = regex.exec(header)) !== null) {
    params[match[1].toLowerCase()] = match[3] !== undefined ? match[3] : match[4];
  }
  return params;
}

function buildDigestHeader(method, uri, username, password, wwwAuthHeader) {
  const params = parseDigestChallenge(wwwAuthHeader);
  const realm = params.realm || '';
  const nonce = params.nonce || '';
  const qop = (params.qop || '').split(',')[0].trim();
  const opaque = params.opaque;
  const nc = '00000001';
  const cnonce = crypto.randomBytes(8).toString('hex');

  const ha1 = md5(`${username}:${realm}:${password}`);
  const ha2 = md5(`${method}:${uri}`);
  const response = qop
    ? md5(`${ha1}:${nonce}:${nc}:${cnonce}:${qop}:${ha2}`)
    : md5(`${ha1}:${nonce}:${ha2}`);

  const parts = [
    `username="${username}"`,
    `realm="${realm}"`,
    `nonce="${nonce}"`,
    `uri="${uri}"`,
    `response="${response}"`,
  ];
  if (qop) {
    parts.push(`qop=${qop}`, `nc=${nc}`, `cnonce="${cnonce}"`);
  }
  if (opaque) {
    parts.push(`opaque="${opaque}"`);
  }
  return `Digest ${parts.join(', ')}`;
}


function isPrivateCameraIPv4(hostname) {
  if (net.isIP(hostname) !== 4) return false;
  const octets = hostname.split('.').map(Number);
  const [a, b] = octets;
  return (
    a === 10 ||
    (a === 172 && b >= 16 && b <= 31) ||
    (a === 192 && b === 168)
  );
}

function proxyCameraRequest(req, res, parsedReqUrl) {
  const targetRaw = parsedReqUrl.searchParams.get('url');
  const username = parsedReqUrl.searchParams.get('user') || '';
  const password = parsedReqUrl.searchParams.get('pass') || '';

  if (!targetRaw) {
    res.writeHead(400, { 'Content-Type': 'text/plain' });
    res.end('Missing url parameter');
    return;
  }

  let targetUrl;
  try {
    targetUrl = new URL(targetRaw);
  } catch {
    res.writeHead(400, { 'Content-Type': 'text/plain' });
    res.end('Invalid camera URL');
    return;
  }

  if (targetUrl.protocol !== 'http:' && targetUrl.protocol !== 'https:') {
    res.writeHead(400, { 'Content-Type': 'text/plain' });
    res.end('Unsupported protocol');
    return;
  }

  // This proxy is only for cameras on a private IPv4 LAN. Requiring a literal
  // RFC1918 address blocks public-host and DNS-rebinding SSRF targets.
  if (!isPrivateCameraIPv4(targetUrl.hostname)) {
    res.writeHead(403, { 'Content-Type': 'text/plain' });
    res.end('Camera proxy only permits private IPv4 camera addresses');
    return;
  }

  const clientClosed = { value: false };
  let activeUpstream = null;

  req.on('close', () => {
    clientClosed.value = true;
    if (activeUpstream) activeUpstream.destroy();
  });

  const makeUpstreamRequest = (authHeader, isDigestRetry) => {
    if (clientClosed.value) return;

    const transport = targetUrl.protocol === 'https:' ? https : http;
    const headers = {};
    if (authHeader) headers.Authorization = authHeader;

    const upstreamReq = transport.request(
      targetUrl,
      { method: 'GET', headers, timeout: 8000 },
      (upstreamRes) => {
        const wwwAuth = upstreamRes.headers['www-authenticate'];
        if (
          upstreamRes.statusCode === 401 &&
          !isDigestRetry &&
          username &&
          wwwAuth &&
          /^Digest\s+/i.test(wwwAuth)
        ) {
          upstreamRes.resume();
          const uri = `${targetUrl.pathname}${targetUrl.search}`;
          const digestAuth = buildDigestHeader('GET', uri, username, password, wwwAuth);
          makeUpstreamRequest(digestAuth, true);
          return;
        }

        if (clientClosed.value) {
          upstreamRes.destroy();
          return;
        }

        const outHeaders = {
          'Content-Type': upstreamRes.headers['content-type'] || 'application/octet-stream',
          'Cache-Control': 'no-store, no-cache, must-revalidate',
          Pragma: 'no-cache',
        };
        res.writeHead(upstreamRes.statusCode || 200, outHeaders);
        upstreamRes.pipe(res);
      }
    );

    activeUpstream = upstreamReq;

    upstreamReq.on('timeout', () => {
      upstreamReq.destroy(new Error('Camera upstream timed out'));
    });

    upstreamReq.on('error', (err) => {
      if (clientClosed.value || res.headersSent) return;
      res.writeHead(502, { 'Content-Type': 'text/plain' });
      res.end(`Camera proxy error: ${err.message}`);
    });

    upstreamReq.end();
  };

  const initialAuth =
    username || password
      ? `Basic ${Buffer.from(`${username}:${password}`).toString('base64')}`
      : null;

  makeUpstreamRequest(initialAuth, false);
}

const server = http.createServer((req, res) => {
  const parsedUrl = new URL(req.url || '/', `http://127.0.0.1:${PORT}`);
  const urlPath = parsedUrl.pathname;

  if (urlPath === '/api/cam-proxy') {
    proxyCameraRequest(req, res, parsedUrl);
    return;
  }

  const relPath = urlPath === '/' ? 'index.html' : urlPath.replace(/^\/+/, '');
  const filePath = path.resolve(ROOT, relPath);

  const relativePath = path.relative(ROOT, filePath);
  if (relativePath.startsWith('..') || path.isAbsolute(relativePath)) {
    res.writeHead(403, { 'Content-Type': 'text/plain' });
    res.end('Forbidden');
    return;
  }

  fs.readFile(filePath, (err, content) => {
    if (err) {
      res.writeHead(404, { 'Content-Type': 'text/plain' });
      res.end('Not Found');
      return;
    }
    const ext = path.extname(filePath).toLowerCase();
    res.writeHead(200, { 'Content-Type': MIME_TYPES[ext] || 'application/octet-stream' });
    res.end(content);
  });
});

server.listen(PORT, '127.0.0.1', () => {
  console.log(`NIDAR AIRMOUSE GCS running at http://localhost:${PORT}`);
});
