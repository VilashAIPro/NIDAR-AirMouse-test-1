const WebSocket = require('ws');

const PORT = 8765;
const wss = new WebSocket.Server({ port: PORT });

console.log(`NIDAR ROS Bridge running on ws://localhost:${PORT}`);

wss.on('connection', (ws) => {
    console.log('GCS connected to ROS bridge');

    ws.send(JSON.stringify({
        phase: 'preflight',
        bridgeStatus: 'connected',
        source: 'NIDAR ROS 2'
    }));

    ws.on('close', () => {
        console.log('GCS disconnected');
    });
});

function broadcast(data) {
    const message = JSON.stringify(data);

    wss.clients.forEach((client) => {
        if (client.readyState === WebSocket.OPEN) {
            client.send(message);
        }
    });
}

// Temporary connection test — not real drone telemetry.
setInterval(() => {
    broadcast({
        source: 'NIDAR_BRIDGE_TEST',
        bridgeStatus: 'online',
        timestamp: new Date().toISOString()
    });
}, 2000);
