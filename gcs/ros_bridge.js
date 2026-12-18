const WebSocket = require('ws');
const dgram = require('dgram');

const WS_PORT = 8765;
const UDP_PORT = 8766;
const HOST = '127.0.0.1';

const wss = new WebSocket.Server({ host: HOST, port: WS_PORT });
const udp = dgram.createSocket('udp4');

let lastPacketTime = 0;
const COMMANDS = new Set([
    'pre_flight',
    'start_mission',
    'pause',
    'resume',
    'return_to_exit',
    'emergency_stop',
    'emergency_reset',
    'reset_session',
]);

function broadcast(data) {
    const message = JSON.stringify(data);

    for (const client of wss.clients) {
        if (client.readyState === WebSocket.OPEN) {
            client.send(message);
        }
    }
}

wss.on('connection', (ws) => {
    console.log('GCS dashboard connected to ROS telemetry bridge');

    ws.send(JSON.stringify({
        source: 'NIDAR_ROS2',
        bridgeStatus: 'waiting_for_ros_data',
    }));

    ws.on('message', (raw) => {
        let packet;
        try {
            packet = JSON.parse(raw.toString());
        } catch {
            ws.send(JSON.stringify({
                source: 'NIDAR_BRIDGE',
                commandStatus: 'rejected',
                reason: 'invalid_json',
            }));
            return;
        }

        const command = packet && packet.type === 'command' ? packet.command : null;
        if (!COMMANDS.has(command)) {
            ws.send(JSON.stringify({
                source: 'NIDAR_BRIDGE',
                commandStatus: 'rejected',
                command: command || null,
                reason: 'unsupported_or_actuator_command_disabled',
            }));
            return;
        }

        const datagram = Buffer.from(JSON.stringify({
            source: 'NIDAR_GCS_COMMAND',
            command,
        }));
        udp.send(datagram, 8767, HOST, (error) => {
            ws.send(JSON.stringify({
                source: 'NIDAR_BRIDGE',
                commandStatus: error ? 'transport_error' : 'sent_to_local_udp',
                command,
                reason: error ? error.message : 'awaiting_mission_manager_status',
            }));
        });
    });

    ws.on('error', (error) => {
        console.error('WebSocket client error:', error.message);
    });
});

wss.on('listening', () => {
    console.log(`NIDAR WebSocket server listening on ws://${HOST}:${WS_PORT}`);
});

udp.on('message', (message) => {
    try {
        const packet = JSON.parse(message.toString());

        if (packet.source !== 'NIDAR_ROS2') {
            return;
        }

        lastPacketTime = Date.now();
        console.log(`ROS UDP packet received: ${message.length} bytes`);
        broadcast(packet);
    } catch (error) {
        console.error('Invalid ROS UDP packet:', error.message);
    }
});

udp.on('error', (error) => {
    console.error('UDP receiver error:', error.message);
});

udp.bind(UDP_PORT, HOST, () => {
    console.log(`ROS 2 UDP receiver listening on ${HOST}:${UDP_PORT}`);
});

setInterval(() => {
    if (Date.now() - lastPacketTime > 5000) {
        console.log('Waiting for ROS 2 telemetry...');
    }
}, 10000);

process.on('SIGINT', () => {
    console.log('\nStopping NIDAR telemetry bridge...');
    udp.close();
    wss.close(() => process.exit(0));
});
