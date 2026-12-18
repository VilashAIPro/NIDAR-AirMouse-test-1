# NIDAR 2026–27 — Mission 2: AirMouse GCS

This folder uses the UI supplied in `nidar-airmouse-gcs-main.zip`, integrated
with the existing NIDAR ROS 2/WebSocket bridge from the rebuilt project.

## Start

Terminal 1 — from this folder, install the WebSocket bridge dependency:

```bash
npm install
```

Terminal 2 — start the local WebSocket/UDP bridge:

```bash
npm run bridge
```

Terminal 3 — start the dashboard:

```bash
npm start
```

Open `http://localhost:8080`. The browser connects to
`ws://localhost:8765` by default.

The ROS 2 `nidar_gcs_bridge` node sends telemetry to localhost UDP port `8766`
and receives software mission-planning requests on localhost UDP port `8767`.

## UI integration

- 3D map renderer, dashboard layout, camera panels and CSS are from the
  separately supplied `nidar-airmouse-gcs` repository.
- `ros_bridge.js` is retained from the rebuilt NIDAR project.
- `package.json` retains the `ws` dependency and adds the `bridge` script.
- The HTTP server includes the camera proxy, restricted to literal RFC1918
  private IPv4 addresses to reduce SSRF exposure.

## Safety boundary

This dashboard is **software-prototype only**. The allowed WebSocket commands
are `pre_flight`, `start_mission`, `pause`, `resume`, `return_to_exit`,
`emergency_stop`, `emergency_reset`, and `reset_session`.

These are mission-planning requests, not flight-controller commands. Flight
mode changes and landing controls are disabled. The SOFTWARE HOLD action does
not stop motors, disarm, hover, or replace a physical emergency stop.
Do not connect, arm, or fly a physical vehicle until a separately reviewed
flight-controller integration and hardware failsafe are implemented.

## Camera proxy limitation

The camera proxy accepts only private IPv4 literal addresses (10/8, 172.16/12,
192.168/16). Hostnames, public addresses, loopback and non-HTTP protocols are
rejected. Do not expose this development server to the public internet.
