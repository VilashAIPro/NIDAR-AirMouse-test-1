# NIDAR AirMouse — GCS UI Integration Report

Date: 2026-12-18

## Integration completed

The supplied `nidar-airmouse-gcs-main.zip` frontend has replaced the previous
GCS frontend assets in `gcs/`:

- `index.html`
- `styles.css`
- `app.js`
- `map.js`
- `cameras.js`
- `server.js`

The existing NIDAR ROS/WebSocket bridge was retained:
- `gcs/ros_bridge.js`
- `gcs/package-lock.json`
- `ws` dependency and `npm run bridge` script

The supplied UI and existing ROS bridge use the same WebSocket endpoint
(`ws://localhost:8765`) and the bridge command allowlist matches the UI's
software mission commands.

## Safety adjustments made during integration

- Browser-side command allowlist prevents sending `set_mode`, `land`, or other
  actuator commands.
- Flight-mode selector is disabled.
- Landing control remains disabled.
- The emergency button is labelled SOFTWARE HOLD and explains that it does not
  stop motors, disarm, hover, or replace a physical emergency stop.
- Mission start, pause, resume and return are described as software planning
  requests, not physical flight commands.
- Mission-manager `complete` status is handled separately from a confirmed
  physical landing.
- Camera proxy accepts only RFC1918 private IPv4 literal addresses and rejects
  public hosts, hostnames, loopback and unsupported protocols.
- Static file path validation uses `path.relative` to avoid simple path-prefix
  traversal mistakes.

## Verification performed in this environment

- ZIP archives: source archives opened and passed ZIP integrity checks.
- Existing navigation + mission tests: 26 passed.
- JavaScript syntax: all `gcs/*.js` files passed `node --check`.
- ROS package XML: all package manifests parsed successfully.
- GCS HTTP server: `/` and `/app.js` returned HTTP 200.
- Camera proxy: a public IPv4 target was rejected with HTTP 403.
- UI command literals match the retained bridge allowlist.

## Not verified / remaining

- `npm ci` did not finish in this environment (dependency download timed out);
  therefore the `ws` bridge runtime was not started here.
- ROS 2 / colcon / rclpy were unavailable; a full ROS workspace build and live
  ROS topic test were not run.
- Browser automation and visual screenshot comparison were not run.
- No physical drone was connected. No arming, takeoff, landing or motor command
  was tested or implemented.
- Camera proxy has only a private-IP allowlist; it should remain bound to
  localhost and must not be exposed to the public internet.

## Next validation sequence

1. On the Ubuntu ROS 2 machine, run `npm ci` inside `gcs/`.
2. Start `npm run bridge` and `npm start` in separate terminals.
3. Build the ROS workspace and launch the software-only nodes.
4. Verify `/map`, `/odom`, `/nidar/mission/status`, `/nidar/survivors`,
   `/nidar/path_valid`, and GCS command round-trip.
5. Run simulation-only tests before any hardware is connected.

This package is a software integration prototype, not a flight-ready system.
