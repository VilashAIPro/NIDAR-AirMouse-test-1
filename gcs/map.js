/**
 * NIDAR 2026-27 — 3D Occupancy Grid & SLAM Map Renderer
 * True interactive 3D perspective engine with mouse-drag 3D orbit, pan, zoom,
 * 3D extruded walls & unexplored blocks, 3D elevated trajectory, 3D survivor
 * beacons, and a 3D hovering quadcopter with live LiDAR FOV cone.
 */

class OccupancyMapRenderer {
  constructor(canvas, tooltipEl) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.tooltipEl = tooltipEl;

    // Logical map dimensions (in 0.25m grid cells): 48 x 30 cells
    this.cols = 48;
    this.rows = 30;

    // 3D Camera State (yaw = Z-rotation, pitch = tilt from top-down)
    this.viewPreset = '3d'; // '3d' | 'iso' | '2d'
    this.yaw = -0.28;
    this.pitch = 0.72;
    this.targetYaw = -0.28;
    this.targetPitch = 0.72;
    this.zoom = 1.05;
    this.panX = 0;
    this.panY = 12;

    this.dragMode = null; // 'orbit' | 'pan'
    this.dragLast = { x: 0, y: 0 };

    // Display state
    this.mode = 'occupancy'; // 'occupancy' | 'pointcloud' | 'heatmap'
    this.layers = {
      grid: true,
      frontiers: true,
      trajectory: true,
      labels: true,
    };
    this.selectedSurvivorId = null;
    this.hoverCell = null;
    this.animTime = 0;

    // Empty occupancy grid until live SLAM data arrives from telemetry
    // 0 = void/outside, 1 = explored/open, 2 = unexplored, 3 = obstacle wall, 4 = frontier
    this.grid = this._createEmptyGrid();
    this.hasMapData = false;

    this.survivorNodes = [];
    this.entryPoint = null;
    this.exitPoint = null;

    this.connected = false;
    this.missionPhase = 'disconnected';
    this.armed = false;
    this.discoveredSurvivorIds = new Set();
    this.exitFound = false;

    this.trajectory = [];
    this.drone = null;

    this._bindEvents();
    this._resizeObserver = new ResizeObserver(() => this.resize());
    if (this.canvas.parentElement) {
      this._resizeObserver.observe(this.canvas.parentElement);
    }
    this.resize();
  }

  _createEmptyGrid() {
    return Array.from({ length: this.rows }, () => Array(this.cols).fill(0));
  }

  resetMission(connected = false) {
    this.connected = connected;
    this.missionPhase = connected ? 'preflight' : 'disconnected';
    this.armed = false;
    this.hasMapData = false;
    this.discoveredSurvivorIds.clear();
    this.exitFound = false;
    this.survivorNodes = [];
    this.entryPoint = null;
    this.exitPoint = null;
    this.grid = this._createEmptyGrid();
    this.trajectory = [];
    this.drone = null;
    this.render();
  }

  setMissionState({
    connected,
    phase,
    armed,
    discoveredIds,
    exitFound,
    dronePose,
    altitude,
    grid,
    cells,
    trajectory,
    survivors,
    entry,
    exit,
  }) {
    if (typeof connected === 'boolean') this.connected = connected;
    if (typeof phase === 'string') this.missionPhase = phase;
    if (typeof armed === 'boolean') this.armed = armed;
    if (typeof exitFound === 'boolean') this.exitFound = exitFound;
    if (Array.isArray(discoveredIds)) {
      this.discoveredSurvivorIds = new Set(discoveredIds);
    }

    if (Array.isArray(grid) && grid.length > 0 && Array.isArray(grid[0])) {
      this.rows = grid.length;
      this.cols = grid[0].length;
      this.grid = grid.map((row) => row.slice());
      this.hasMapData = true;
    }

    if (Array.isArray(cells)) {
      for (const cell of cells) {
        if (
          cell &&
          Number.isInteger(cell.x) &&
          Number.isInteger(cell.y) &&
          cell.y >= 0 &&
          cell.y < this.rows &&
          cell.x >= 0 &&
          cell.x < this.cols &&
          typeof cell.val === 'number'
        ) {
          this.grid[cell.y][cell.x] = cell.val;
          this.hasMapData = true;
        }
      }
    }

    if (entry && typeof entry.x === 'number' && typeof entry.y === 'number') {
      this.entryPoint = { x: entry.x, y: entry.y };
    }
    if (exit && typeof exit.x === 'number' && typeof exit.y === 'number') {
      this.exitPoint = { x: exit.x, y: exit.y };
    }

    if (Array.isArray(survivors)) {
      this.survivorNodes = survivors
        .filter((s) => s && s.found && typeof s.x === 'number' && typeof s.y === 'number')
        .map((s) => ({ id: s.id, x: s.x, y: s.y }));
    }

    const altM = typeof altitude === 'number' ? altitude : (this.drone ? this.drone.altitudeM : 0);
    const zUnits = 0.12 + altM * 0.42;

    if (Array.isArray(trajectory)) {
      this.trajectory = trajectory
        .filter((p) => p && typeof p.x === 'number' && typeof p.y === 'number')
        .map((p) => ({ x: p.x, y: p.y, z: typeof p.z === 'number' ? p.z : zUnits }));
    }

    if (dronePose && typeof dronePose.x === 'number' && typeof dronePose.y === 'number') {
      const headingRad = typeof dronePose.headingRad === 'number'
        ? dronePose.headingRad
        : (this.drone ? this.drone.headingRad : 0);
      this.drone = {
        x: dronePose.x,
        y: dronePose.y,
        z: zUnits,
        altitudeM: altM,
        headingRad,
      };
      if (!Array.isArray(trajectory)) {
        this.trajectory.push({ x: dronePose.x, y: dronePose.y, z: zUnits });
        if (this.trajectory.length > 300) this.trajectory.shift();
      }
    } else if (this.drone && typeof altitude === 'number') {
      this.drone.altitudeM = altM;
      this.drone.z = zUnits;
    }

    this.render();
  }

  getStats() {
    let explored = 0;
    let knownCells = 0;
    let frontiers = 0;
    for (let r = 0; r < this.rows; r++) {
      for (let c = 0; c < this.cols; c++) {
        const v = this.grid[r][c];
        if (v === 1) {
          explored++;
          knownCells++;
        } else if (v === 2) {
          knownCells++;
        } else if (v === 4) {
          frontiers++;
          knownCells++;
        }
      }
    }
    const exploredPct = knownCells > 0 ? Math.min(100, (explored / knownCells) * 100) : 0;
    const headingDeg = this.drone
      ? ((Math.round((this.drone.headingRad * 180) / Math.PI) + 90) % 360 + 360) % 360
      : null;
    return { exploredPct, frontierCount: frontiers, headingDeg, hasMapData: this.hasMapData };
  }

  resize() {
    const parent = this.canvas.parentElement;
    if (!parent) return;
    const rect = parent.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    this.width = Math.max(100, rect.width);
    this.height = Math.max(100, rect.height);
    this.canvas.width = Math.floor(this.width * dpr);
    this.canvas.height = Math.floor(this.height * dpr);
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    this.render();
  }

  setViewPreset(preset) {
    this.viewPreset = preset;
    if (preset === '3d') {
      this.targetYaw = -0.28;
      this.targetPitch = 0.72;
      this.panX = 0;
      this.panY = 12;
      this.zoom = 1.05;
    } else if (preset === 'iso') {
      this.targetYaw = 0.65;
      this.targetPitch = 0.85;
      this.panX = 0;
      this.panY = 16;
      this.zoom = 1.0;
    } else if (preset === '2d') {
      this.targetYaw = 0;
      this.targetPitch = 0;
      this.panX = 0;
      this.panY = 0;
      this.zoom = 1.0;
    }
    this.render();
  }

  zoomBy(factor) {
    this.zoom = Math.max(0.6, Math.min(3.4, this.zoom * factor));
    this.render();
  }

  recenter() {
    this.setViewPreset(this.viewPreset);
  }

  setMode(mode) {
    this.mode = mode;
    this.render();
  }

  setLayer(key, enabled) {
    this.layers[key] = enabled;
    this.render();
  }

  selectSurvivor(id) {
    this.selectedSurvivorId = id;
    this.render();
  }

  // =========================================================================
  // 3D CAMERA PROJECTION
  // =========================================================================
  _getBaseScale() {
    const pad = 28;
    const availW = Math.max(120, this.width - pad * 2);
    const availH = Math.max(120, this.height - pad * 2);
    return Math.min(availW / this.cols, availH / this.rows) * this.zoom;
  }

  _project(gx, gy, gz = 0) {
    const wx = gx - this.cols / 2;
    const wy = gy - this.rows / 2;
    const wz = gz;

    const cy = Math.cos(this.yaw);
    const sy = Math.sin(this.yaw);
    const rx = wx * cy - wy * sy;
    const ry = wx * sy + wy * cy;

    const cp = Math.cos(this.pitch);
    const sp = Math.sin(this.pitch);
    const camY = ry * cp - wz * sp;
    const depth = ry * sp + wz * cp;

    const camDist = 92;
    const persp = this.pitch < 0.02 ? 1 : camDist / Math.max(22, camDist - depth);
    const scale = this._getBaseScale() * persp;

    return {
      x: this.width / 2 + this.panX + rx * scale,
      y: this.height / 2 + this.panY + camY * scale,
      depth,
      scale,
    };
  }

  _screenToFloorGrid(mx, my) {
    // Invert projection on z = 0 plane via fixed-point refinement
    const base = this._getBaseScale();
    const cy = Math.cos(this.yaw);
    const sy = Math.sin(this.yaw);
    const cp = Math.cos(this.pitch);
    const sp = Math.sin(this.pitch);
    const camDist = 92;

    let rx = (mx - this.width / 2 - this.panX) / base;
    let ry = (my - this.height / 2 - this.panY) / (base * Math.max(0.22, cp));

    for (let i = 0; i < 4; i++) {
      const depth = ry * sp;
      const persp = this.pitch < 0.02 ? 1 : camDist / Math.max(22, camDist - depth);
      rx = (mx - this.width / 2 - this.panX) / (base * persp);
      ry = (my - this.height / 2 - this.panY) / (base * persp * Math.max(0.22, cp));
    }

    const wx = rx * cy + ry * sy;
    const wy = -rx * sy + ry * cy;
    return {
      gx: Math.floor(wx + this.cols / 2),
      gy: Math.floor(wy + this.rows / 2),
    };
  }

  _bindEvents() {
    this.canvas.addEventListener('contextmenu', (e) => e.preventDefault());

    this.canvas.addEventListener('mousedown', (e) => {
      this.dragMode = e.button === 2 || e.shiftKey ? 'pan' : 'orbit';
      this.dragLast = { x: e.clientX, y: e.clientY };
    });

    window.addEventListener('mouseup', () => {
      this.dragMode = null;
    });

    this.canvas.addEventListener('mousemove', (e) => {
      if (this.dragMode === 'orbit') {
        const dx = e.clientX - this.dragLast.x;
        const dy = e.clientY - this.dragLast.y;
        this.dragLast = { x: e.clientX, y: e.clientY };
        this.yaw += dx * 0.008;
        this.pitch = Math.max(0, Math.min(1.22, this.pitch + dy * 0.007));
        this.targetYaw = this.yaw;
        this.targetPitch = this.pitch;
        this.render();
      } else if (this.dragMode === 'pan') {
        const dx = e.clientX - this.dragLast.x;
        const dy = e.clientY - this.dragLast.y;
        this.dragLast = { x: e.clientX, y: e.clientY };
        this.panX += dx;
        this.panY += dy;
        this.render();
      }

      const rect = this.canvas.getBoundingClientRect();
      const { gx, gy } = this._screenToFloorGrid(e.clientX - rect.left, e.clientY - rect.top);
      if (gx >= 0 && gx < this.cols && gy >= 0 && gy < this.rows) {
        this.hoverCell = { gx, gy, val: this.grid[gy][gx] };
        const names = ['Outside', 'Explored', 'Unexplored', '3D Obstacle Wall', 'Next Path (Frontier)'];
        if (this.tooltipEl) {
          this.tooltipEl.textContent = `3D CELL (${gx}, ${gy}) • ${(gx * 0.25).toFixed(2)}m, ${(gy * 0.25).toFixed(2)}m • ${names[this.grid[gy][gx]]}`;
        }
      } else {
        this.hoverCell = null;
        if (this.tooltipEl) {
          this.tooltipEl.textContent = 'DRAG TO ORBIT 3D • SHIFT+DRAG PAN • SCROLL ZOOM';
        }
      }
    });

    this.canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      const factor = e.deltaY < 0 ? 1.12 : 0.89;
      this.zoomBy(factor);
    }, { passive: false });
  }

  tick(dt) {
    this.animTime += dt;
    // Smoothly interpolate camera presets
    this.yaw += (this.targetYaw - this.yaw) * Math.min(1, dt * 8);
    this.pitch += (this.targetPitch - this.pitch) * Math.min(1, dt * 8);
    this.render();
  }

  // =========================================================================
  // 3D DRAWING PRIMITIVES
  // =========================================================================
  _drawPoly(ctx, pts, fill, stroke, lineWidth = 0.8) {
    ctx.beginPath();
    ctx.moveTo(pts[0].x, pts[0].y);
    for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i].x, pts[i].y);
    ctx.closePath();
    if (fill) {
      ctx.fillStyle = fill;
      ctx.fill();
    }
    if (stroke) {
      ctx.strokeStyle = stroke;
      ctx.lineWidth = lineWidth;
      ctx.stroke();
    }
  }

  _drawPrism(ctx, x0, y0, x1, y1, z0, z1, colors) {
    const b0 = this._project(x0, y0, z0);
    const b1 = this._project(x1, y0, z0);
    const b2 = this._project(x1, y1, z0);
    const b3 = this._project(x0, y1, z0);

    const t0 = this._project(x0, y0, z1);
    const t1 = this._project(x1, y0, z1);
    const t2 = this._project(x1, y1, z1);
    const t3 = this._project(x0, y1, z1);

    if (this.pitch > 0.04) {
      // Draw only visible side faces (normal facing camera based on sorted face depth)
      const faces = [
        { pts: [b0, b1, t1, t0], depth: (b0.depth + b1.depth) * 0.5, fill: colors.sideA },
        { pts: [b1, b2, t2, t1], depth: (b1.depth + b2.depth) * 0.5, fill: colors.sideB },
        { pts: [b2, b3, t3, t2], depth: (b2.depth + b3.depth) * 0.5, fill: colors.sideA },
        { pts: [b3, b0, t0, t3], depth: (b3.depth + b0.depth) * 0.5, fill: colors.sideB },
      ];
      faces.sort((a, b) => a.depth - b.depth);
      // Back 2 faces are hidden; draw front 2 faces
      for (let i = 2; i < 4; i++) {
        this._drawPoly(ctx, faces[i].pts, faces[i].fill, colors.stroke, 0.55);
      }
    }

    // Top face
    this._drawPoly(ctx, [t0, t1, t2, t3], colors.top, colors.topStroke || colors.stroke, 0.7);
  }

  render() {
    const ctx = this.ctx;
    if (!this.width || !this.height) return;

    ctx.clearRect(0, 0, this.width, this.height);

    // Deep tactical 3D backdrop
    const bg = ctx.createRadialGradient(
      this.width * 0.5, this.height * 0.45, 20,
      this.width * 0.5, this.height * 0.5, Math.max(this.width, this.height) * 0.75
    );
    bg.addColorStop(0, '#0b1220');
    bg.addColorStop(1, '#05070c');
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, this.width, this.height);

    // 1. 3D Floor Reference Grid Plane (z = 0)
    if (this.layers.grid) {
      ctx.lineWidth = 1;
      ctx.strokeStyle = 'rgba(30, 41, 59, 0.36)';
      ctx.beginPath();
      for (let c = 0; c <= this.cols; c += 2) {
        const a = this._project(c, 0, 0);
        const b = this._project(c, this.rows, 0);
        ctx.moveTo(a.x, a.y);
        ctx.lineTo(b.x, b.y);
      }
      for (let r = 0; r <= this.rows; r += 2) {
        const a = this._project(0, r, 0);
        const b = this._project(this.cols, r, 0);
        ctx.moveTo(a.x, a.y);
        ctx.lineTo(b.x, b.y);
      }
      ctx.stroke();

      // Major 1.0m lines
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.14)';
      ctx.beginPath();
      for (let c = 0; c <= this.cols; c += 4) {
        const a = this._project(c, 0, 0);
        const b = this._project(c, this.rows, 0);
        ctx.moveTo(a.x, a.y);
        ctx.lineTo(b.x, b.y);
      }
      for (let r = 0; r <= this.rows; r += 4) {
        const a = this._project(0, r, 0);
        const b = this._project(this.cols, r, 0);
        ctx.moveTo(a.x, a.y);
        ctx.lineTo(b.x, b.y);
      }
      ctx.stroke();
    }

    // 2. Floor Tiles (val === 1 explored, val === 4 frontier, flat base of val === 2)
    for (let r = 0; r < this.rows; r++) {
      for (let c = 0; c < this.cols; c++) {
        const val = this.grid[r][c];
        if (val === 0 || val === 3) continue;

        if (this.mode === 'pointcloud') {
          if (val === 1) {
            const p = this._project(c + 0.5, r + 0.5, 0);
            ctx.fillStyle = 'rgba(56, 189, 248, 0.35)';
            ctx.fillRect(p.x - 1, p.y - 1, 2, 2);
          } else if (val === 4 && this.layers.frontiers) {
            const p = this._project(c + 0.5, r + 0.5, 0.2);
            ctx.fillStyle = '#facc15';
            ctx.fillRect(p.x - 2, p.y - 2, 4, 4);
          }
          continue;
        }

        if (val === 1) {
          const p0 = this._project(c, r, 0);
          const p1 = this._project(c + 1, r, 0);
          const p2 = this._project(c + 1, r + 1, 0);
          const p3 = this._project(c, r + 1, 0);
          const fill = this.mode === 'heatmap' ? 'rgba(14, 165, 233, 0.45)' : 'rgba(30, 64, 138, 0.65)';
          const stroke = this.layers.grid ? 'rgba(96, 165, 250, 0.2)' : null;
          this._drawPoly(ctx, [p0, p1, p2, p3], fill, stroke, 0.6);
        } else if (val === 2 && this.pitch <= 0.04) {
          const p0 = this._project(c, r, 0);
          const p1 = this._project(c + 1, r, 0);
          const p2 = this._project(c + 1, r + 1, 0);
          const p3 = this._project(c, r + 1, 0);
          this._drawPoly(ctx, [p0, p1, p2, p3], 'rgba(24, 29, 41, 0.85)', 'rgba(51, 65, 85, 0.25)', 0.5);
        }
      }
    }

    // 3. Entry & Exit 3D Portals
    this._drawEntryExit(ctx);

    // 4. Collect 3D Depth-Sorted Objects (Unexplored slabs, Red 3D Walls, Frontiers, Beacons, Drone)
    const drawables = [];

    for (let r = 0; r < this.rows; r++) {
      for (let c = 0; c < this.cols; c++) {
        const val = this.grid[r][c];
        if (val === 2 && this.pitch > 0.04 && this.mode !== 'pointcloud') {
          const center = this._project(c + 0.5, r + 0.5, 0.25);
          drawables.push({
            depth: center.depth,
            draw: () => this._drawPrism(ctx, c + 0.03, r + 0.03, c + 0.97, r + 0.97, 0, 0.48, {
              top: 'rgba(24, 30, 44, 0.92)',
              sideA: 'rgba(15, 20, 31, 0.95)',
              sideB: 'rgba(11, 15, 24, 0.95)',
              stroke: 'rgba(51, 65, 85, 0.28)',
            }),
          });
        } else if (val === 3) {
          const center = this._project(c + 0.5, r + 0.5, 1.3);
          if (this.mode === 'pointcloud') {
            drawables.push({
              depth: center.depth,
              draw: () => {
                for (let h = 0.2; h <= 2.5; h += 0.6) {
                  const pt = this._project(c + 0.5, r + 0.5, h);
                  ctx.fillStyle = '#f87171';
                  ctx.fillRect(pt.x - 1.5, pt.y - 1.5, 3, 3);
                }
              },
            });
          } else {
            drawables.push({
              depth: center.depth,
              draw: () => this._drawPrism(ctx, c + 0.04, r + 0.04, c + 0.96, r + 0.96, 0, 2.6, {
                top: '#dc2626',
                topStroke: '#fca5a5',
                sideA: '#991b1b',
                sideB: '#7f1d1d',
                stroke: 'rgba(248, 113, 113, 0.45)',
              }),
            });
          }
        } else if (val === 4 && this.layers.frontiers) {
          const center = this._project(c + 0.5, r + 0.5, 0.45);
          drawables.push({
            depth: center.depth,
            draw: () => this._drawPrism(ctx, c + 0.12, r + 0.12, c + 0.88, r + 0.88, 0, 0.65, {
              top: 'rgba(250, 204, 21, 0.9)',
              topStroke: '#fef08a',
              sideA: 'rgba(202, 138, 4, 0.85)',
              sideB: 'rgba(161, 98, 7, 0.85)',
              stroke: 'rgba(253, 224, 71, 0.6)',
            }),
          });
        }
      }
    }

    // 3D Trajectory segments (depth-sorted inside corridors below walls)
    if (this.connected && this.layers.trajectory && this.trajectory.length >= 2) {
      for (let i = 0; i < this.trajectory.length - 1; i++) {
        const a = this.trajectory[i];
        const b = this.trajectory[i + 1];
        const mid = this._project((a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (a.z + b.z) * 0.5);
        drawables.push({
          depth: mid.depth,
          draw: () => this._draw3DTrajectorySegment(ctx, a, b),
        });
      }
    }

    // 3D Survivor Beacons (only from live telemetry)
    if (this.connected && this.layers.labels && this.survivorNodes.length > 0) {
      for (const node of this.survivorNodes) {
        const center = this._project(node.x, node.y, 1.1);
        drawables.push({
          depth: center.depth,
          draw: () => this._draw3DSurvivorBeacon(ctx, node),
        });
      }
    }

    // 3D Drone (depth-sorted at its true indoor position when live pose is present)
    if (this.connected && this.drone) {
      const dProj = this._project(this.drone.x, this.drone.y, this.drone.z);
      drawables.push({
        depth: dProj.depth,
        draw: () => this._draw3DDrone(ctx),
      });
    }

    drawables.sort((a, b) => a.depth - b.depth);
    for (const item of drawables) item.draw();

    // Subtle 3D Axis / Compass indicator in bottom-right
    this._drawCompassGizmo(ctx);
  }

  _drawEntryExit(ctx) {
    if (this.entryPoint) {
      const ePos = this._project(this.entryPoint.x, this.entryPoint.y, 0.2);
      ctx.save();
      ctx.fillStyle = '#4ade80';
      ctx.font = '700 11px "Rajdhani", sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText('ENTRY', ePos.x, ePos.y - 10);
      ctx.restore();
    }

    if (this.exitPoint) {
      const xPos = this._project(this.exitPoint.x, this.exitPoint.y, 0.2);
      ctx.save();
      ctx.fillStyle = this.exitFound ? '#4ade80' : '#64748b';
      ctx.font = '700 11px "Rajdhani", sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(this.exitFound ? 'EXIT (FOUND)' : 'EXIT', xPos.x, xPos.y - 10);
      ctx.restore();
    }
  }

  _draw3DTrajectorySegment(ctx, a, b) {
    const fa = this._project(a.x, a.y, 0.05);
    const fb = this._project(b.x, b.y, 0.05);
    const pa = this._project(a.x, a.y, a.z);
    const pb = this._project(b.x, b.y, b.z);

    ctx.save();
    ctx.strokeStyle = 'rgba(34, 197, 94, 0.25)';
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.moveTo(fa.x, fa.y);
    ctx.lineTo(fb.x, fb.y);
    ctx.stroke();

    ctx.shadowColor = 'rgba(74, 222, 128, 0.75)';
    ctx.shadowBlur = 7;
    ctx.strokeStyle = '#4ade80';
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    ctx.moveTo(pa.x, pa.y);
    ctx.lineTo(pb.x, pb.y);
    ctx.stroke();
    ctx.restore();
  }

  _draw3DSurvivorBeacon(ctx, node) {
    const base = this._project(node.x, node.y, 0.08);
    const top = this._project(node.x, node.y, 1.95);
    const isSelected = this.selectedSurvivorId === node.id;
    const r = Math.max(8.5, top.scale * 0.48);

    ctx.save();
    // Floor beacon ring
    if (isSelected) {
      const pulse = 1 + 0.25 * Math.sin(this.animTime * 6);
      ctx.beginPath();
      ctx.ellipse(base.x, base.y, r * 1.4 * pulse, r * 1.4 * Math.max(0.35, Math.cos(this.pitch)) * pulse, 0, 0, Math.PI * 2);
      ctx.strokeStyle = '#4ade80';
      ctx.lineWidth = 2;
      ctx.stroke();
    }

    // Vertical holographic beam
    const beamGrad = ctx.createLinearGradient(base.x, base.y, top.x, top.y);
    beamGrad.addColorStop(0, 'rgba(139, 92, 246, 0.15)');
    beamGrad.addColorStop(1, 'rgba(167, 139, 250, 0.85)');
    ctx.strokeStyle = isSelected ? '#4ade80' : beamGrad;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(base.x, base.y);
    ctx.lineTo(top.x, top.y);
    ctx.stroke();

    // Floating 3D Badge
    ctx.shadowColor = 'rgba(139, 92, 246, 0.75)';
    ctx.shadowBlur = 10;
    ctx.beginPath();
    ctx.arc(top.x, top.y, r, 0, Math.PI * 2);
    ctx.fillStyle = '#5b21b6';
    ctx.fill();
    ctx.lineWidth = 1.8;
    ctx.strokeStyle = isSelected ? '#4ade80' : '#c4b5fd';
    ctx.stroke();

    ctx.shadowBlur = 0;
    ctx.fillStyle = '#ffffff';
    ctx.font = `700 ${Math.max(10, Math.round(r * 1.1))}px "JetBrains Mono", monospace`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(String(node.id), top.x, top.y + 0.5);
    ctx.restore();
  }

  _draw3DDrone(ctx) {
    const { x, y, z, headingRad } = this.drone;
    const sweep = this.armed ? Math.sin(this.animTime * 2.2) * 0.14 : 0;
    const hdg = headingRad + sweep;

    const floorPt = this._project(x, y, 0.05);
    const bodyPt = this._project(x, y, z);

    ctx.save();
    // Altitude drop line + ground shadow
    ctx.strokeStyle = 'rgba(74, 222, 128, 0.45)';
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(floorPt.x, floorPt.y);
    ctx.lineTo(bodyPt.x, bodyPt.y);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.beginPath();
    const shadowR = Math.max(5, floorPt.scale * 0.55);
    ctx.ellipse(floorPt.x, floorPt.y, shadowR, shadowR * Math.max(0.3, Math.cos(this.pitch)), 0, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(0, 0, 0, 0.45)';
    ctx.fill();

    // 3D LiDAR FOV Cone projected at flight plane
    if (this.armed) {
      const fovR = 3.8;
      const coneLeft = this._project(x + Math.cos(hdg - 0.52) * fovR, y + Math.sin(hdg - 0.52) * fovR, z * 0.65);
      const coneMid = this._project(x + Math.cos(hdg) * fovR * 1.05, y + Math.sin(hdg) * fovR * 1.05, z * 0.65);
      const coneRight = this._project(x + Math.cos(hdg + 0.52) * fovR, y + Math.sin(hdg + 0.52) * fovR, z * 0.65);

      const grad = ctx.createRadialGradient(bodyPt.x, bodyPt.y, 2, bodyPt.x, bodyPt.y, Math.hypot(coneMid.x - bodyPt.x, coneMid.y - bodyPt.y));
      grad.addColorStop(0, 'rgba(74, 222, 128, 0.48)');
      grad.addColorStop(1, 'rgba(34, 197, 94, 0.04)');

      ctx.beginPath();
      ctx.moveTo(bodyPt.x, bodyPt.y);
      ctx.lineTo(coneLeft.x, coneLeft.y);
      ctx.quadraticCurveTo(coneMid.x, coneMid.y, coneRight.x, coneRight.y);
      ctx.closePath();
      ctx.fillStyle = grad;
      ctx.fill();
      ctx.strokeStyle = 'rgba(74, 222, 128, 0.72)';
      ctx.lineWidth = 1.2;
      ctx.stroke();
    }

    // 4 Quadcopter Arms + Spinning 3D Rotor Discs in World Coordinates
    const armDist = 0.62;
    const angles = [hdg + Math.PI * 0.25, hdg + Math.PI * 0.75, hdg - Math.PI * 0.75, hdg - Math.PI * 0.25];
    const rotorPts = angles.map((a) => this._project(x + Math.cos(a) * armDist, y + Math.sin(a) * armDist, z + 0.08));

    ctx.strokeStyle = '#64748b';
    ctx.lineWidth = 2.4;
    rotorPts.forEach((rp) => {
      ctx.beginPath();
      ctx.moveTo(bodyPt.x, bodyPt.y);
      ctx.lineTo(rp.x, rp.y);
      ctx.stroke();
    });

    rotorPts.forEach((rp, idx) => {
      const rr = Math.max(3.5, rp.scale * 0.28);
      const flat = Math.max(0.32, Math.cos(this.pitch));
      ctx.beginPath();
      ctx.ellipse(rp.x, rp.y, rr, rr * flat, 0, 0, Math.PI * 2);
      ctx.fillStyle = this.armed ? 'rgba(56, 189, 248, 0.25)' : 'rgba(100, 116, 139, 0.2)';
      ctx.fill();
      ctx.strokeStyle = idx === 0 || idx === 3 ? '#4ade80' : '#f87171';
      ctx.lineWidth = 1.2;
      ctx.stroke();
    });

    // Center 3D Drone Chassis
    const nose = this._project(x + Math.cos(hdg) * 0.42, y + Math.sin(hdg) * 0.42, z + 0.06);
    const tailL = this._project(x + Math.cos(hdg + 2.4) * 0.34, y + Math.sin(hdg + 2.4) * 0.34, z + 0.06);
    const tailR = this._project(x + Math.cos(hdg - 2.4) * 0.34, y + Math.sin(hdg - 2.4) * 0.34, z + 0.06);
    this._drawPoly(ctx, [nose, tailL, tailR], '#0f172a', this.armed ? '#86efac' : '#38bdf8', 1.8);
    ctx.restore();
  }

  _drawCompassGizmo(ctx) {
    const cx = 36;
    const cy = 36;
    const len = 16;
    const cyaw = Math.cos(this.yaw);
    const syaw = Math.sin(this.yaw);
    const cp = Math.max(0.25, Math.cos(this.pitch));

    ctx.save();
    ctx.beginPath();
    ctx.arc(cx, cy, 20, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(10, 14, 22, 0.78)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(51, 65, 85, 0.7)';
    ctx.lineWidth = 1;
    ctx.stroke();

    // X (East) axis
    ctx.strokeStyle = '#f87171';
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + cyaw * len, cy + syaw * len * cp);
    ctx.stroke();

    // Y (South) axis
    ctx.strokeStyle = '#38bdf8';
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx - syaw * len, cy + cyaw * len * cp);
    ctx.stroke();

    // Z (Up) axis
    ctx.strokeStyle = '#4ade80';
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx, cy - Math.sin(this.pitch) * len);
    ctx.stroke();

    ctx.fillStyle = '#94a3b8';
    ctx.font = '700 8.5px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.fillText('3D', cx, cy + 16);
    ctx.restore();
  }
}

window.OccupancyMapRenderer = OccupancyMapRenderer;
