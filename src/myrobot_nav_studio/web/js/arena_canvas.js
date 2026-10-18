/**
 * Interactive Eurobot 2D Arena Canvas Engine.
 * Tailored for 3000 mm x 2000 mm Eurobot table.
 */

class ArenaCanvas {
    constructor(canvasId) {
        this.canvas = document.getElementById(canvasId);
        this.ctx = this.canvas.getContext("2d");

        // Arena Dimensions in Meters
        this.ARENA_WIDTH = 3.0;   // X: 0 to 3000 mm
        this.ARENA_HEIGHT = 2.0;  // Y: 0 to 2000 mm

        // View Transform (Canvas to World)
        this.scale = 1.0;
        this.offsetX = 0;
        this.offsetY = 0;
        this.minScale = 0.5;
        this.maxScale = 5.0;

        // Interactive Tool Mode: 'SELECT', 'ADD_WP', 'SET_START'
        this.toolMode = 'SELECT';

        // Robot State (in Arena Frame [m, rad])
        this.robotPose = { x: 0.25, y: 1.0, yaw: 0.0 };
        this.robotSize = { width: 0.28, length: 0.28 }; // [m]
        this.robotState = 'IDLE'; // Navigation state: 'IDLE', 'ALIGN', 'DRIVE', 'FLYBY', 'FINAL_ORIENT', 'ESTOP', 'PAUSED'

        // Callbacks for UI sync
        this.onCursorMove = null;
        this.onViewChanged = null;

        // Waypoints list (references app state)
        this.waypoints = [];
        this.selectedWpIndex = -1;

        // Path Histories
        this.drivenPath = [];   // Array of {x, y}
        this.plannedPath = [];  // Array of {x, y}

        // Mouse Drag / Interaction Tracking
        this.isPanning = false;
        this.isDraggingWp = false;
        this.isDraggingHeading = false;
        this.draggedWpIndex = -1;
        this.startPoseDrag = null; // {startX, startY, currentX, currentY}
        this.lastMousePos = { x: 0, y: 0 };
        this.cursorWorldPos = { x: 0.0, y: 0.0 };

        // Static Map Image Support
        this.mapImage = new Image();
        this.mapImageLoaded = false;
        this.mapOpacity = 1.0;
        this.showGrid = true;

        this.mapImage.onload = () => {
            this.mapImageLoaded = true;
            this.render();
        };

        // Load selected map from localStorage or default to Winter is Coming
        const savedMap = localStorage.getItem("eurobot_active_map");
        this.setMapUrl(savedMap || "assets/eurobot_winter.png");

        this._setupEvents();
        this.resize();
        this.resetView();
        this.animate();
    }

    setMapUrl(url) {
        this.mapImageLoaded = false;
        this.mapImage = new Image();
        this.mapImage.onload = () => {
            this.mapImageLoaded = true;
            this.render();
        };
        this.mapImage.src = url;
    }

    loadMapFromFile(file) {
        if (!file) return;
        const reader = new FileReader();
        reader.onload = (e) => {
            const dataUrl = e.target.result;
            this.setMapUrl(dataUrl);
            try {
                localStorage.setItem("eurobot_active_map", dataUrl);
            } catch (err) {
                console.warn("Custom map image too large for localStorage, used in-memory.");
            }
        };
        reader.readAsDataURL(file);
    }

    resize() {
        const rect = this.canvas.parentElement.getBoundingClientRect();
        this.canvas.width = rect.width;
        this.canvas.height = rect.height;
    }

    resetView() {
        // Fit 3.0m x 2.0m into canvas with 40px margin
        const margin = 50;
        const availableW = this.canvas.width - margin * 2;
        const availableH = this.canvas.height - margin * 2;

        const scaleX = availableW / this.ARENA_WIDTH;
        const scaleY = availableH / this.ARENA_HEIGHT;
        this.scale = Math.min(scaleX, scaleY);

        // Center arena
        this.offsetX = (this.canvas.width - this.ARENA_WIDTH * this.scale) / 2;
        // In standard Eurobot: (0,0) is bottom-left, Y goes up. Canvas Y goes down.
        this.offsetY = (this.canvas.height + this.ARENA_HEIGHT * this.scale) / 2;

        if (this.onViewChanged) this.onViewChanged(this.scale);
    }

    // ── Coordinate Conversions ──────────────────────────────────────────────
    worldToScreen(wx, wy) {
        // wx: 0 -> 3.0, wy: 0 -> 2.0
        // Canvas X: offsetX + wx * scale
        // Canvas Y: offsetY - wy * scale (invert Y so origin is bottom-left)
        return {
            x: this.offsetX + wx * this.scale,
            y: this.offsetY - wy * this.scale
        };
    }

    screenToWorld(sx, sy) {
        return {
            x: (sx - this.offsetX) / this.scale,
            y: (this.offsetY - sy) / this.scale
        };
    }

    // ── User Input & Event Listeners ────────────────────────────────────────
    _setupEvents() {
        window.addEventListener("resize", () => {
            this.resize();
        });

        this.canvas.addEventListener("contextmenu", (e) => e.preventDefault());

        this.canvas.addEventListener("mousedown", (e) => this._onMouseDown(e));
        this.canvas.addEventListener("mousemove", (e) => this._onMouseMove(e));
        window.addEventListener("mouseup", (e) => this._onMouseUp(e));
        this.canvas.addEventListener("wheel", (e) => this._onWheel(e), { passive: false });
    }

    _onMouseDown(e) {
        const rect = this.canvas.getBoundingClientRect();
        const sx = e.clientX - rect.left;
        const sy = e.clientY - rect.top;
        const world = this.screenToWorld(sx, sy);
        this.lastMousePos = { x: sx, y: sy };

        // Pan with Middle Mouse or Right Mouse
        if (e.button === 1 || e.button === 2) {
            this.isPanning = true;
            return;
        }

        if (e.button === 0) {
            if (this.toolMode === 'SET_START') {
                this.startPoseDrag = {
                    startX: world.x,
                    startY: world.y,
                    currentX: world.x,
                    currentY: world.y
                };
                return;
            }

            if (this.toolMode === 'ADD_WP') {
                // Add new waypoint at clicked location
                const newWp = {
                    x: Math.round(world.x * 1000) / 1000,
                    y: Math.round(world.y * 1000) / 1000,
                    yaw: 0.0,
                    stop: true,
                    v_max: 0.3,
                    wait_time: 0.0,
                    reverse: false
                };
                this.waypoints.push(newWp);
                this.selectedWpIndex = this.waypoints.length - 1;
                if (this.onWaypointChanged) this.onWaypointChanged(this.waypoints);
                return;
            }

            if (this.toolMode === 'SELECT') {
                // Check if clicked on a waypoint handle
                const clickedWpIdx = this._findWaypointAtScreen(sx, sy);
                if (clickedWpIdx !== -1) {
                    this.selectedWpIndex = clickedWpIdx;
                    this.isDraggingWp = true;
                    this.draggedWpIndex = clickedWpIdx;
                    if (this.onWaypointChanged) this.onWaypointChanged(this.waypoints);
                    return;
                }

                // Check if clicked on heading handle of selected waypoint
                if (this.selectedWpIndex >= 0 && this.selectedWpIndex < this.waypoints.length) {
                    const wp = this.waypoints[this.selectedWpIndex];
                    const wpScr = this.worldToScreen(wp.x, wp.y);
                    const headingRadius = 35; // px
                    const handleX = wpScr.x + Math.cos(-wp.yaw) * headingRadius;
                    const handleY = wpScr.y + Math.sin(-wp.yaw) * headingRadius;
                    if (Math.hypot(sx - handleX, sy - handleY) < 12) {
                        this.isDraggingHeading = true;
                        return;
                    }
                }

                this.selectedWpIndex = -1;
                if (this.onWaypointChanged) this.onWaypointChanged(this.waypoints);
            }
        }
    }

    _onMouseMove(e) {
        const rect = this.canvas.getBoundingClientRect();
        const sx = e.clientX - rect.left;
        const sy = e.clientY - rect.top;
        const world = this.screenToWorld(sx, sy);
        this.cursorWorldPos = world;

        if (this.onCursorMove) {
            this.onCursorMove(world.x, world.y);
        }

        if (this.isPanning) {
            this.offsetX += sx - this.lastMousePos.x;
            this.offsetY += sy - this.lastMousePos.y;
        } else if (this.isDraggingWp && this.draggedWpIndex >= 0) {
            const wp = this.waypoints[this.draggedWpIndex];
            // Clamp to arena bounds
            wp.x = Math.max(0.05, Math.min(this.ARENA_WIDTH - 0.05, Math.round(world.x * 1000) / 1000));
            wp.y = Math.max(0.05, Math.min(this.ARENA_HEIGHT - 0.05, Math.round(world.y * 1000) / 1000));
            if (this.onWaypointChanged) this.onWaypointChanged(this.waypoints);
        } else if (this.isDraggingHeading && this.selectedWpIndex >= 0) {
            const wp = this.waypoints[this.selectedWpIndex];
            // Compute angle from waypoint to cursor
            const angle = Math.atan2(world.y - wp.y, world.x - wp.x);
            wp.yaw = Math.round(angle * 100) / 100;
            if (this.onWaypointChanged) this.onWaypointChanged(this.waypoints);
        } else if (this.startPoseDrag) {
            this.startPoseDrag.currentX = world.x;
            this.startPoseDrag.currentY = world.y;
        }

        this.lastMousePos = { x: sx, y: sy };
    }

    _onMouseUp(e) {
        if (this.isPanning) {
            this.isPanning = false;
        }
        if (this.isDraggingWp) {
            this.isDraggingWp = false;
            this.draggedWpIndex = -1;
        }
        if (this.isDraggingHeading) {
            this.isDraggingHeading = false;
        }
        if (this.startPoseDrag) {
            const dx = this.startPoseDrag.currentX - this.startPoseDrag.startX;
            const dy = this.startPoseDrag.currentY - this.startPoseDrag.startY;
            let yaw = Math.atan2(dy, dx);
            if (Math.hypot(dx, dy) < 0.05) yaw = 0.0; // Click without drag keeps 0 rad

            if (this.onInitialPoseSet) {
                this.onInitialPoseSet(this.startPoseDrag.startX, this.startPoseDrag.startY, yaw);
            }
            this.startPoseDrag = null;
            this.toolMode = 'SELECT'; // return to select mode
        }
    }

    _onWheel(e) {
        e.preventDefault();
        const zoomFactor = e.deltaY < 0 ? 1.15 : 0.85;
        const rect = this.canvas.getBoundingClientRect();
        const mouseX = e.clientX - rect.left;
        const mouseY = e.clientY - rect.top;

        const newScale = Math.max(this.minScale, Math.min(this.maxScale * 300, this.scale * zoomFactor));

        // Zoom centered around mouse position
        this.offsetX = mouseX - (mouseX - this.offsetX) * (newScale / this.scale);
        this.offsetY = mouseY - (mouseY - this.offsetY) * (newScale / this.scale);
        this.scale = newScale;

        if (this.onViewChanged) this.onViewChanged(this.scale);
    }

    _findWaypointAtScreen(sx, sy) {
        for (let i = this.waypoints.length - 1; i >= 0; i--) {
            const wp = this.waypoints[i];
            const scr = this.worldToScreen(wp.x, wp.y);
            const dist = Math.hypot(sx - scr.x, sy - scr.y);
            if (dist < 18) return i;
        }
        return -1;
    }

    // ── Rendering Engine ────────────────────────────────────────────────────
    animate() {
        this.render();
        requestAnimationFrame(() => this.animate());
    }

    render() {
        const ctx = this.ctx;
        ctx.clearRect(0, 0, this.canvas.width, this.canvas.height);

        // 1. Draw Background
        ctx.fillStyle = "#0c1017";
        ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);

        // 2. Draw Eurobot Arena Table Surface & Static Field Map
        const origin = this.worldToScreen(0, 0);
        const topCorner = this.worldToScreen(this.ARENA_WIDTH, this.ARENA_HEIGHT);
        const arenaW = this.ARENA_WIDTH * this.scale;
        const arenaH = this.ARENA_HEIGHT * this.scale;

        // Base table surface background
        ctx.fillStyle = "#131b26";
        ctx.fillRect(origin.x, topCorner.y, arenaW, arenaH);

        // Draw Static Field Map Image (SVG / PNG / JPG)
        if (this.mapImageLoaded && this.mapImage.complete) {
            ctx.save();
            ctx.globalAlpha = this.mapOpacity;
            ctx.drawImage(this.mapImage, origin.x, topCorner.y, arenaW, arenaH);
            ctx.restore();
        }

        // 3. Grid Lines (Every 100mm and 500mm)
        if (this.showGrid) {
            this._drawGrid(ctx);
        } else {
            ctx.strokeStyle = "#00e5ff";
            ctx.lineWidth = 2.5;
            ctx.strokeRect(origin.x, topCorner.y, arenaW, arenaH);
        }

        // 4. Starting Zones (Vector fallback if image is disabled)
        if (!this.mapImageLoaded) {
            this._drawStartingZones(ctx);
        }

        // 5. Driven Trajectory Trail (Breadcrumbs)
        this._drawDrivenTrail(ctx);

        // 6. Planned Path & Waypoints
        this._drawPlannedPath(ctx);
        this._drawWaypoints(ctx);

        // 7. Robot Model & Footprint
        this._drawRobot(ctx);

        // 8. Interactive Start Pose Drag Preview
        if (this.startPoseDrag) {
            this._drawStartPoseDrag(ctx);
        }

        // 9. Coordinate Ruler / Origin Indicator
        this._drawOriginMarker(ctx);
    }

    _drawGrid(ctx) {
        const step = 0.5; // Major grid every 500 mm
        ctx.strokeStyle = "rgba(255, 255, 255, 0.05)";
        ctx.lineWidth = 1;

        // Minor grid (100 mm)
        ctx.beginPath();
        for (let x = 0; x <= this.ARENA_WIDTH + 0.001; x += 0.1) {
            const p1 = this.worldToScreen(x, 0);
            const p2 = this.worldToScreen(x, this.ARENA_HEIGHT);
            ctx.moveTo(p1.x, p1.y);
            ctx.lineTo(p2.x, p2.y);
        }
        for (let y = 0; y <= this.ARENA_HEIGHT + 0.001; y += 0.1) {
            const p1 = this.worldToScreen(0, y);
            const p2 = this.worldToScreen(this.ARENA_WIDTH, y);
            ctx.moveTo(p1.x, p1.y);
            ctx.lineTo(p2.x, p2.y);
        }
        ctx.stroke();

        // Major grid (500 mm) with labels
        ctx.strokeStyle = "rgba(0, 200, 255, 0.12)";
        ctx.lineWidth = 1.5;
        ctx.fillStyle = "rgba(255, 255, 255, 0.3)";
        ctx.font = "10px Inter, monospace";

        for (let x = 0; x <= this.ARENA_WIDTH + 0.001; x += step) {
            const p1 = this.worldToScreen(x, 0);
            const p2 = this.worldToScreen(x, this.ARENA_HEIGHT);
            ctx.beginPath();
            ctx.moveTo(p1.x, p1.y);
            ctx.lineTo(p2.x, p2.y);
            ctx.stroke();
            ctx.fillText(`${Math.round(x * 1000)}`, p1.x - 12, p1.y + 16);
        }

        for (let y = 0; y <= this.ARENA_HEIGHT + 0.001; y += step) {
            const p1 = this.worldToScreen(0, y);
            const p2 = this.worldToScreen(this.ARENA_WIDTH, y);
            ctx.beginPath();
            ctx.moveTo(p1.x, p1.y);
            ctx.lineTo(p2.x, p2.y);
            ctx.stroke();
            ctx.fillText(`${Math.round(y * 1000)}`, p1.x - 30, p1.y + 3);
        }

        // Arena outer border
        const o = this.worldToScreen(0, 0);
        const tc = this.worldToScreen(this.ARENA_WIDTH, this.ARENA_HEIGHT);
        ctx.strokeStyle = "#00e5ff";
        ctx.lineWidth = 2.5;
        ctx.strokeRect(o.x, tc.y, this.ARENA_WIDTH * this.scale, this.ARENA_HEIGHT * this.scale);
    }

    _drawStartingZones(ctx) {
        // Blue Zone (Left: 0 to 450 mm, Y: 0 to 450 mm)
        const b0 = this.worldToScreen(0, 0);
        const b1 = this.worldToScreen(0.45, 0.45);
        ctx.fillStyle = "rgba(0, 100, 255, 0.18)";
        ctx.fillRect(b0.x, b1.y, 0.45 * this.scale, 0.45 * this.scale);
        ctx.strokeStyle = "rgba(0, 150, 255, 0.6)";
        ctx.lineWidth = 1.5;
        ctx.strokeRect(b0.x, b1.y, 0.45 * this.scale, 0.45 * this.scale);
        ctx.fillStyle = "#3b82f6";
        ctx.font = "bold 11px Inter, sans-serif";
        ctx.fillText("BLUE START", b0.x + 8, b1.y + 20);

        // Green/Yellow Zone (Right: 2550 to 3000 mm, Y: 0 to 450 mm)
        const g0 = this.worldToScreen(2.55, 0);
        const g1 = this.worldToScreen(3.0, 0.45);
        ctx.fillStyle = "rgba(16, 185, 129, 0.18)";
        ctx.fillRect(g0.x, g1.y, 0.45 * this.scale, 0.45 * this.scale);
        ctx.strokeStyle = "rgba(16, 185, 129, 0.6)";
        ctx.lineWidth = 1.5;
        ctx.strokeRect(g0.x, g1.y, 0.45 * this.scale, 0.45 * this.scale);
        ctx.fillStyle = "#10b981";
        ctx.fillText("GREEN START", g0.x + 8, g1.y + 20);
    }

    // ── Helper Drawing Utilities ───────────────────────────────────────────
    _roundRect(ctx, x, y, width, height, radius, fill = true, stroke = false) {
        const r = Math.min(radius, Math.abs(width) / 2, Math.abs(height) / 2);
        ctx.beginPath();
        ctx.moveTo(x + r, y);
        ctx.arcTo(x + width, y, x + width, y + height, r);
        ctx.arcTo(x + width, y + height, x, y + height, r);
        ctx.arcTo(x, y + height, x, y, r);
        ctx.arcTo(x, y, x + width, y, r);
        ctx.closePath();
        if (fill) ctx.fill();
        if (stroke) ctx.stroke();
    }

    _drawDrivenTrail(ctx) {
        if (!this.drivenPath || this.drivenPath.length < 2) return;

        ctx.save();
        // Glowing Multi-Segment Breadcrumb Trail
        const n = this.drivenPath.length;
        const step = Math.max(1, Math.floor(n / 100)); // Sample if path is very long

        // Draw segmented line with fading opacity
        for (let i = step; i < n; i += step) {
            const pPrev = this.worldToScreen(this.drivenPath[i - step].x, this.drivenPath[i - step].y);
            const pCurr = this.worldToScreen(this.drivenPath[i].x, this.drivenPath[i].y);
            const progress = i / n; // 0 (oldest) to 1.0 (newest)
            const alpha = 0.15 + 0.85 * progress;

            ctx.strokeStyle = `rgba(245, 158, 11, ${alpha})`;
            ctx.lineWidth = 1.8 + progress * 0.8;
            ctx.beginPath();
            ctx.moveTo(pPrev.x, pPrev.y);
            ctx.lineTo(pCurr.x, pCurr.y);
            ctx.stroke();
        }

        // Render illuminated breadcrumb nodes
        for (let i = 0; i < n; i += Math.max(4, step * 4)) {
            const p = this.worldToScreen(this.drivenPath[i].x, this.drivenPath[i].y);
            const progress = i / n;
            ctx.fillStyle = `rgba(251, 191, 36, ${0.3 + 0.7 * progress})`;
            ctx.beginPath();
            ctx.arc(p.x, p.y, 2.0, 0, Math.PI * 2);
            ctx.fill();
        }

        // Live Cross-Track Error Connector (if waypoints exist)
        if (this.waypoints.length > 0) {
            const rScreen = this.worldToScreen(this.robotPose.x, this.robotPose.y);
            // Connect to nearest waypoint or line segment
            let minDist = Infinity;
            let nearestScreen = null;

            for (let i = 0; i < this.waypoints.length; i++) {
                const wpScreen = this.worldToScreen(this.waypoints[i].x, this.waypoints[i].y);
                const d = Math.hypot(rScreen.x - wpScreen.x, rScreen.y - wpScreen.y);
                if (d < minDist) {
                    minDist = d;
                    nearestScreen = wpScreen;
                }
            }

            if (nearestScreen && minDist > 10 && minDist < 250) {
                ctx.setLineDash([3, 3]);
                ctx.strokeStyle = "rgba(244, 63, 94, 0.4)";
                ctx.lineWidth = 1;
                ctx.beginPath();
                ctx.moveTo(rScreen.x, rScreen.y);
                ctx.lineTo(nearestScreen.x, nearestScreen.y);
                ctx.stroke();
                ctx.setLineDash([]);
            }
        }
        ctx.restore();
    }

    _drawPlannedPath(ctx) {
        if (this.waypoints.length === 0) return;

        const now = performance.now();
        const rPos = this.worldToScreen(this.robotPose.x, this.robotPose.y);

        // Build list of path nodes starting from robot pose
        const pathNodes = [rPos];
        for (let i = 0; i < this.waypoints.length; i++) {
            pathNodes.push(this.worldToScreen(this.waypoints[i].x, this.waypoints[i].y));
        }

        ctx.save();

        // 1. Outer Neon Aura Glow Pass
        ctx.shadowColor = "rgba(0, 240, 255, 0.8)";
        ctx.shadowBlur = 12;
        ctx.strokeStyle = "rgba(0, 240, 255, 0.35)";
        ctx.lineWidth = 5;
        ctx.beginPath();
        ctx.moveTo(pathNodes[0].x, pathNodes[0].y);
        for (let i = 1; i < pathNodes.length; i++) {
            ctx.lineTo(pathNodes[i].x, pathNodes[i].y);
        }
        ctx.stroke();

        // 2. Core Crisp Trajectory Line
        ctx.shadowBlur = 0;
        ctx.setLineDash([8, 4]);
        ctx.strokeStyle = "#00f0ff";
        ctx.lineWidth = 2.2;
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.restore();

        // 3. Animated Directional Flow Chevrons along each segment
        ctx.save();
        const chevronSpacing = 45;
        const animOffset = (now * 0.04) % chevronSpacing;

        for (let i = 0; i < pathNodes.length - 1; i++) {
            const p1 = pathNodes[i];
            const p2 = pathNodes[i + 1];
            const dx = p2.x - p1.x;
            const dy = p2.y - p1.y;
            const segLen = Math.hypot(dx, dy);
            if (segLen < 15) continue;

            const angle = Math.atan2(dy, dx);
            const cosA = Math.cos(angle);
            const sinA = Math.sin(angle);

            ctx.strokeStyle = "rgba(0, 240, 255, 0.75)";
            ctx.lineWidth = 1.8;

            for (let s = animOffset; s < segLen - 12; s += chevronSpacing) {
                if (s < 12) continue; // Don't draw on top of start node
                const cx = p1.x + cosA * s;
                const cy = p1.y + sinA * s;

                // Draw chevron arrow '>'
                const armLen = 5;
                const spreadAngle = 2.4;
                ctx.beginPath();
                ctx.moveTo(cx + Math.cos(angle + spreadAngle) * armLen, cy + Math.sin(angle + spreadAngle) * armLen);
                ctx.lineTo(cx, cy);
                ctx.lineTo(cx + Math.cos(angle - spreadAngle) * armLen, cy + Math.sin(angle - spreadAngle) * armLen);
                ctx.stroke();
            }

            // 4. Segment Metric Distance Pill Badge at Midpoint
            const nextWp = this.waypoints[i]; // for i=0, nextWp is WP0
            if (segLen > 40 && nextWp) {
                const mx = (p1.x + p2.x) / 2;
                const my = (p1.y + p2.y) / 2;
                const segDistM = segLen / this.scale;
                const distMm = Math.round(segDistM * 1000);

                const isReverse = nextWp.reverse === true;
                const badgeText = isReverse ? `◀ REV ${distMm} mm` : `${distMm} mm`;
                const badgeColor = isReverse ? "#f59e0b" : "#38bdf8";

                ctx.font = "bold 9px 'JetBrains Mono', monospace";
                const bMetrics = ctx.measureText(badgeText);
                const bW = bMetrics.width + 10;
                const bH = 15;

                ctx.fillStyle = "rgba(10, 16, 26, 0.88)";
                ctx.strokeStyle = badgeColor;
                ctx.lineWidth = 1;
                this._roundRect(ctx, mx - bW / 2, my - bH / 2, bW, bH, 4, true, true);

                ctx.fillStyle = badgeColor;
                ctx.textAlign = "center";
                ctx.textBaseline = "middle";
                ctx.fillText(badgeText, mx, my);
            }
        }
        ctx.restore();
    }

    _drawWaypoints(ctx) {
        const now = performance.now();
        const pulse = 0.5 + 0.5 * Math.sin(now * 0.005);

        for (let i = 0; i < this.waypoints.length; i++) {
            const wp = this.waypoints[i];
            const p = this.worldToScreen(wp.x, wp.y);
            const isSelected = i === this.selectedWpIndex;
            const isStop = wp.stop !== false;

            const themeColor = isStop ? "#00f0ff" : "#c084fc"; // Cyan for Stop, Violet for Flyby
            const themeRgb = isStop ? "0, 240, 255" : "192, 132, 252";

            ctx.save();

            // 1. Tolerance Acceptance Zone Circles
            if (isStop) {
                // Precision Stop Acceptance Tolerance Circle (pos_tol = 0.02m)
                const tolR = Math.max(8, 0.02 * this.scale);
                ctx.strokeStyle = "rgba(0, 240, 255, 0.35)";
                ctx.lineWidth = 1;
                ctx.setLineDash([3, 3]);
                ctx.beginPath();
                ctx.arc(p.x, p.y, tolR, 0, Math.PI * 2);
                ctx.stroke();
                ctx.fillStyle = "rgba(0, 240, 255, 0.05)";
                ctx.fill();
                ctx.setLineDash([]);
            } else {
                // Fly-By Corner-Cutting Radius (flyby_radius = 0.08m)
                const flybyR = Math.max(14, 0.08 * this.scale);
                ctx.strokeStyle = `rgba(168, 85, 247, ${0.4 + pulse * 0.25})`;
                ctx.lineWidth = 1.4;
                ctx.setLineDash([4, 4]);
                ctx.beginPath();
                ctx.arc(p.x, p.y, flybyR, 0, Math.PI * 2);
                ctx.stroke();
                ctx.fillStyle = "rgba(168, 85, 247, 0.10)";
                ctx.fill();
                ctx.setLineDash([]);
            }

            // 2. Selected State Holographic Reticle & Brackets
            if (isSelected) {
                const selR = 24 + pulse * 3;
                ctx.strokeStyle = themeColor;
                ctx.shadowColor = themeColor;
                ctx.shadowBlur = 14;
                ctx.lineWidth = 1.5;

                // Sci-fi corner brackets
                const bSize = 8;
                const bracketDist = selR + 2;

                // Top-Left
                ctx.beginPath();
                ctx.moveTo(p.x - bracketDist, p.y - bracketDist + bSize);
                ctx.lineTo(p.x - bracketDist, p.y - bracketDist);
                ctx.lineTo(p.x - bracketDist + bSize, p.y - bracketDist);
                ctx.stroke();

                // Top-Right
                ctx.beginPath();
                ctx.moveTo(p.x + bracketDist - bSize, p.y - bracketDist);
                ctx.lineTo(p.x + bracketDist, p.y - bracketDist);
                ctx.lineTo(p.x + bracketDist, p.y - bracketDist + bSize);
                ctx.stroke();

                // Bottom-Left
                ctx.beginPath();
                ctx.moveTo(p.x - bracketDist, p.y + bracketDist - bSize);
                ctx.lineTo(p.x - bracketDist, p.y + bracketDist);
                ctx.lineTo(p.x - bracketDist + bSize, p.y + bracketDist);
                ctx.stroke();

                // Bottom-Right
                ctx.beginPath();
                ctx.moveTo(p.x + bracketDist - bSize, p.y + bracketDist);
                ctx.lineTo(p.x + bracketDist, p.y + bracketDist);
                ctx.lineTo(p.x + bracketDist, p.y + bracketDist - bSize);
                ctx.stroke();

                // Pulsing outer halo
                ctx.beginPath();
                ctx.arc(p.x, p.y, selR, 0, Math.PI * 2);
                ctx.strokeStyle = `rgba(${themeRgb}, 0.3)`;
                ctx.stroke();
            }

            // 3. Concentric Waypoint Node Reticle
            ctx.shadowBlur = 0;
            // Outer Ring with Tick Notches
            ctx.strokeStyle = themeColor;
            ctx.lineWidth = 1.8;
            ctx.beginPath();
            ctx.arc(p.x, p.y, 17, 0, Math.PI * 2);
            ctx.stroke();

            // 4 Tick marks at 0, 90, 180, 270
            const tickR1 = 17;
            const tickR2 = 21;
            ctx.lineWidth = 1.2;
            for (let a = 0; a < Math.PI * 2; a += Math.PI / 2) {
                ctx.beginPath();
                ctx.moveTo(p.x + Math.cos(a) * tickR1, p.y + Math.sin(a) * tickR1);
                ctx.lineTo(p.x + Math.cos(a) * tickR2, p.y + Math.sin(a) * tickR2);
                ctx.stroke();
            }

            // Solid Gradient Center Core Badge
            const coreGrad = ctx.createRadialGradient(p.x, p.y, 2, p.x, p.y, 13);
            if (isStop) {
                coreGrad.addColorStop(0, "#00f0ff");
                coreGrad.addColorStop(1, "#0369a1");
            } else {
                coreGrad.addColorStop(0, "#d8b4fe");
                coreGrad.addColorStop(1, "#6b21a8");
            }
            ctx.fillStyle = coreGrad;
            ctx.beginPath();
            ctx.arc(p.x, p.y, 13, 0, Math.PI * 2);
            ctx.fill();

            // Waypoint Number Text
            ctx.fillStyle = "#ffffff";
            ctx.font = "bold 11px 'JetBrains Mono', monospace";
            ctx.textAlign = "center";
            ctx.textBaseline = "middle";
            ctx.fillText(`${i + 1}`, p.x, p.y);

            // 4. Directional Heading Needle & Gizmo Dial Handle
            if (wp.yaw !== null && wp.yaw !== undefined) {
                const headingLen = 34;
                const hx = p.x + Math.cos(-wp.yaw) * headingLen;
                const hy = p.y + Math.sin(-wp.yaw) * headingLen;

                // Needle Line
                ctx.strokeStyle = themeColor;
                ctx.lineWidth = 2.2;
                ctx.beginPath();
                ctx.moveTo(p.x + Math.cos(-wp.yaw) * 17, p.y + Math.sin(-wp.yaw) * 17);
                ctx.lineTo(hx, hy);
                ctx.stroke();

                // Interactive Dial Knob at Tip
                const knobR = isSelected ? 6.5 : 4.5;
                ctx.fillStyle = "#ffffff";
                ctx.strokeStyle = themeColor;
                ctx.lineWidth = 2;
                ctx.beginPath();
                ctx.arc(hx, hy, knobR, 0, Math.PI * 2);
                ctx.fill();
                ctx.stroke();

                if (isSelected) {
                    // Small angle readout near handle
                    ctx.font = "bold 9px 'JetBrains Mono', monospace";
                    ctx.fillStyle = "#cbd5e1";
                    const deg = Math.round((wp.yaw * 180) / Math.PI);
                    ctx.fillText(`${deg}°`, hx + Math.cos(-wp.yaw) * 12, hy + Math.sin(-wp.yaw) * 12);
                }
            }

            // 5. Waypoint Coordinate & Mode Label Pill
            const infoY = p.y + 26;
            const modeText = isStop ? "STOP" : "FLYBY";
            const infoText = `${modeText} (${Math.round(wp.x * 1000)}, ${Math.round(wp.y * 1000)})`;

            ctx.font = "bold 9px 'JetBrains Mono', monospace";
            const infoMetrics = ctx.measureText(infoText);
            const infoW = infoMetrics.width + 8;
            const infoH = 14;

            ctx.fillStyle = "rgba(9, 14, 22, 0.85)";
            ctx.strokeStyle = `rgba(${themeRgb}, 0.4)`;
            ctx.lineWidth = 1;
            this._roundRect(ctx, p.x - infoW / 2, infoY - infoH / 2, infoW, infoH, 3, true, true);

            ctx.fillStyle = themeColor;
            ctx.textAlign = "center";
            ctx.textBaseline = "middle";
            ctx.fillText(infoText, p.x, infoY);

            ctx.restore();
        }
    }

    _drawRobot(ctx) {
        const p = this.worldToScreen(this.robotPose.x, this.robotPose.y);
        const w = this.robotSize.width * this.scale;
        const l = this.robotSize.length * this.scale;
        const now = performance.now();
        const pulse = 0.5 + 0.5 * Math.sin(now * 0.005);

        // Determine Theme Color based on robot navigation state
        let themeColor = "#10b981"; // Emerald IDLE
        let themeRgb = "16, 185, 129";
        let stateText = (this.robotState || "IDLE").toUpperCase();
        if (stateText === "ALIGN" || stateText === "FINAL_ORIENT") {
            themeColor = "#f59e0b"; // Amber ALIGN
            themeRgb = "245, 158, 11";
        } else if (stateText === "DRIVE") {
            themeColor = "#00f0ff"; // Cyan DRIVE
            themeRgb = "0, 240, 255";
        } else if (stateText === "FLYBY") {
            themeColor = "#c084fc"; // Purple FLYBY
            themeRgb = "192, 132, 252";
        } else if (stateText === "ESTOP" || stateText === "PAUSED") {
            themeColor = "#f43f5e"; // Rose ALERT
            themeRgb = "244, 63, 94";
        }

        ctx.save();

        // 1. Animated Underglow / Ground Aura (World space beneath robot)
        const glowRadius = Math.max(22, (Math.max(w, l) / 2) * (1.25 + pulse * 0.25));
        const underGlow = ctx.createRadialGradient(p.x, p.y, 5, p.x, p.y, glowRadius);
        underGlow.addColorStop(0, `rgba(${themeRgb}, ${0.45 + pulse * 0.2})`);
        underGlow.addColorStop(0.5, `rgba(${themeRgb}, ${0.15 + pulse * 0.1})`);
        underGlow.addColorStop(1, `rgba(${themeRgb}, 0)`);
        ctx.fillStyle = underGlow;
        ctx.beginPath();
        ctx.arc(p.x, p.y, glowRadius, 0, Math.PI * 2);
        ctx.fill();

        // 2. Transform into Robot Coordinate Frame
        ctx.translate(p.x, p.y);
        ctx.rotate(-this.robotPose.yaw); // Invert yaw for screen coords

        // 3. Forward Vision / ArUco Camera FOV Cone (Front-Facing Sensor)
        // 60-degree FOV, ~0.55m range (550 mm)
        const fovRange = 0.55 * this.scale;
        const fovAngleHalf = (30 * Math.PI) / 180;
        const camX = l / 2;
        const camY = 0;

        ctx.save();
        ctx.beginPath();
        ctx.moveTo(camX, camY);
        ctx.arc(camX, camY, fovRange, -fovAngleHalf, fovAngleHalf);
        ctx.closePath();

        const fovGrad = ctx.createRadialGradient(camX, camY, 10, camX, camY, fovRange);
        fovGrad.addColorStop(0, "rgba(0, 240, 255, 0.22)");
        fovGrad.addColorStop(0.7, "rgba(0, 240, 255, 0.05)");
        fovGrad.addColorStop(1, "rgba(0, 240, 255, 0.0)");
        ctx.fillStyle = fovGrad;
        ctx.fill();

        // FOV Outer Arc & Center Optical Axis
        ctx.strokeStyle = "rgba(0, 240, 255, 0.4)";
        ctx.lineWidth = 1;
        ctx.setLineDash([4, 4]);
        ctx.beginPath();
        ctx.arc(camX, camY, fovRange, -fovAngleHalf, fovAngleHalf);
        ctx.stroke();

        // Range rings at 250mm and 400mm
        ctx.strokeStyle = "rgba(0, 240, 255, 0.2)";
        ctx.beginPath();
        ctx.arc(camX, camY, 0.25 * this.scale, -fovAngleHalf, fovAngleHalf);
        ctx.arc(camX, camY, 0.40 * this.scale, -fovAngleHalf, fovAngleHalf);
        ctx.stroke();

        // Center optical axis laser
        ctx.strokeStyle = "rgba(0, 240, 255, 0.7)";
        ctx.lineWidth = 1.2;
        ctx.setLineDash([6, 3]);
        ctx.beginPath();
        ctx.moveTo(camX, camY);
        ctx.lineTo(camX + fovRange, camY);
        ctx.stroke();
        ctx.restore();

        // 4. Differential Drive Wheels (Positioned on Left & Right Sides)
        const wheelW = Math.max(6, 12 * (this.scale / 300));
        const wheelL = l * 0.42;
        const wheelYOff = w / 2;

        const drawWheel = (yCenter) => {
            ctx.save();
            // Wheel body (Tire)
            ctx.fillStyle = "#0f172a";
            ctx.strokeStyle = "#475569";
            ctx.lineWidth = 1.2;
            const wx = -wheelL / 2;
            const wy = yCenter > 0 ? yCenter - wheelW * 0.3 : yCenter - wheelW * 0.7;
            this._roundRect(ctx, wx, wy, wheelL, wheelW, 3, true, true);

            // Rubber treads
            ctx.strokeStyle = "#64748b";
            ctx.lineWidth = 1;
            const treadCount = 5;
            for (let i = 1; i < treadCount; i++) {
                const tx = wx + (wheelL / treadCount) * i;
                ctx.beginPath();
                ctx.moveTo(tx, wy);
                ctx.lineTo(tx, wy + wheelW);
                ctx.stroke();
            }

            // Anodized center hub
            ctx.fillStyle = themeColor;
            ctx.beginPath();
            ctx.arc(0, wy + wheelW / 2, Math.max(2, wheelW * 0.22), 0, Math.PI * 2);
            ctx.fill();
            ctx.restore();
        };

        drawWheel(-wheelYOff); // Left wheel
        drawWheel(wheelYOff);  // Right wheel

        // 5. Front & Rear Omni / Ball Casters
        const drawCaster = (cx, cy) => {
            ctx.save();
            ctx.fillStyle = "#1e293b";
            ctx.strokeStyle = "#334155";
            ctx.lineWidth = 1;
            ctx.beginPath();
            ctx.arc(cx, cy, Math.max(4, 7 * (this.scale / 300)), 0, Math.PI * 2);
            ctx.fill();
            ctx.stroke();

            // Metallic steel ball highlight
            ctx.fillStyle = "#cbd5e1";
            ctx.beginPath();
            ctx.arc(cx - 1, cy - 1, Math.max(2, 3.5 * (this.scale / 300)), 0, Math.PI * 2);
            ctx.fill();
            ctx.restore();
        };

        drawCaster(l * 0.38, 0);  // Front ball caster
        drawCaster(-l * 0.38, 0); // Rear ball caster

        // 6. Main Chassis Body (Sleek Matte Aerospace Deck with Chamfers)
        ctx.save();
        ctx.shadowColor = `rgba(${themeRgb}, 0.5)`;
        ctx.shadowBlur = 12;

        const bodyGrad = ctx.createLinearGradient(-l / 2, -w / 2, l / 2, w / 2);
        bodyGrad.addColorStop(0, "#0d1522");
        bodyGrad.addColorStop(0.5, "#142033");
        bodyGrad.addColorStop(1, "#0a0f19");

        ctx.fillStyle = bodyGrad;
        ctx.strokeStyle = themeColor;
        ctx.lineWidth = 2.2;
        this._roundRect(ctx, -l / 2, -w / 2, l, w, Math.max(6, 12 * (this.scale / 300)), true, true);
        ctx.restore();

        // 7. Chassis Surface Details (Panel Lines, Mounting Stand-offs)
        ctx.strokeStyle = "rgba(255, 255, 255, 0.08)";
        ctx.lineWidth = 1;
        const inset = Math.max(4, 7 * (this.scale / 300));
        this._roundRect(ctx, -l / 2 + inset, -w / 2 + inset, l - inset * 2, w - inset * 2, 8, false, true);

        // Brass corner standoffs
        const cornerOffX = l / 2 - inset - 3;
        const cornerOffY = w / 2 - inset - 3;
        const drawStandoff = (sx, sy) => {
            ctx.fillStyle = "#f59e0b";
            ctx.beginPath();
            ctx.arc(sx, sy, 2.5, 0, Math.PI * 2);
            ctx.fill();
            ctx.fillStyle = "#0c1017";
            ctx.beginPath();
            ctx.arc(sx, sy, 1.0, 0, Math.PI * 2);
            ctx.fill();
        };
        drawStandoff(-cornerOffX, -cornerOffY);
        drawStandoff(cornerOffX, -cornerOffY);
        drawStandoff(-cornerOffX, cornerOffY);
        drawStandoff(cornerOffX, cornerOffY);

        // 8. Forward Direction Nose Chevron
        ctx.fillStyle = themeColor;
        ctx.beginPath();
        const frontX = l / 2 - 2;
        ctx.moveTo(frontX, 0);
        ctx.lineTo(frontX - 14, -w * 0.22);
        ctx.lineTo(frontX - 9, 0);
        ctx.lineTo(frontX - 14, w * 0.22);
        ctx.closePath();
        ctx.fill();

        // 9. Central Electronics / Turret / Rotating LIDAR Unit
        const turretRadius = Math.max(10, l * 0.22);
        ctx.fillStyle = "#0b121e";
        ctx.strokeStyle = "#2e405b";
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(0, 0, turretRadius, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        // Rotating radar / sensor beam sweep
        const sweepAngle = (now * 0.003) % (Math.PI * 2);
        const sweepGrad = ctx.createRadialGradient(0, 0, 2, 0, 0, turretRadius);
        sweepGrad.addColorStop(0, `rgba(${themeRgb}, 0.6)`);
        sweepGrad.addColorStop(1, `rgba(${themeRgb}, 0.0)`);

        ctx.save();
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.arc(0, 0, turretRadius, sweepAngle - 0.7, sweepAngle);
        ctx.closePath();
        ctx.fillStyle = sweepGrad;
        ctx.fill();
        ctx.restore();

        // Center Status Beacon Dome
        ctx.fillStyle = themeColor;
        ctx.shadowColor = themeColor;
        ctx.shadowBlur = 8;
        ctx.beginPath();
        ctx.arc(0, 0, Math.max(3, 4.5 * (this.scale / 300)), 0, Math.PI * 2);
        ctx.fill();

        // 10. Kinematic Center Crosshair Reticle (Differential Axle Center)
        ctx.strokeStyle = "rgba(255, 255, 255, 0.7)";
        ctx.lineWidth = 1;
        ctx.setLineDash([]);
        const retLen = 8;
        ctx.beginPath();
        ctx.moveTo(-retLen, 0); ctx.lineTo(retLen, 0);
        ctx.moveTo(0, -retLen); ctx.lineTo(0, retLen);
        ctx.stroke();

        // 11. Forward Extended Laser Pointer
        const laserLen = Math.max(25, l * 0.6);
        const laserGrad = ctx.createLinearGradient(l / 2, 0, l / 2 + laserLen, 0);
        laserGrad.addColorStop(0, themeColor);
        laserGrad.addColorStop(1, "rgba(0, 240, 255, 0)");

        ctx.strokeStyle = laserGrad;
        ctx.lineWidth = 2.0;
        ctx.beginPath();
        ctx.moveTo(l / 2, 0);
        ctx.lineTo(l / 2 + laserLen, 0);
        ctx.stroke();

        // Tip targeting cross
        ctx.fillStyle = themeColor;
        ctx.beginPath();
        ctx.arc(l / 2 + laserLen, 0, 3, 0, Math.PI * 2);
        ctx.fill();

        // Camera lens housing at front
        ctx.fillStyle = "#0284c7";
        ctx.strokeStyle = "#38bdf8";
        ctx.lineWidth = 1.5;
        this._roundRect(ctx, l / 2 - 4, -8, 8, 16, 2, true, true);
        ctx.fillStyle = "#00f0ff";
        ctx.beginPath();
        ctx.arc(l / 2 + 1, 0, 2.5, 0, Math.PI * 2);
        ctx.fill();

        ctx.restore();

        // 12. Monospace HUD Tag Below Robot (World Orientation)
        ctx.save();
        ctx.font = "bold 10px 'JetBrains Mono', monospace";
        ctx.textAlign = "center";
        const tagY = p.y + (w / 2) + 20;

        // Background pill
        const tagText = `${stateText} | ${Math.round(this.robotPose.x * 1000)}, ${Math.round(this.robotPose.y * 1000)} mm | ${(this.robotPose.yaw * 180 / Math.PI).toFixed(0)}°`;
        const metrics = ctx.measureText(tagText);
        const padX = 8;
        ctx.fillStyle = "rgba(7, 10, 15, 0.85)";
        ctx.strokeStyle = `rgba(${themeRgb}, 0.5)`;
        ctx.lineWidth = 1;
        this._roundRect(ctx, p.x - metrics.width / 2 - padX, tagY - 10, metrics.width + padX * 2, 16, 4, true, true);

        ctx.fillStyle = themeColor;
        ctx.fillText(tagText, p.x, tagY + 2);
        ctx.restore();
    }

    _drawStartPoseDrag(ctx) {
        const p1 = this.worldToScreen(this.startPoseDrag.startX, this.startPoseDrag.startY);
        const p2 = this.worldToScreen(this.startPoseDrag.currentX, this.startPoseDrag.currentY);

        ctx.strokeStyle = "#e11d48"; // Rose arrow
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.moveTo(p1.x, p1.y);
        ctx.lineTo(p2.x, p2.y);
        ctx.stroke();

        ctx.beginPath();
        ctx.arc(p1.x, p1.y, 6, 0, Math.PI * 2);
        ctx.fillStyle = "#e11d48";
        ctx.fill();
    }

    _drawOriginMarker(ctx) {
        const o = this.worldToScreen(0, 0);
        ctx.strokeStyle = "#ef4444"; // X-axis (Red)
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.moveTo(o.x, o.y);
        ctx.lineTo(o.x + 35, o.y);
        ctx.stroke();

        ctx.strokeStyle = "#10b981"; // Y-axis (Green)
        ctx.beginPath();
        ctx.moveTo(o.x, o.y);
        ctx.lineTo(o.x, o.y - 35);
        ctx.stroke();

        ctx.fillStyle = "#ffffff";
        ctx.font = "bold 9px monospace";
        ctx.fillText("X", o.x + 40, o.y + 3);
        ctx.fillText("Y", o.x - 3, o.y - 40);
    }
}

window.ArenaCanvas = ArenaCanvas;
