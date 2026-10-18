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
        this.onWaypointChanged = null;
        this.onInitialPoseSet = null;
        this.onToolModeChange = null;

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
        const savedOpacity = localStorage.getItem("eurobot_map_opacity");
        this.mapOpacity = savedOpacity !== null ? parseFloat(savedOpacity) : 0.50; // Lower opacity for better path & robot visibility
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

    setToolMode(mode) {
        this.toolMode = mode;
        if (this.canvas) {
            if (mode === 'SET_START' || mode === 'ADD_WP') {
                this.canvas.style.cursor = 'crosshair';
            } else {
                this.canvas.style.cursor = 'default';
            }
        }
        if (this.onToolModeChange) {
            this.onToolModeChange(mode);
        }
    }

    setRobotPose(x, y, yaw) {
        this.robotPose = {
            x: Math.max(0.05, Math.min(this.ARENA_WIDTH - 0.05, x)),
            y: Math.max(0.05, Math.min(this.ARENA_HEIGHT - 0.05, y)),
            yaw: yaw
        };
        this.render();
    }

    setMapOpacity(opacity) {
        this.mapOpacity = Math.max(0.05, Math.min(1.0, opacity));
        try {
            localStorage.setItem("eurobot_map_opacity", this.mapOpacity.toString());
        } catch (e) {}
        this.render();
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
            this.canvas.style.cursor = 'grabbing';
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
            this.setToolMode(this.toolMode);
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
            if (Math.hypot(dx, dy) < 0.05) yaw = this.robotPose ? this.robotPose.yaw : 0.0;

            const newX = Math.max(0.05, Math.min(this.ARENA_WIDTH - 0.05, Math.round(this.startPoseDrag.startX * 1000) / 1000));
            const newY = Math.max(0.05, Math.min(this.ARENA_HEIGHT - 0.05, Math.round(this.startPoseDrag.startY * 1000) / 1000));

            // Directly update local robot pose and reset breadcrumb trail immediately
            this.setRobotPose(newX, newY, yaw);
            this.drivenPath = [{ x: newX, y: newY }];

            if (this.onInitialPoseSet) {
                this.onInitialPoseSet(newX, newY, yaw);
            }
            this.startPoseDrag = null;
            this.setToolMode('SELECT'); // Return to select mode and notify listeners
            this.render();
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
        ctx.strokeStyle = "#f59e0b"; // Clean amber trail
        ctx.lineWidth = 2.0;
        ctx.beginPath();
        for (let i = 0; i < this.drivenPath.length; i++) {
            const p = this.worldToScreen(this.drivenPath[i].x, this.drivenPath[i].y);
            if (i === 0) ctx.moveTo(p.x, p.y);
            else ctx.lineTo(p.x, p.y);
        }
        ctx.stroke();
        ctx.restore();
    }

    _drawPlannedPath(ctx) {
        if (this.waypoints.length === 0) return;

        const rPos = this.worldToScreen(this.robotPose.x, this.robotPose.y);
        const pathNodes = [rPos];
        for (let i = 0; i < this.waypoints.length; i++) {
            pathNodes.push(this.worldToScreen(this.waypoints[i].x, this.waypoints[i].y));
        }

        ctx.save();
        ctx.setLineDash([6, 4]);
        ctx.strokeStyle = "#0284c7"; // Clean blue dashed line
        ctx.lineWidth = 2.0;
        ctx.beginPath();
        ctx.moveTo(pathNodes[0].x, pathNodes[0].y);
        for (let i = 1; i < pathNodes.length; i++) {
            ctx.lineTo(pathNodes[i].x, pathNodes[i].y);
        }
        ctx.stroke();
        ctx.setLineDash([]);

        // Segment metric distance labels
        for (let i = 0; i < pathNodes.length - 1; i++) {
            const p1 = pathNodes[i];
            const p2 = pathNodes[i + 1];
            const dx = p2.x - p1.x;
            const dy = p2.y - p1.y;
            const segLen = Math.hypot(dx, dy);

            if (segLen > 30) {
                const mx = (p1.x + p2.x) / 2;
                const my = (p1.y + p2.y) / 2;
                const nextWp = this.waypoints[i];
                const distMm = Math.round((segLen / this.scale) * 1000);
                const label = nextWp && nextWp.reverse ? `◀ REV ${distMm} mm` : `${distMm} mm`;

                ctx.font = "10px monospace";
                const textW = ctx.measureText(label).width;
                ctx.fillStyle = "rgba(18, 20, 23, 0.85)";
                ctx.fillRect(mx - textW / 2 - 4, my - 7, textW + 8, 14);

                ctx.fillStyle = nextWp && nextWp.reverse ? "#f59e0b" : "#94a3b8";
                ctx.textAlign = "center";
                ctx.textBaseline = "middle";
                ctx.fillText(label, mx, my);
            }
        }
        ctx.restore();
    }

    _drawWaypoints(ctx) {
        for (let i = 0; i < this.waypoints.length; i++) {
            const wp = this.waypoints[i];
            const p = this.worldToScreen(wp.x, wp.y);
            const isSelected = i === this.selectedWpIndex;
            const isStop = wp.stop !== false;

            ctx.save();

            // Functional tolerance circles
            if (isStop) {
                // Precision Stop Arrival Tolerance (pos_tol = 20mm)
                const tolR = Math.max(6, 0.02 * this.scale);
                ctx.strokeStyle = "rgba(2, 132, 199, 0.4)";
                ctx.lineWidth = 1;
                ctx.setLineDash([3, 3]);
                ctx.beginPath();
                ctx.arc(p.x, p.y, tolR, 0, Math.PI * 2);
                ctx.stroke();
            } else {
                // Flyby Passing Radius (flyby_radius = 80mm)
                const flybyR = Math.max(12, 0.08 * this.scale);
                ctx.strokeStyle = "rgba(124, 58, 237, 0.5)";
                ctx.lineWidth = 1.2;
                ctx.setLineDash([4, 4]);
                ctx.beginPath();
                ctx.arc(p.x, p.y, flybyR, 0, Math.PI * 2);
                ctx.stroke();
            }
            ctx.setLineDash([]);

            // Highlight ring if selected
            if (isSelected) {
                ctx.beginPath();
                ctx.arc(p.x, p.y, 18, 0, Math.PI * 2);
                ctx.strokeStyle = "#ffffff";
                ctx.lineWidth = 2;
                ctx.stroke();
            }

            // Solid Waypoint Badge
            const badgeColor = isStop ? "#0284c7" : "#7c3aed";
            ctx.beginPath();
            ctx.arc(p.x, p.y, 13, 0, Math.PI * 2);
            ctx.fillStyle = badgeColor;
            ctx.fill();
            ctx.strokeStyle = "#ffffff";
            ctx.lineWidth = 1.5;
            ctx.stroke();

            // WP Number
            ctx.fillStyle = "#ffffff";
            ctx.font = "bold 11px monospace";
            ctx.textAlign = "center";
            ctx.textBaseline = "middle";
            ctx.fillText(`${i + 1}`, p.x, p.y);

            // Heading Direction Needle & Knob
            if (wp.yaw !== null && wp.yaw !== undefined) {
                const headingLen = 30;
                const hx = p.x + Math.cos(-wp.yaw) * headingLen;
                const hy = p.y + Math.sin(-wp.yaw) * headingLen;

                ctx.strokeStyle = badgeColor;
                ctx.lineWidth = 2;
                ctx.beginPath();
                ctx.moveTo(p.x, p.y);
                ctx.lineTo(hx, hy);
                ctx.stroke();

                // Drag Handle Knob
                ctx.beginPath();
                ctx.arc(hx, hy, isSelected ? 5 : 4, 0, Math.PI * 2);
                ctx.fillStyle = "#ffffff";
                ctx.fill();
                ctx.strokeStyle = badgeColor;
                ctx.lineWidth = 1.5;
                ctx.stroke();
            }

            // Coordinates label below waypoint
            ctx.fillStyle = "#a1a1aa";
            ctx.font = "10px monospace";
            ctx.fillText(`(${Math.round(wp.x * 1000)}, ${Math.round(wp.y * 1000)})`, p.x, p.y + 22);

            ctx.restore();
        }
    }

    _drawRobot(ctx) {
        const p = this.worldToScreen(this.robotPose.x, this.robotPose.y);
        const w = this.robotSize.width * this.scale;
        const l = this.robotSize.length * this.scale;

        ctx.save();
        ctx.translate(p.x, p.y);
        ctx.rotate(-this.robotPose.yaw); // Screen coordinate rotation

        // 1. Camera FOV Cone (Front Sensor) - Clean outline
        const fovRange = 0.50 * this.scale;
        const fovHalf = (30 * Math.PI) / 180;
        const camX = l / 2;

        ctx.save();
        ctx.beginPath();
        ctx.moveTo(camX, 0);
        ctx.arc(camX, 0, fovRange, -fovHalf, fovHalf);
        ctx.closePath();
        ctx.fillStyle = "rgba(2, 132, 199, 0.08)";
        ctx.fill();
        ctx.strokeStyle = "rgba(2, 132, 199, 0.35)";
        ctx.lineWidth = 1;
        ctx.setLineDash([4, 4]);
        ctx.stroke();
        ctx.restore();

        // 2. Wheels (Differential Axle)
        const wheelW = Math.max(5, 10 * (this.scale / 300));
        const wheelL = l * 0.40;
        ctx.fillStyle = "#1e293b";
        ctx.strokeStyle = "#475569";
        ctx.lineWidth = 1;
        // Left Wheel
        this._roundRect(ctx, -wheelL / 2, -w / 2 - wheelW * 0.5, wheelL, wheelW, 2, true, true);
        // Right Wheel
        this._roundRect(ctx, -wheelL / 2, w / 2 - wheelW * 0.5, wheelL, wheelW, 2, true, true);

        // 3. Robot Chassis Footprint
        let borderColor = "#16a34a"; // Green when idle
        let fillColor = "rgba(22, 163, 74, 0.20)";
        const s = (this.robotState || "IDLE").toUpperCase();
        if (s === "DRIVE") {
            borderColor = "#0284c7";
            fillColor = "rgba(2, 132, 199, 0.25)";
        } else if (s === "ALIGN" || s === "FINAL_ORIENT") {
            borderColor = "#d97706";
            fillColor = "rgba(217, 119, 6, 0.25)";
        } else if (s === "FLYBY") {
            borderColor = "#7c3aed";
            fillColor = "rgba(124, 58, 237, 0.25)";
        } else if (s === "ESTOP" || s === "PAUSED") {
            borderColor = "#dc2626";
            fillColor = "rgba(220, 38, 38, 0.25)";
        }

        ctx.fillStyle = fillColor;
        ctx.strokeStyle = borderColor;
        ctx.lineWidth = 2;
        this._roundRect(ctx, -l / 2, -w / 2, l, w, 4, true, true);

        // 4. Front Directional Arrow
        ctx.fillStyle = borderColor;
        ctx.beginPath();
        ctx.moveTo(l / 2 - 2, 0);
        ctx.lineTo(l / 2 - 14, -w * 0.22);
        ctx.lineTo(l / 2 - 10, 0);
        ctx.lineTo(l / 2 - 14, w * 0.22);
        ctx.closePath();
        ctx.fill();

        // 5. Center of Rotation Crosshair
        ctx.strokeStyle = "#ffffff";
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(-6, 0); ctx.lineTo(6, 0);
        ctx.moveTo(0, -6); ctx.lineTo(0, 6);
        ctx.stroke();

        ctx.restore();

        // 6. Clean Text Tag
        ctx.save();
        ctx.font = "10px monospace";
        ctx.textAlign = "center";
        ctx.fillStyle = "#cbd5e1";
        const deg = Math.round((this.robotPose.yaw * 180) / Math.PI);
        ctx.fillText(`(${Math.round(this.robotPose.x * 1000)}, ${Math.round(this.robotPose.y * 1000)}) | ${deg}°`, p.x, p.y + (w / 2) + 16);
        ctx.restore();
    }

    _drawStartPoseDrag(ctx) {
        const p1 = this.worldToScreen(this.startPoseDrag.startX, this.startPoseDrag.startY);
        const p2 = this.worldToScreen(this.startPoseDrag.currentX, this.startPoseDrag.currentY);
        const dx = this.startPoseDrag.currentX - this.startPoseDrag.startX;
        const dy = this.startPoseDrag.currentY - this.startPoseDrag.startY;
        let yaw = Math.atan2(dy, dx);
        if (Math.hypot(dx, dy) < 0.05) yaw = this.robotPose ? this.robotPose.yaw : 0.0;

        // 1. Ghost footprint of robot at starting position with heading
        const w = this.robotSize.width * this.scale;
        const l = this.robotSize.length * this.scale;
        ctx.save();
        ctx.translate(p1.x, p1.y);
        ctx.rotate(-yaw);
        ctx.fillStyle = "rgba(225, 29, 72, 0.20)";
        ctx.strokeStyle = "#e11d48";
        ctx.lineWidth = 1.5;
        ctx.setLineDash([4, 4]);
        ctx.fillRect(-l / 2, -w / 2, l, w);
        ctx.strokeRect(-l / 2, -w / 2, l, w);
        ctx.setLineDash([]);
        ctx.restore();

        // 2. Heading line and directional arrowhead
        ctx.save();
        ctx.strokeStyle = "#e11d48";
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.moveTo(p1.x, p1.y);
        ctx.lineTo(p2.x, p2.y);
        ctx.stroke();

        const screenDist = Math.hypot(p2.x - p1.x, p2.y - p1.y);
        if (screenDist > 10) {
            const headlen = 10;
            const angle = Math.atan2(p2.y - p1.y, p2.x - p1.x);
            ctx.fillStyle = "#e11d48";
            ctx.beginPath();
            ctx.moveTo(p2.x, p2.y);
            ctx.lineTo(p2.x - headlen * Math.cos(angle - Math.PI / 6), p2.y - headlen * Math.sin(angle - Math.PI / 6));
            ctx.lineTo(p2.x - headlen * Math.cos(angle + Math.PI / 6), p2.y - headlen * Math.sin(angle + Math.PI / 6));
            ctx.closePath();
            ctx.fill();
        }

        // Center start dot
        ctx.beginPath();
        ctx.arc(p1.x, p1.y, 5, 0, Math.PI * 2);
        ctx.fillStyle = "#e11d48";
        ctx.fill();

        // Coordinate text badge
        const deg = Math.round((yaw * 180) / Math.PI);
        ctx.fillStyle = "#fecdd3";
        ctx.font = "bold 11px monospace";
        ctx.fillText(`(${Math.round(this.startPoseDrag.startX * 1000)}, ${Math.round(this.startPoseDrag.startY * 1000)}) mm | ${deg}°`, p1.x + 10, p1.y - 10);
        ctx.restore();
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
