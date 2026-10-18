/**
 * ARE Eurobot Nav Studio — Main Application Controller.
 * Bridges Canvas UI, ROS 2 WebSocket, Telemetry, and Dynamic Tuner.
 */

class NavStudioApp {
    constructor() {
        this.ros = window.rosClient;
        this.canvas = null;

        // Application State
        this.waypoints = [
            { x: 0.50, y: 1.20, yaw: 0.0, stop: false, v_max: 0.35, wait_time: 0.0, reverse: false },
            { x: 1.20, y: 1.20, yaw: 1.57, stop: true, v_max: 0.35, wait_time: 1.0, reverse: false },
            { x: 1.80, y: 0.60, yaw: -1.57, stop: true, v_max: 0.25, wait_time: 0.0, reverse: false },
        ];

        this.status = {
            state: "IDLE",
            wp_index: 0,
            total_wps: 0,
            pose: { x: 0.25, y: 1.0, yaw_deg: 0.0 },
            velocity: { linear: 0.0, angular: 0.0 },
            metrics: { distance_to_go: 0.0, heading_err_deg: 0.0, reverse: false }
        };

        // Match Timer (100 seconds)
        this.matchTimeRemaining = 100.0;
        this.matchTimerInterval = null;
        this.isMatchRunning = false;

        this.init();
    }

    init() {
        // 1. Initialize 2D Canvas
        this.canvas = new ArenaCanvas("arenaCanvas");
        this.canvas.waypoints = this.waypoints;
        this.canvas.onWaypointChanged = (wps) => {
            this.waypoints = wps;
            this.renderWaypointTable();
        };
        this.canvas.onInitialPoseSet = (x, y, yaw) => {
            this.sendInitialPose(x, y, yaw);
        };
        this.canvas.onToolModeChange = (mode) => {
            document.querySelectorAll(".tool-btn[data-tool]").forEach((b) => {
                b.classList.toggle("active", b.getAttribute("data-tool") === mode);
            });
        };

        // Real-time canvas footer synchronization
        const cursorEl = document.getElementById("cursorCoords");
        this.canvas.onCursorMove = (wx, wy) => {
            if (cursorEl) {
                cursorEl.innerText = `Cursor: (${Math.round(wx * 1000)}, ${Math.round(wy * 1000)}) mm`;
            }
        };

        const zoomEl = document.getElementById("zoomLevel");
        this.canvas.onViewChanged = (scale) => {
            if (zoomEl) {
                const pct = Math.round((scale / (this.canvas.canvas.width / 3.0)) * 100);
                zoomEl.innerText = `Zoom: ${pct}%`;
            }
        };

        // 2. Setup DOM Events & Tabs
        this.setupTabs();
        this.setupToolbar();
        this.setupButtons();
        this.setupSliders();
        this.setupTimer();
        this.renderWaypointTable();
        this.updateTelemetryUI();

        // 3. Setup ROSBridge Connection
        this.setupROS();
    }

    setupTabs() {
        document.querySelectorAll(".tab-btn").forEach((btn) => {
            btn.addEventListener("click", () => {
                document.querySelectorAll(".tab-btn").forEach((b) => b.classList.remove("active"));
                document.querySelectorAll(".tab-content").forEach((c) => c.classList.remove("active"));
                btn.classList.add("active");
                const targetId = btn.getAttribute("data-tab");
                const targetContent = document.getElementById(targetId);
                if (targetContent) targetContent.classList.add("active");
            });
        });
    }

    setupToolbar() {
        const toolBtns = document.querySelectorAll(".tool-btn[data-tool]");
        toolBtns.forEach((btn) => {
            btn.addEventListener("click", () => {
                const mode = btn.getAttribute("data-tool");
                if (mode === "RESET_VIEW") {
                    this.canvas.resetView();
                    return;
                }
                this.canvas.setToolMode(mode);
            });
        });

        // Map Selection & Upload
        const mapSelect = document.getElementById("mapSelect");
        const mapInput = document.getElementById("mapFileInput");
        const chkGrid = document.getElementById("chkShowGrid");

        // Restore saved map selection in dropdown
        const activeMap = localStorage.getItem("eurobot_active_map");
        if (activeMap && mapSelect) {
            if (activeMap.startsWith("assets/")) {
                mapSelect.value = activeMap;
            } else {
                mapSelect.value = "UPLOAD";
            }
        }

        mapSelect?.addEventListener("change", (e) => {
            const val = e.target.value;
            if (val === "UPLOAD") {
                mapInput?.click();
            } else {
                this.canvas.setMapUrl(val);
                localStorage.setItem("eurobot_active_map", val);
            }
        });

        mapInput?.addEventListener("change", (e) => {
            if (e.target.files && e.target.files[0]) {
                this.canvas.loadMapFromFile(e.target.files[0]);
                if (mapSelect) mapSelect.value = "UPLOAD";
            }
        });

        chkGrid?.addEventListener("change", (e) => {
            this.canvas.showGrid = e.target.checked;
        });

        // Map Opacity Slider
        const slideOpacity = document.getElementById("slideMapOpacity");
        const valOpacity = document.getElementById("valMapOpacity");
        if (slideOpacity && this.canvas) {
            slideOpacity.value = this.canvas.mapOpacity.toString();
            if (valOpacity) valOpacity.innerText = `${Math.round(this.canvas.mapOpacity * 100)}%`;

            slideOpacity.addEventListener("input", (e) => {
                const num = parseFloat(e.target.value);
                this.canvas.setMapOpacity(num);
                if (valOpacity) valOpacity.innerText = `${Math.round(num * 100)}%`;
            });
        }
    }

    setupButtons() {
        // Mission Action Controls
        document.getElementById("btnStartMission")?.addEventListener("click", () => this.startMission());
        document.getElementById("btnPauseMission")?.addEventListener("click", () => this.sendCmd("PAUSE"));
        document.getElementById("btnResumeMission")?.addEventListener("click", () => this.sendCmd("RESUME"));
        document.getElementById("btnSkipWaypoint")?.addEventListener("click", () => this.sendCmd("SKIP"));
        document.getElementById("btnEstop")?.addEventListener("click", () => this.sendCmd("ESTOP"));

        // Waypoint Controls
        document.getElementById("btnAddWpManual")?.addEventListener("click", () => this.addManualWaypoint());
        document.getElementById("btnReverseWps")?.addEventListener("click", () => {
            this.waypoints.reverse();
            this.canvas.waypoints = this.waypoints;
            this.canvas.selectedWpIndex = -1;
            this.renderWaypointTable();
        });
        document.getElementById("btnClearWps")?.addEventListener("click", () => {
            this.waypoints = [];
            this.canvas.waypoints = this.waypoints;
            this.canvas.selectedWpIndex = -1;
            this.renderWaypointTable();
        });

        // Preset Loaders
        document.getElementById("btnPresetSquare")?.addEventListener("click", () => this.loadPreset("square"));
        document.getElementById("btnPresetFigure8")?.addEventListener("click", () => this.loadPreset("figure8"));
        document.getElementById("btnPresetPerimeter")?.addEventListener("click", () => this.loadPreset("perimeter"));
        document.getElementById("btnPresetAruco")?.addEventListener("click", () => this.loadPreset("aruco"));

        // File Save / Load Handlers
        document.getElementById("btnSaveMissionFile")?.addEventListener("click", () => this.saveMissionPrompt());
        const fileInput = document.getElementById("missionFileInput");
        document.getElementById("btnLoadMissionFile")?.addEventListener("click", () => fileInput?.click());
        fileInput?.addEventListener("change", (e) => {
            if (e.target.files && e.target.files[0]) {
                const reader = new FileReader();
                reader.onload = (evt) => {
                    try {
                        const loaded = JSON.parse(evt.target.result);
                        if (Array.isArray(loaded)) {
                            this.waypoints = loaded;
                        } else if (loaded.waypoints && Array.isArray(loaded.waypoints)) {
                            this.waypoints = loaded.waypoints;
                        }
                        this.canvas.waypoints = this.waypoints;
                        this.canvas.selectedWpIndex = -1;
                        this.renderWaypointTable();
                    } catch (err) {
                        alert("Invalid JSON mission file: " + err.message);
                    }
                };
                reader.readAsText(e.target.files[0]);
            }
        });
    }

    setupTimer() {
        const timerBtn = document.getElementById("btnMatchTimerToggle");
        const timerReset = document.getElementById("btnMatchTimerReset");

        timerBtn?.addEventListener("click", () => {
            if (this.isMatchRunning) {
                this.pauseMatchTimer();
                timerBtn.innerText = "▶ Start";
            } else {
                this.startMatchTimer();
                timerBtn.innerText = "⏸ Pause";
            }
        });

        timerReset?.addEventListener("click", () => {
            this.resetMatchTimer();
            if (timerBtn) timerBtn.innerText = "▶ Start";
        });
    }

    startMatchTimer() {
        if (this.matchTimerInterval) clearInterval(this.matchTimerInterval);
        this.isMatchRunning = true;
        this.matchTimerInterval = setInterval(() => {
            this.matchTimeRemaining = Math.max(0, this.matchTimeRemaining - 0.1);
            this.updateTimerDisplay();
            if (this.matchTimeRemaining <= 0.0) {
                this.pauseMatchTimer();
                // 100-second match ended — execute mandatory E-Stop
                this.sendCmd("ESTOP");
                alert("Match Time Finished (100s)! Emergency Stop Triggered.");
            }
        }, 100);
    }

    pauseMatchTimer() {
        this.isMatchRunning = false;
        if (this.matchTimerInterval) {
            clearInterval(this.matchTimerInterval);
            this.matchTimerInterval = null;
        }
    }

    resetMatchTimer() {
        this.pauseMatchTimer();
        this.matchTimeRemaining = 100.0;
        this.updateTimerDisplay();
    }

    updateTimerDisplay() {
        const el = document.getElementById("matchTimerDisplay");
        if (el) {
            el.innerText = `${this.matchTimeRemaining.toFixed(1)} s`;
            if (this.matchTimeRemaining <= 10.0) {
                el.style.color = "#ef4444"; // Red alarm
            } else if (this.matchTimeRemaining <= 25.0) {
                el.style.color = "#f59e0b"; // Amber warning
            } else {
                el.style.color = "#a5b4fc";
            }
        }
    }

    setupSliders() {
        const sliders = [
            { id: "slideVMax", valId: "valVMax", param: "v_max", mul: 1 },
            { id: "slideAMax", valId: "valAMax", param: "a_max", mul: 1 },
            { id: "slideKpRot", valId: "valKpRot", param: "kp_rotate", mul: 1 },
            { id: "slideKdRot", valId: "valKdRot", param: "kd_rotate", mul: 1 },
            { id: "slideKpDrv", valId: "valKpDrv", param: "kp_drive", mul: 1 },
            { id: "slidePosTol", valId: "valPosTol", param: "pos_tol", mul: 1 },
            { id: "slideFlyby", valId: "valFlyby", param: "flyby_radius", mul: 1 },
        ];

        sliders.forEach((cfg) => {
            const input = document.getElementById(cfg.id);
            const valLabel = document.getElementById(cfg.valId);
            if (!input) return;

            input.addEventListener("input", () => {
                const num = parseFloat(input.value);
                if (valLabel) valLabel.innerText = num.toFixed(2);
                // Call ROS 2 set_parameters dynamically!
                this.ros.setParameter("simple_navigator", cfg.param, num);
            });
        });
    }

    // ── ROS 2 Communication Setup ───────────────────────────────────────────
    setupROS() {
        const dot = document.getElementById("statusDot");
        const ipInput = document.getElementById("robotIpInput");
        const btnConnect = document.getElementById("btnConnectWs");

        // Restore saved host from localStorage or fallback
        const savedHost = localStorage.getItem("rosbridge_host") || window.location.hostname || "localhost";
        if (ipInput) ipInput.value = savedHost;

        this.ros.onStateChange = (status) => {
            if (dot) {
                dot.className = `status-dot ${status}`;
                dot.title = `ROSBridge: ${status}`;
            }
            if (btnConnect) {
                btnConnect.innerText = status === "connected" ? "Connected" : "Connect";
                btnConnect.style.background = status === "connected" ? "#10b981" : "#0284c7";
            }
        };

        btnConnect?.addEventListener("click", () => {
            const host = ipInput?.value.trim() || "localhost";
            localStorage.setItem("rosbridge_host", host);
            this.ros.connect(host);
        });

        // Initial connect
        this.ros.connect(savedHost);

        // 1. Subscribe to /simple_nav/status
        this.ros.subscribe("/simple_nav/status", "std_msgs/msg/String", (msg) => {
            try {
                this.status = JSON.parse(msg.data);
                this.updateTelemetryUI();
            } catch (e) {
                console.error("Status JSON parse error:", e);
            }
        });

        // 2. Subscribe to /odometry/filtered (EKF live robot pose)
        this.ros.subscribe("/odometry/filtered", "nav_msgs/msg/Odometry", (msg) => {
            const q = msg.pose.pose.orientation;
            const siny = 2.0 * (q.w * q.z + q.x * q.y);
            const cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
            const odomYaw = Math.atan2(siny, cosy);

            // Update canvas robot pose (if arena pose isn't already streamed)
            if (this.canvas) {
                // If simple_nav is broadcasting arena pose in status, canvas uses that
                if (this.status && this.status.pose) {
                    this.canvas.robotPose.x = this.status.pose.x;
                    this.canvas.robotPose.y = this.status.pose.y;
                    this.canvas.robotPose.yaw = (this.status.pose.yaw_deg * Math.PI) / 180.0;
                } else {
                    this.canvas.robotPose.x = msg.pose.pose.position.x;
                    this.canvas.robotPose.y = msg.pose.pose.position.y;
                    this.canvas.robotPose.yaw = odomYaw;
                }
            }
        });

        // 3. Subscribe to /simple_nav/driven_path (trail)
        this.ros.subscribe("/simple_nav/driven_path", "nav_msgs/msg/Path", (msg) => {
            if (msg.poses && this.canvas) {
                this.canvas.drivenPath = msg.poses.map((p) => ({
                    x: p.pose.position.x,
                    y: p.pose.position.y,
                }));
            }
        });

        // 4. Subscribe to /simple_nav/planned_path
        this.ros.subscribe("/simple_nav/planned_path", "nav_msgs/msg/Path", (msg) => {
            if (msg.poses && this.canvas) {
                this.canvas.plannedPath = msg.poses.map((p) => ({
                    x: p.pose.position.x,
                    y: p.pose.position.y,
                }));
            }
        });
    }

    updateTelemetryUI() {
        const stateEl = document.getElementById("telemState");
        const stateBadge = document.getElementById("telemStateBadge");
        const stateText = document.getElementById("telemStateText");
        const wpEl = document.getElementById("telemWp");
        const xEl = document.getElementById("telemX");
        const yEl = document.getElementById("telemY");
        const yawEl = document.getElementById("telemYaw");
        const yawRadEl = document.getElementById("telemYawRad");
        const linVEl = document.getElementById("telemLinV");
        const linVBar = document.getElementById("telemLinVBar");
        const angWEl = document.getElementById("telemAngW");
        const distEl = document.getElementById("telemDist");
        const errEl = document.getElementById("telemErr");

        const stateStr = (this.status.state || "IDLE").toUpperCase();
        if (stateEl) stateEl.innerText = stateStr;
        if (stateText) stateText.innerText = stateStr;
        if (stateBadge) {
            stateBadge.className = `fsm-state-badge ${stateStr.toLowerCase()}`;
        }
        if (this.canvas) {
            this.canvas.robotState = stateStr;
        }

        if (wpEl) wpEl.innerText = `WP ${this.status.wp_index} / ${this.status.total_wps}`;
        if (xEl) xEl.innerText = `${Math.round(this.status.pose.x * 1000)} mm`;
        if (yEl) yEl.innerText = `${Math.round(this.status.pose.y * 1000)} mm`;
        if (yawEl) yawEl.innerText = `${this.status.pose.yaw_deg.toFixed(1)}°`;
        if (yawRadEl) yawRadEl.innerText = `${((this.status.pose.yaw_deg * Math.PI) / 180).toFixed(2)} rad`;
        if (linVEl) linVEl.innerText = `${this.status.velocity.linear.toFixed(2)} m/s`;
        if (angWEl) angWEl.innerText = `${this.status.velocity.angular.toFixed(2)} rad/s`;
        if (distEl) distEl.innerText = `${Math.round(this.status.metrics.distance_to_go * 1000)} mm`;
        if (errEl) errEl.innerText = `Heading Err: ${this.status.metrics.heading_err_deg.toFixed(1)}°`;
    }

    // ── Mission & Command Actions ───────────────────────────────────────────
    startMission() {
        if (!this.waypoints || this.waypoints.length === 0) {
            alert("Please add at least one waypoint before starting.");
            return;
        }

        // Upload full mission JSON to /simple_nav/set_mission
        const missionJson = JSON.stringify(this.waypoints);
        this.ros.publish("/simple_nav/set_mission", "std_msgs/msg/String", { data: missionJson });

        // Trigger START command
        this.sendCmd("START");
    }

    sendCmd(commandStr) {
        this.ros.publish("/simple_nav/cmd", "std_msgs/msg/String", { data: commandStr });
    }

    sendInitialPose(x, y, yaw) {
        // 1. Immediately update local telemetry pose (instant visual & data feedback even offline)
        this.status.pose.x = parseFloat(x);
        this.status.pose.y = parseFloat(y);
        this.status.pose.yaw_deg = (yaw * 180.0) / Math.PI;
        this.updateTelemetryUI();

        // 2. Publish to standard /initialpose (geometry_msgs/PoseWithCovarianceStamped)
        const qz = Math.sin(yaw / 2.0);
        const qw = Math.cos(yaw / 2.0);

        const msg = {
            header: { frame_id: "map" },
            pose: {
                pose: {
                    position: { x: parseFloat(x), y: parseFloat(y), z: 0.0 },
                    orientation: { x: 0.0, y: 0.0, z: qz, w: qw }
                },
                covariance: new Array(36).fill(0)
            }
        };
        this.ros.publish("/initialpose", "geometry_msgs/msg/PoseWithCovarianceStamped", msg);

        // 3. Also publish to /simple_nav/set_initial_pose for convenience
        const simpleMsg = {
            header: { frame_id: "map" },
            pose: {
                position: { x: parseFloat(x), y: parseFloat(y), z: 0.0 },
                orientation: { x: 0.0, y: 0.0, z: qz, w: qw }
            }
        };
        this.ros.publish("/simple_nav/set_initial_pose", "geometry_msgs/PoseStamped", simpleMsg);
    }

    // ── Modern Waypoint Cards List Editor ───────────────────────────────────
    renderWaypointTable() {
        const container = document.getElementById("wpListContainer");
        const countBadge = document.getElementById("wpCountBadge");
        if (countBadge) countBadge.innerText = `${this.waypoints.length} Points`;
        if (!container) return;

        container.innerHTML = "";

        this.waypoints.forEach((wp, idx) => {
            const isSel = idx === this.canvas.selectedWpIndex;
            const isStop = wp.stop !== false;
            const card = document.createElement("div");
            card.className = `wp-card ${isStop ? "stop" : "flyby"} ${isSel ? "selected" : ""}`;
            card.setAttribute("data-card-idx", idx);

            const deg = Math.round((wp.yaw * 180) / Math.PI);
            const vMax = wp.v_max !== undefined ? wp.v_max : 0.30;
            const wait = wp.wait_time !== undefined ? wp.wait_time : 0.0;
            const rev = wp.reverse === true;

            card.innerHTML = `
                <div class="wp-card-header">
                    <div class="wp-card-title">
                        <div class="wp-badge">${idx + 1}</div>
                        <span style="font-size:11px;font-weight:700;color:#e2e8f0;">WP #${idx + 1}</span>
                    </div>
                    <div style="display:flex;align-items:center;gap:6px;">
                        <button class="pill-mode ${isStop ? "stop" : "flyby"}" data-toggle-mode="${idx}" title="Toggle between STOP and FLYBY">
                            ${isStop ? "STOP" : "FLYBY"}
                        </button>
                        <button class="btn-del-wp" data-del="${idx}" title="Delete waypoint">✕</button>
                    </div>
                </div>
                <div class="wp-card-body">
                    <div class="wp-chip">
                        <span class="wp-chip-label">X:</span>
                        <input class="wp-num-input" type="number" step="10" value="${Math.round(wp.x * 1000)}" data-idx="${idx}" data-field="x">
                        <span style="color:#64748b;font-size:9px;">mm</span>
                    </div>
                    <div class="wp-chip">
                        <span class="wp-chip-label">Y:</span>
                        <input class="wp-num-input" type="number" step="10" value="${Math.round(wp.y * 1000)}" data-idx="${idx}" data-field="y">
                        <span style="color:#64748b;font-size:9px;">mm</span>
                    </div>
                    <div class="wp-chip">
                        <span class="wp-chip-label">θ:</span>
                        <input class="wp-num-input" type="number" step="5" value="${deg}" data-idx="${idx}" data-field="yaw">
                        <span style="color:#64748b;font-size:9px;">°</span>
                    </div>
                    <div class="wp-chip">
                        <span class="wp-chip-label">v:</span>
                        <input class="wp-num-input" style="width:36px;" type="number" step="0.05" value="${vMax.toFixed(2)}" data-idx="${idx}" data-field="v_max">
                        <span style="color:#64748b;font-size:9px;">m/s</span>
                    </div>
                    <div class="wp-chip">
                        <span class="wp-chip-label">wait:</span>
                        <input class="wp-num-input" style="width:30px;" type="number" step="0.5" value="${wait.toFixed(1)}" data-idx="${idx}" data-field="wait_time">
                        <span style="color:#64748b;font-size:9px;">s</span>
                    </div>
                    <label class="wp-checkbox-label" title="Drive reverse into this waypoint">
                        <input type="checkbox" ${rev ? "checked" : ""} data-idx="${idx}" data-field="reverse">
                        Rev
                    </label>
                </div>
            `;

            // Click to select WP and highlight on canvas
            card.addEventListener("click", (e) => {
                if (e.target.tagName === "INPUT" || e.target.tagName === "BUTTON") return;
                this.canvas.selectedWpIndex = idx;
                this.renderWaypointTable();
            });

            container.appendChild(card);
        });

        // Bind mode toggle buttons
        container.querySelectorAll("button[data-toggle-mode]").forEach((btn) => {
            btn.addEventListener("click", (e) => {
                e.stopPropagation();
                const idx = parseInt(btn.getAttribute("data-toggle-mode"));
                this.waypoints[idx].stop = !this.waypoints[idx].stop;
                this.canvas.waypoints = this.waypoints;
                this.renderWaypointTable();
            });
        });

        // Bind input changes
        container.querySelectorAll("input.wp-num-input, input[type='checkbox']").forEach((input) => {
            input.addEventListener("change", (e) => {
                const idx = parseInt(input.getAttribute("data-idx"));
                const field = input.getAttribute("data-field");
                if (field === "x") this.waypoints[idx].x = parseFloat(input.value) / 1000.0;
                else if (field === "y") this.waypoints[idx].y = parseFloat(input.value) / 1000.0;
                else if (field === "yaw") this.waypoints[idx].yaw = (parseFloat(input.value) * Math.PI) / 180.0;
                else if (field === "v_max") this.waypoints[idx].v_max = parseFloat(input.value);
                else if (field === "wait_time") this.waypoints[idx].wait_time = parseFloat(input.value);
                else if (field === "reverse") this.waypoints[idx].reverse = input.checked;

                this.canvas.waypoints = this.waypoints;
            });
        });

        // Bind delete buttons
        container.querySelectorAll("button[data-del]").forEach((btn) => {
            btn.addEventListener("click", (e) => {
                e.stopPropagation();
                const idx = parseInt(btn.getAttribute("data-del"));
                this.waypoints.splice(idx, 1);
                if (this.canvas.selectedWpIndex === idx) this.canvas.selectedWpIndex = -1;
                else if (this.canvas.selectedWpIndex > idx) this.canvas.selectedWpIndex--;
                this.canvas.waypoints = this.waypoints;
                this.renderWaypointTable();
            });
        });
    }

    addManualWaypoint() {
        const lastWp = this.waypoints.length > 0 ? this.waypoints[this.waypoints.length - 1] : { x: 0.5, y: 0.5 };
        const newWp = {
            x: Math.min(2.8, Math.round((lastWp.x + 0.3) * 100) / 100),
            y: Math.min(1.8, Math.round((lastWp.y + 0.2) * 100) / 100),
            yaw: 0.0,
            stop: true,
            v_max: 0.30,
            wait_time: 0.0,
            reverse: false
        };
        this.waypoints.push(newWp);
        this.canvas.waypoints = this.waypoints;
        this.canvas.selectedWpIndex = this.waypoints.length - 1;
        this.renderWaypointTable();
    }

    loadPreset(type) {
        if (type === "square") {
            // 2m x 1m Odometry Calibration Square
            this.waypoints = [
                { x: 0.50, y: 0.50, yaw: 0.00, stop: true, v_max: 0.30, wait_time: 0.5, reverse: false },
                { x: 2.20, y: 0.50, yaw: 1.57, stop: true, v_max: 0.30, wait_time: 0.5, reverse: false },
                { x: 2.20, y: 1.50, yaw: 3.14, stop: true, v_max: 0.30, wait_time: 0.5, reverse: false },
                { x: 0.50, y: 1.50, yaw: -1.57, stop: true, v_max: 0.30, wait_time: 0.5, reverse: false },
                { x: 0.50, y: 0.50, yaw: 0.00, stop: true, v_max: 0.30, wait_time: 1.0, reverse: false },
            ];
        } else if (type === "figure8") {
            // Figure-8 Continuous Lap with Fly-by Transitions
            this.waypoints = [
                { x: 0.80, y: 0.60, yaw: 0.78, stop: false, v_max: 0.35, wait_time: 0.0, reverse: false },
                { x: 1.50, y: 1.00, yaw: 0.00, stop: false, v_max: 0.35, wait_time: 0.0, reverse: false },
                { x: 2.20, y: 1.40, yaw: -0.78, stop: false, v_max: 0.35, wait_time: 0.0, reverse: false },
                { x: 2.20, y: 0.60, yaw: -2.35, stop: false, v_max: 0.35, wait_time: 0.0, reverse: false },
                { x: 1.50, y: 1.00, yaw: 3.14, stop: false, v_max: 0.35, wait_time: 0.0, reverse: false },
                { x: 0.80, y: 1.40, yaw: 2.35, stop: true, v_max: 0.30, wait_time: 1.0, reverse: false },
            ];
        } else if (type === "perimeter") {
            // Perimeter Table Clearance Box (250mm inset from 3000x2000 arena walls)
            this.waypoints = [
                { x: 0.25, y: 0.25, yaw: 0.00, stop: false, v_max: 0.35, wait_time: 0.0, reverse: false },
                { x: 2.75, y: 0.25, yaw: 1.57, stop: false, v_max: 0.35, wait_time: 0.0, reverse: false },
                { x: 2.75, y: 1.75, yaw: 3.14, stop: false, v_max: 0.35, wait_time: 0.0, reverse: false },
                { x: 0.25, y: 1.75, yaw: -1.57, stop: false, v_max: 0.35, wait_time: 0.0, reverse: false },
                { x: 0.25, y: 0.25, yaw: 0.00, stop: true, v_max: 0.30, wait_time: 1.0, reverse: false },
            ];
        } else if (type === "aruco") {
            // ArUco Vision Inspection Routine (facing table landmarks)
            this.waypoints = [
                { x: 0.50, y: 0.50, yaw: 0.00, stop: true, v_max: 0.25, wait_time: 1.5, reverse: false },
                { x: 1.50, y: 0.50, yaw: 1.57, stop: true, v_max: 0.25, wait_time: 2.0, reverse: false },
                { x: 1.50, y: 1.50, yaw: 3.14, stop: true, v_max: 0.25, wait_time: 2.0, reverse: false },
                { x: 0.50, y: 1.50, yaw: -1.57, stop: true, v_max: 0.25, wait_time: 2.0, reverse: false },
            ];
        }
        this.canvas.waypoints = this.waypoints;
        this.canvas.selectedWpIndex = -1;
        this.renderWaypointTable();
    }

    saveMissionPrompt() {
        const name = prompt("Enter a name for this mission:", "match_routine_1");
        if (!name) return;

        fetch("/api/missions", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ name: name, waypoints: this.waypoints })
        })
        .then((res) => res.json())
        .then((data) => {
            alert(`Mission saved successfully to: ${data.filename}`);
        })
        .catch((e) => {
            // LocalStorage fallback
            localStorage.setItem(`mission_${name}`, JSON.stringify(this.waypoints));
            alert(`Saved locally in browser as mission_${name}`);
        });
    }
}

// Launch App on DOM Load
window.addEventListener("DOMContentLoaded", () => {
    window.app = new NavStudioApp();
});
