/**
 * Robust, Zero-Dependency ROS 2 WebSocket Client for ROSBridge.
 * 100% Offline Compatible (No CDN or external dependencies required).
 */

class RosBridgeClient {
    constructor() {
        this.socket = null;
        this.url = "";
        this.isConnected = false;
        this.subscribers = new Map(); // topic -> Set(callbacks)
        this.advertised = new Set();
        this.serviceCallbacks = new Map(); // id -> {resolve, reject}
        this.idCounter = 0;
        this.reconnectTimer = null;
        this.onStateChange = null; // callback(status: 'connected'|'disconnected'|'connecting')
    }

    connect(host = window.location.hostname || "localhost", port = 9090) {
        this.url = `ws://${host}:${port}`;
        if (this.socket && (this.socket.readyState === WebSocket.OPEN || this.socket.readyState === WebSocket.CONNECTING)) {
            return;
        }

        if (this.onStateChange) this.onStateChange("connecting");

        try {
            this.socket = new WebSocket(this.url);

            this.socket.onopen = () => {
                this.isConnected = true;
                if (this.reconnectTimer) {
                    clearTimeout(this.reconnectTimer);
                    this.reconnectTimer = null;
                }
                if (this.onStateChange) this.onStateChange("connected");
                console.log(`[ROS] Connected to ROSBridge at ${this.url}`);

                // Re-subscribe to all existing topics after reconnect
                for (const [topic, subInfo] of this.subscribers.entries()) {
                    this._send({
                        op: "subscribe",
                        topic: topic,
                        type: subInfo.type
                    });
                }
            };

            this.socket.onclose = () => {
                this.isConnected = false;
                if (this.onStateChange) this.onStateChange("disconnected");
                this._scheduleReconnect(host, port);
            };

            this.socket.onerror = (err) => {
                console.warn("[ROS] WebSocket error:", err);
            };

            this.socket.onmessage = (event) => {
                try {
                    const data = JSON.parse(event.data);
                    this._handleMessage(data);
                } catch (e) {
                    console.error("[ROS] Failed to parse message:", e);
                }
            };
        } catch (e) {
            console.error("[ROS] Connection initialization failed:", e);
            this._scheduleReconnect(host, port);
        }
    }

    _scheduleReconnect(host, port) {
        if (!this.reconnectTimer) {
            this.reconnectTimer = setTimeout(() => {
                this.reconnectTimer = null;
                this.connect(host, port);
            }, 3000);
        }
    }

    _send(payload) {
        if (this.isConnected && this.socket && this.socket.readyState === WebSocket.OPEN) {
            this.socket.send(JSON.stringify(payload));
        }
    }

    _handleMessage(msg) {
        if (msg.op === "publish" && msg.topic) {
            const sub = this.subscribers.get(msg.topic);
            if (sub && sub.callbacks) {
                for (const cb of sub.callbacks) {
                    try {
                        cb(msg.msg);
                    } catch (e) {
                        console.error(`[ROS] Error in callback for ${msg.topic}:`, e);
                    }
                }
            }
        } else if (msg.op === "service_response" && msg.id) {
            const pending = this.serviceCallbacks.get(msg.id);
            if (pending) {
                this.serviceCallbacks.delete(msg.id);
                if (msg.result === false) {
                    pending.reject(msg.values || "Service call failed");
                } else {
                    pending.resolve(msg.values);
                }
            }
        }
    }

    subscribe(topic, type, callback) {
        if (!this.subscribers.has(topic)) {
            this.subscribers.set(topic, { type, callbacks: new Set() });
            this._send({
                op: "subscribe",
                topic: topic,
                type: type
            });
        }
        this.subscribers.get(topic).callbacks.add(callback);
    }

    unsubscribe(topic, callback) {
        const sub = this.subscribers.get(topic);
        if (sub) {
            sub.callbacks.delete(callback);
            if (sub.callbacks.size === 0) {
                this.subscribers.delete(topic);
                this._send({
                    op: "unsubscribe",
                    topic: topic
                });
            }
        }
    }

    publish(topic, type, msg) {
        if (!this.advertised.has(topic)) {
            this._send({
                op: "advertise",
                topic: topic,
                type: type
            });
            this.advertised.add(topic);
        }
        this._send({
            op: "publish",
            topic: topic,
            msg: msg
        });
    }

    callService(service, type, args = {}) {
        return new Promise((resolve, reject) => {
            const id = `call_srv_${++this.idCounter}_${Date.now()}`;
            this.serviceCallbacks.set(id, { resolve, reject });

            this._send({
                op: "call_service",
                id: id,
                service: service,
                type: type,
                args: args
            });

            // Timeout after 5 seconds
            setTimeout(() => {
                if (this.serviceCallbacks.has(id)) {
                    this.serviceCallbacks.delete(id);
                    reject(new Error(`Service call to ${service} timed out.`));
                }
            }, 5000);
        });
    }

    setParameter(nodeName, paramName, paramValue, paramType = null) {
        // ROS 2 set_parameters service: nodeName/set_parameters
        // Parameter types in rcl_interfaces/msg/ParameterType:
        // 1=bool, 2=int, 3=double, 4=string
        let ptype = paramType;
        let pvalue = {};
        if (typeof paramValue === "boolean") {
            ptype = 1; pvalue = { bool_value: paramValue };
        } else if (typeof paramValue === "number") {
            if (Number.isInteger(paramValue)) {
                ptype = 2; pvalue = { integer_value: paramValue };
            } else {
                ptype = 3; pvalue = { double_value: paramValue };
            }
        } else {
            ptype = 4; pvalue = { string_value: String(paramValue) };
        }

        const serviceName = `/${nodeName}/set_parameters`;
        return this.callService(serviceName, "rcl_interfaces/srv/SetParameters", {
            parameters: [{
                name: paramName,
                value: {
                    type: ptype,
                    ...pvalue
                }
            }]
        });
    }
}

// Global instance
window.rosClient = new RosBridgeClient();
