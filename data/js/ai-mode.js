// AI mode: exposes Bobby's full control surface to an external controller
// (for example a local vision model) and shows the telemetry it would use.
//
// AI mode does NOT lock the human out. Both the AI and the person at the
// keyboard can drive; the robot's own 1.2 s motion lease is what keeps it
// safe, because the Arduino stops the motors if commands stop arriving.
//
// The control surface is published on `window.bobby` so an external
// controller can drive the robot from the same page context:
//
//   bobby.enableAiMode(true)
//   bobby.drive(1)                  // 1..15, same values as /control?var=car
//   bobby.stop()
//   bobby.setSpeed(200)             // 0..255
//   bobby.setServo(90)              // 0..180
//   bobby.setFlash(128)             // 0..255
//   bobby.setQuality(12)            // 0..63
//   bobby.setFramesize(8)           // 0..13
//   bobby.setFps(15)                // 1..30
//   bobby.setAutoQuality(true)
//   bobby.setModel(2)               // 1..4
//   bobby.setLcd('logs')            // logs | mode | wifi | text
//   bobby.sendLcdText('hello')
//   bobby.status()                  // Promise<object> from /status
//   bobby.capture()                 // Promise<Blob> JPEG from /capture

const STATUS_POLL_INTERVAL_MS = 1000;
const SENSOR_STALE_MS = 1000;
const MOTION_RENEW_INTERVAL_MS = 300;

export function initAiMode() {
    const toggle = document.getElementById('ai-mode-toggle');
    const statusBadge = document.getElementById('ai-mode-status');
    const distanceEl = document.getElementById('ai-distance');
    const ageEl = document.getElementById('ai-distance-age');
    const rssiEl = document.getElementById('ai-rssi');
    const qualityEl = document.getElementById('ai-quality');

    if (!toggle) return;

    let aiMode = false;
    let pollTimer = null;
    let renewTimer = null;
    let activeDrive = null;

    async function sendControl(variable, value) {
        const query = new URLSearchParams({ var: variable, val: value });
        const response = await fetch(`${document.location.origin}/control?${query}`, {
            cache: 'no-store'
        });
        if (!response.ok) {
            throw new Error(`${variable} request failed (HTTP ${response.status}).`);
        }
    }

    // ---------------------------------------------------------------------
    // Telemetry
    // ---------------------------------------------------------------------
    function resetTelemetry() {
        for (const el of [distanceEl, ageEl, rssiEl, qualityEl]) {
            if (el) el.textContent = '--';
        }
        ageEl?.classList.remove('is-stale');
    }

    function renderTelemetry(status) {
        const distance = status.ultrasonicCm;
        const age = status.ultrasonicAgeMs;

        if (distanceEl) {
            // 255 is the firmware's "no echo / out of range" sentinel.
            distanceEl.textContent = (typeof distance === 'number' && distance < 255)
                ? `${distance} cm`
                : 'no echo';
        }

        if (ageEl) {
            const hasReading = typeof age === 'number' && age !== 0xFFFFFFFF;
            ageEl.textContent = hasReading ? `${age} ms` : 'no data';
            ageEl.classList.toggle('is-stale', !hasReading || age > SENSOR_STALE_MS);
        }

        if (rssiEl) {
            rssiEl.textContent = (typeof status.rssi === 'number') ? `${status.rssi} dBm` : 'offline';
        }

        if (qualityEl) {
            const weak = status.weakLinkQuality ? ' (weak)' : '';
            qualityEl.textContent = (typeof status.quality === 'number')
                ? `${status.quality}${weak}`
                : '--';
        }
    }

    async function fetchStatus() {
        const response = await fetch(`${document.location.origin}/status`, { cache: 'no-store' });
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        return response.json();
    }

    async function pollStatus() {
        try {
            renderTelemetry(await fetchStatus());
        } catch (error) {
            console.error('AI telemetry poll failed:', error);
            resetTelemetry();
        }
    }

    function startPolling() {
        if (pollTimer !== null) return;
        pollStatus();
        pollTimer = window.setInterval(pollStatus, STATUS_POLL_INTERVAL_MS);
    }

    function stopPolling() {
        if (pollTimer === null) return;
        window.clearInterval(pollTimer);
        pollTimer = null;
    }

    // ---------------------------------------------------------------------
    // Driving
    // ---------------------------------------------------------------------
    function stopRenewal() {
        if (renewTimer !== null) {
            window.clearInterval(renewTimer);
            renewTimer = null;
        }
    }

    // Holding a direction requires renewing the lease faster than the
    // Arduino's 1.2 s timeout, otherwise the robot stops mid-move.
    function drive(command) {
        const value = Number(command);
        if (!Number.isInteger(value) || value < 1 || value > 15) {
            throw new Error(`drive() expects 1..15, received ${command}`);
        }
        activeDrive = value;
        sendControl('car', value).catch(error => console.error('AI drive failed:', error));
        if (renewTimer === null) {
            renewTimer = window.setInterval(() => {
                if (activeDrive !== null) {
                    sendControl('car', activeDrive)
                        .catch(error => console.error('AI drive renewal failed:', error));
                }
            }, MOTION_RENEW_INTERVAL_MS);
        }
    }

    function stop() {
        activeDrive = null;
        stopRenewal();
        sendControl('car', 3).catch(error => console.error('AI stop failed:', error));
    }

    // ---------------------------------------------------------------------
    // Mode toggle
    // ---------------------------------------------------------------------
    function setAiMode(enabled) {
        aiMode = enabled;
        toggle.setAttribute('aria-pressed', String(enabled));
        toggle.textContent = enabled ? 'Disable AI Mode' : 'Enable AI Mode';
        toggle.classList.toggle('btn-warning', !enabled);
        toggle.classList.toggle('btn-danger', enabled);

        statusBadge.textContent = enabled ? 'AI driving' : 'Manual';
        statusBadge.classList.toggle('text-bg-warning', enabled);
        statusBadge.classList.toggle('text-bg-secondary', !enabled);

        if (enabled) {
            startPolling();
        } else {
            stopPolling();
            stop();
            resetTelemetry();
        }
    }

    toggle.addEventListener('click', () => setAiMode(!aiMode));

    document.addEventListener('visibilitychange', () => {
        if (document.hidden) {
            stopPolling();
            // Never leave the robot driving while the page is backgrounded.
            if (aiMode) stop();
        } else if (aiMode) {
            startPolling();
        }
    });

    // ---------------------------------------------------------------------
    // Published control surface
    // ---------------------------------------------------------------------
    window.bobby = {
        enableAiMode: setAiMode,
        isAiMode: () => aiMode,
        drive,
        stop,
        setSpeed: value => sendControl('speed', value),
        setServo: value => sendControl('servo', value),
        setFlash: value => sendControl('flash', value),
        setQuality: value => sendControl('quality', value),
        setFramesize: value => sendControl('framesize', value),
        setFps: value => sendControl('fps', value),
        setAutoQuality: enabled => sendControl('autoquality', enabled ? 1 : 0),
        setModel: value => sendControl('model', value),
        setLcd: value => sendControl('lcd', value),
        sendLcdText: text => sendControl('lcdtext', text),
        status: fetchStatus,
        capture: async () => {
            const response = await fetch(`${document.location.origin}/capture?_cb=${Date.now()}`,
                { cache: 'no-store' });
            if (!response.ok) throw new Error(`capture failed (HTTP ${response.status})`);
            return response.blob();
        }
    };

    setAiMode(false);
}
