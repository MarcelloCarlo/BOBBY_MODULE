const LOG_POLL_INTERVAL_MS = 2000;
const MAX_VISIBLE_LOGS = 96;

export function initDeviceLogs() {
    const toggle = document.getElementById('device-log-toggle');
    const panel = document.getElementById('device-log-panel');
    const messages = document.getElementById('device-log-messages');
    const status = document.getElementById('device-log-status');
    const close = document.getElementById('device-log-close');
    const clear = document.getElementById('device-log-clear');

    let lastSequence = 0;
    let pollTimer = null;
    let requestInFlight = false;
    let offline = false;

    function appendMessage(text, kind = '') {
        const bubble = document.createElement('div');
        bubble.className = `device-log-bubble${kind ? ` device-log-bubble--${kind}` : ''}`;
        bubble.textContent = text;
        messages.append(bubble);
        while (messages.childElementCount > MAX_VISIBLE_LOGS) {
            messages.firstElementChild.remove();
        }
        messages.scrollTop = messages.scrollHeight;
    }

    function setStatus(text, isOffline = false) {
        status.textContent = text;
        status.className = `badge ${isOffline ? 'text-bg-danger' : 'text-bg-secondary'}`;
    }

    function classifyMessage(message) {
        if (/\b(error|failed|failure|timeout|brownout|rejected)\b/i.test(message)) {
            return 'error';
        }
        if (/\b(warning|retry|reconnect|disconnected)\b/i.test(message)) {
            return 'warning';
        }
        return '';
    }

    async function pollLogs() {
        if (requestInFlight || panel.hidden) return;
        requestInFlight = true;

        try {
            const response = await fetch(`/logs?after=${lastSequence}`, {
                cache: 'no-store'
            });
            if (!response.ok) {
                throw new Error(`Log request failed (HTTP ${response.status}).`);
            }

            const records = (await response.text()).split('\n').filter(Boolean);
            for (const line of records) {
                const record = JSON.parse(line);
                if (record.type === 'gap' && Number.isSafeInteger(record.oldest)) {
                    appendMessage(`Older entries rolled off; showing logs from #${record.oldest}.`, 'notice');
                    lastSequence = Math.max(lastSequence, record.oldest - 1);
                    continue;
                }
                if (!Number.isSafeInteger(record.seq) ||
                    !Number.isFinite(record.uptimeMs) ||
                    typeof record.message !== 'string') {
                    throw new Error('The device returned an invalid log record.');
                }
                if (record.seq <= lastSequence) continue;

                const seconds = (record.uptimeMs / 1000).toFixed(1);
                appendMessage(`+${seconds}s  ${record.message}`, classifyMessage(record.message));
                lastSequence = record.seq;
            }

            if (offline) appendMessage('Device log connection restored.', 'notice');
            offline = false;
            setStatus('Live');
        } catch (error) {
            console.error('Could not fetch device logs:', error);
            if (!offline) appendMessage('Device log connection lost. Retrying...', 'notice');
            offline = true;
            setStatus('Offline', true);
        } finally {
            requestInFlight = false;
        }
    }

    function setExpanded(expanded) {
        panel.hidden = !expanded;
        toggle.setAttribute('aria-expanded', String(expanded));
        toggle.textContent = expanded ? 'Hide device logs' : 'Device logs';

        if (expanded) {
            setStatus('Connecting');
            pollLogs();
            pollTimer = window.setInterval(pollLogs, LOG_POLL_INTERVAL_MS);
        } else {
            if (pollTimer !== null) {
                window.clearInterval(pollTimer);
                pollTimer = null;
            }
            setStatus('Closed');
        }
    }

    toggle.addEventListener('click', () => setExpanded(panel.hidden));
    close.addEventListener('click', () => setExpanded(false));
    clear.addEventListener('click', () => messages.replaceChildren());
    window.addEventListener('bobby:esp32-rebooted', () => {
        lastSequence = 0;
        appendMessage('Device reboot detected; loading the new boot log.', 'notice');
        if (!panel.hidden) pollLogs();
    });
}
