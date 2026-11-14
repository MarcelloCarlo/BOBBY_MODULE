import { subscribeStatus } from './status-poller.js';

// The Wi-Fi badge only needs to be roughly current, so it asks for the slowest
// interval. The shared poller runs at whatever the fastest subscriber needs,
// so this costs nothing extra when AI mode is also active.
const WIFI_STATUS_INTERVAL_MS = 5000;

export function initWifiStatus() {
    const indicator = document.getElementById('wifi-rssi');
    let lastBootCount = null;

    function render(status, error) {
        if (error || !status) {
            indicator.textContent = 'Wi-Fi: status unavailable';
            indicator.className = 'badge text-bg-secondary';
            if (error) console.error('Could not update Wi-Fi RSSI:', error);
            return;
        }

        // Reboot detection lives here because this subscriber is always active
        // from page load, whereas AI mode only polls while it is enabled.
        if (Number.isFinite(status.bootCount)) {
            if (lastBootCount !== null && status.bootCount !== lastBootCount) {
                window.dispatchEvent(new CustomEvent('bobby:esp32-rebooted'));
            }
            lastBootCount = status.bootCount;
        }

        if (status.wifiConnected !== true) {
            indicator.textContent = 'Wi-Fi: disconnected';
            indicator.className = 'badge text-bg-danger';
            return;
        }
        if (!Number.isFinite(status.rssi)) {
            indicator.textContent = 'Wi-Fi: status unavailable';
            indicator.className = 'badge text-bg-secondary';
            return;
        }

        const signal = status.rssi >= -60 ? 'good' : status.rssi >= -70 ? 'fair' : 'weak';
        const badge = signal === 'good'
            ? 'text-bg-success'
            : signal === 'fair'
                ? 'text-bg-warning'
                : 'text-bg-danger';
        indicator.textContent = `Wi-Fi: ${status.rssi} dBm (${signal})`;
        indicator.className = `badge ${badge}`;
    }

    subscribeStatus(render, WIFI_STATUS_INTERVAL_MS);
}
