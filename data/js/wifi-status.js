const WIFI_STATUS_POLL_INTERVAL_MS = 5000;

export function initWifiStatus() {
    const indicator = document.getElementById('wifi-rssi');
    let requestInFlight = false;
    let lastBootCount = null;

    async function updateWifiStatus() {
        if (requestInFlight) return;
        requestInFlight = true;

        try {
            const response = await fetch(`${document.location.origin}/status`, {
                cache: 'no-store'
            });
            if (!response.ok) {
                throw new Error(`Wi-Fi status request failed (HTTP ${response.status}).`);
            }

            const status = await response.json();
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
                throw new Error('Wi-Fi status response did not contain a valid RSSI value.');
            }

            const signal = status.rssi >= -60 ? 'good' : status.rssi >= -70 ? 'fair' : 'weak';
            const badge = signal === 'good'
                ? 'text-bg-success'
                : signal === 'fair'
                    ? 'text-bg-warning'
                    : 'text-bg-danger';
            indicator.textContent = `Wi-Fi: ${status.rssi} dBm (${signal})`;
            indicator.className = `badge ${badge}`;
        } catch (error) {
            indicator.textContent = 'Wi-Fi: status unavailable';
            indicator.className = 'badge text-bg-secondary';
            console.error('Could not update Wi-Fi RSSI:', error);
        } finally {
            requestInFlight = false;
        }
    }

    updateWifiStatus();
    window.setInterval(updateWifiStatus, WIFI_STATUS_POLL_INTERVAL_MS);
}
