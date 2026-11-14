// Shared /status poller.
//
// Before this module, two independent pollers hit /status on their own
// schedules: wifi-status.js every 5 s and ai-mode.js every 1 s. With AI mode
// on that meant 1.2 requests per second for largely the same data, with no
// coordination — they could fire in the same millisecond, and neither knew the
// other existed.
//
// This module owns the single fetch loop. Subscribers declare how fresh they
// need the data and the loop runs at the fastest requested rate, so adding a
// subscriber never multiplies the request count.
//
// It also centralises three things that were previously duplicated or missing:
//   - an in-flight guard, so a slow response cannot stack up requests
//   - pausing while the tab is hidden, so a backgrounded tab stops polling
//   - one error path, so every subscriber sees the same failure

const subscribers = new Map(); // callback -> desired interval in ms
let timer = null;
let currentInterval = null;
let inFlight = false;

function fastestInterval() {
    let min = Infinity;
    for (const ms of subscribers.values()) {
        if (ms < min) min = ms;
    }
    return min === Infinity ? null : min;
}

function notify(status, error) {
    // Copy the keys first: a subscriber may unsubscribe from inside its own
    // callback, which would otherwise mutate the Map mid-iteration.
    for (const callback of Array.from(subscribers.keys())) {
        try {
            callback(status, error);
        } catch (callbackError) {
            console.error('Status subscriber threw:', callbackError);
        }
    }
}

async function tick() {
    if (inFlight) return;
    if (document.hidden) return;
    if (subscribers.size === 0) return;

    inFlight = true;
    try {
        const response = await fetch('/status', { cache: 'no-store' });
        if (!response.ok) {
            throw new Error(`Status request failed (HTTP ${response.status}).`);
        }
        notify(await response.json(), null);
    } catch (error) {
        notify(null, error);
    } finally {
        inFlight = false;
    }
}

function reschedule() {
    const interval = fastestInterval();
    if (interval === currentInterval) return;

    if (timer !== null) {
        window.clearInterval(timer);
        timer = null;
    }
    currentInterval = interval;

    if (interval !== null) {
        tick();
        timer = window.setInterval(tick, interval);
    }
}

// Subscribe to /status updates.
//
//   const unsubscribe = subscribeStatus(status => { ... }, 1000);
//
// `intervalMs` is the freshness this subscriber needs. The loop runs at the
// smallest interval among all active subscribers. Returns an unsubscribe
// function; call it when the subscriber no longer needs updates.
export function subscribeStatus(callback, intervalMs = 1000) {
    subscribers.set(callback, intervalMs);
    reschedule();
    return () => {
        subscribers.delete(callback);
        reschedule();
    };
}

// Fetch /status once, outside the polling loop. Used by the published
// window.bobby.status() API, where the caller wants an answer now rather than
// a subscription.
export async function fetchStatusOnce() {
    const response = await fetch('/status', { cache: 'no-store' });
    if (!response.ok) {
        throw new Error(`Status request failed (HTTP ${response.status}).`);
    }
    return response.json();
}

document.addEventListener('visibilitychange', () => {
    if (document.hidden) {
        // Stop the loop entirely while hidden. reschedule() restarts it when
        // the tab becomes visible again, because currentInterval is reset.
        if (timer !== null) {
            window.clearInterval(timer);
            timer = null;
        }
        currentInterval = null;
    } else {
        reschedule();
    }
});
