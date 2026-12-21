export function initCamera(onStreamingChange) {
    const stream = document.getElementById('stream');
    const streamContainer = document.getElementById('stream-container');
    const toggleStream = document.getElementById('toggle-stream');
    const getStill = document.getElementById('get-still');
    const closeStream = document.getElementById('close-stream');

    // Landscape split-layout copies. They mirror the primary controls: the
    // same stream element is driven, so both layouts stay in sync.
    const streamL = document.getElementById('stream-l');
    const toggleStreamL = document.getElementById('toggle-stream-l');
    const getStillL = document.getElementById('get-still-l');
    const closeStreamL = document.getElementById('close-stream-l');

    function stopStream() {
        stream.removeAttribute('src');
        toggleStream.dataset.streaming = 'false';
        toggleStream.textContent = 'Open Live Feed';
        if (streamL) streamL.removeAttribute('src');
        if (toggleStreamL) toggleStreamL.textContent = 'Feed';
        onStreamingChange(false);
    }

    function startStream() {
        const url = `${document.location.origin}:81/stream?_cb=${Date.now()}`;
        stream.src = url;
        streamContainer.classList.remove('d-none');
        toggleStream.dataset.streaming = 'true';
        toggleStream.textContent = 'Stop Live Feed';
        if (streamL) streamL.src = url;
        if (toggleStreamL) toggleStreamL.textContent = 'Stop';
        onStreamingChange(true);
    }

    window.addEventListener('bobby:esp32-rebooted', () => {
        if (toggleStream.dataset.streaming === 'true') startStream();
    });

    getStill.addEventListener('click', function () {
        stopStream();
        stream.src = `${document.location.origin}/capture?_cb=${Date.now()}`;
        streamContainer.classList.remove('d-none');
    });

    closeStream.addEventListener('click', function () {
        stopStream();
        streamContainer.classList.add('d-none');
    });

    toggleStream.addEventListener('click', function () {
        if (toggleStream.dataset.streaming === 'true') {
            stopStream();
        } else {
            startStream();
        }
    });

    // Landscape copies drive the same state.
    if (getStillL) getStillL.addEventListener('click', function () {
        stopStream();
        const url = `${document.location.origin}/capture?_cb=${Date.now()}`;
        stream.src = url;
        if (streamL) streamL.src = url;
    });

    if (closeStreamL) closeStreamL.addEventListener('click', stopStream);

    if (toggleStreamL) toggleStreamL.addEventListener('click', function () {
        if (toggleStream.dataset.streaming === 'true') {
            stopStream();
        } else {
            startStream();
        }
    });
}
