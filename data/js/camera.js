export function initCamera(onStreamingChange) {
    const stream = document.getElementById('stream');
    const streamContainer = document.getElementById('stream-container');
    const toggleStream = document.getElementById('toggle-stream');
    const getStill = document.getElementById('get-still');
    const closeStream = document.getElementById('close-stream');

    function stopStream() {
        stream.removeAttribute('src');
        toggleStream.dataset.streaming = 'false';
        toggleStream.textContent = 'Open Live Feed';
        onStreamingChange(false);
    }

    function startStream() {
        stream.src = `${document.location.origin}:81/stream?_cb=${Date.now()}`;
        streamContainer.classList.remove('d-none');
        toggleStream.dataset.streaming = 'true';
        toggleStream.textContent = 'Stop Live Feed';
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
}
