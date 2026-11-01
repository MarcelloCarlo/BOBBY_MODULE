const SAMPLE_RATE = 12048;
const BUFFER_SAMPLES = 512;
const MIC_DEFAULTS = {
    gain: 2.5,
    threshold: -24,
    ratio: 3,
    release: 0.25
};

export function initMicrophone() {
    const status = document.getElementById('mic-status');
    const settings = {
        gain: document.getElementById('mic-playback-gain'),
        threshold: document.getElementById('mic-compressor-threshold'),
        ratio: document.getElementById('mic-compressor-ratio'),
        release: document.getElementById('mic-compressor-release')
    };
    const outputs = {
        gain: document.getElementById('mic-playback-gain-value'),
        threshold: document.getElementById('mic-compressor-threshold-value'),
        ratio: document.getElementById('mic-compressor-ratio-value'),
        release: document.getElementById('mic-compressor-release-value')
    };

    let controller = null;
    let reader = null;
    let audioContext = null;
    let compressor = null;
    let playbackGain = null;
    let nextStartTime = 0;
    let playing = false;
    let previousInput = 0;
    let previousOutput = 0;

    function updateSettingLabels() {
        outputs.gain.value = `${Number(settings.gain.value).toFixed(1)}×`;
        outputs.threshold.value = `${settings.threshold.value} dB`;
        outputs.ratio.value = `${settings.ratio.value}:1`;
        outputs.release.value = `${Math.round(Number(settings.release.value) * 1000)} ms`;
    }

    function applySettings() {
        updateSettingLabels();
        if (!compressor || !playbackGain) return;
        compressor.threshold.setTargetAtTime(Number(settings.threshold.value), audioContext.currentTime, 0.03);
        compressor.ratio.setTargetAtTime(Number(settings.ratio.value), audioContext.currentTime, 0.03);
        compressor.release.setTargetAtTime(Number(settings.release.value), audioContext.currentTime, 0.03);
        playbackGain.gain.setTargetAtTime(Number(settings.gain.value), audioContext.currentTime, 0.03);
    }

    Object.values(settings).forEach(input => input.addEventListener('input', applySettings));
    document.getElementById('mic-settings-reset').addEventListener('click', function () {
        settings.gain.value = MIC_DEFAULTS.gain;
        settings.threshold.value = MIC_DEFAULTS.threshold;
        settings.ratio.value = MIC_DEFAULTS.ratio;
        settings.release.value = MIC_DEFAULTS.release;
        applySettings();
    });
    applySettings();

    function stopAudio(activeController, statusText = 'Stopped') {
        if (activeController && controller !== activeController) return;
        playing = false;
        if (controller) controller.abort();
        controller = null;
        if (reader) {
            reader.cancel().catch(error => console.error('Could not cancel microphone stream:', error));
            reader = null;
        }
        if (audioContext && audioContext.state !== 'closed') {
            audioContext.close().catch(error => console.error('Could not close audio context:', error));
        }
        audioContext = null;
        compressor = null;
        playbackGain = null;
        status.textContent = statusText;
    }

    function playSamples(samples) {
        const buffer = audioContext.createBuffer(1, samples.length, SAMPLE_RATE);
        const channel = buffer.getChannelData(0);
        for (let i = 0; i < samples.length; i++) {
            const input = samples[i] - 128;
            const filtered = input - previousInput + 0.995 * previousOutput;
            previousInput = input;
            previousOutput = filtered;
            channel[i] = filtered / 128;
        }

        const source = audioContext.createBufferSource();
        source.buffer = buffer;
        source.connect(compressor);
        if (nextStartTime < audioContext.currentTime + 0.02) {
            nextStartTime = audioContext.currentTime + 0.02;
        }
        source.start(nextStartTime);
        nextStartTime += buffer.duration;
    }

    async function startAudio() {
        const activeController = new AbortController();
        controller = activeController;
        playing = true;
        status.textContent = 'Connecting...';
        let failureMessage = '';

        try {
            const AudioContextClass = window.AudioContext || window.webkitAudioContext;
            if (!AudioContextClass) throw new Error('Web Audio is not supported by this browser.');
            audioContext = new AudioContextClass();
            compressor = audioContext.createDynamicsCompressor();
            compressor.knee.value = 18;
            compressor.attack.value = 0.008;
            playbackGain = audioContext.createGain();
            compressor.connect(playbackGain);
            playbackGain.connect(audioContext.destination);
            applySettings();
            await audioContext.resume();

            const audioUrl = new URL('/audio', window.location.href);
            audioUrl.port = '82';
            const response = await fetch(audioUrl, { signal: activeController.signal });
            if (!response.ok) throw new Error(`Audio endpoint returned HTTP ${response.status}.`);
            if (!response.body) throw new Error('This browser cannot stream the audio response.');

            reader = response.body.getReader();
            status.textContent = 'Playing';
            nextStartTime = audioContext.currentTime + 0.05;
            let pending = [];

            while (playing) {
                const result = await reader.read();
                if (result.done) break;
                for (const sample of result.value) pending.push(sample);

                while (pending.length >= BUFFER_SAMPLES) {
                    playSamples(pending.splice(0, BUFFER_SAMPLES));
                }
            }
        } catch (error) {
            if (error.name !== 'AbortError') {
                console.error('Mic audio stream failed:', error);
                failureMessage = error.message;
            }
        } finally {
            if (controller === activeController) {
                stopAudio(activeController, failureMessage || 'Stopped');
            }
        }
    }

    return {
        start() {
            if (!playing) startAudio();
        },
        stop() {
            stopAudio();
        }
    };
}
