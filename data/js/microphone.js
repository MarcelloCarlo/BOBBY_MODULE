const SAMPLE_RATE = 12048;
// Playback chunk size.
//
// This was 2048 samples (~170 ms), which was the single largest contributor to
// perceived latency: nothing plays until a full chunk has accumulated. 512
// samples is ~42 ms — still large enough that per-buffer overhead is
// negligible, but four times more responsive.
//
// The trade-off is jitter tolerance: a 42 ms chunk starves if the network
// stalls longer than that. SCHEDULE_AHEAD_S below absorbs the rest.
const BUFFER_SAMPLES = 512;
// How far ahead of the audio clock to schedule.
//
// This was 0.35 s, which added a fixed 350 ms before any sound was heard.
// 0.08 s absorbs normal jitter without stuttering and cuts the fixed delay by
// 270 ms. Raise it if the stream crackles on a weak link.
const SCHEDULE_AHEAD_S = 0.08;

// Tuned for AMBIENT clarity on this hardware.
//
// The previous defaults were tuned for speech intelligibility only: a hard
// 300 Hz highpass, +8 dB presence boost, and a -40 dB noise gate. That chain
// made quiet room sounds (footsteps, distant voices, fans) inaudible — the
// gate silenced everything below speech level and the highpass removed the
// low-frequency body of ambient noise.
//
// The measured signal (2026-12-22): ambient room noise sits at std ~10
// around the 127 bias point; speech near the mic drives std to 50+ with
// clipping at both rails. So the mic is HOT, not quiet — the gain can come
// down and the gate can open, letting ambience through while the compressor
// still tames loud speech.
//
// Changes from the speech-only tuning:
//   gain     0.5 -> 1.2   : the mic is hot; modest gain, not aggressive
//   highpass 100 -> 60    : keep more low-frequency ambience (fans, rumble)
//   presence  8 -> 4      : half the speech boost; ambience is broadband
//   gate     -40 -> -55   : open the floor; ambient std ~10 must pass
//   threshold -24 -> -30  : compress only genuinely loud sounds
//   ratio     6 -> 4      : gentler compression keeps dynamics natural
const MIC_DEFAULTS = {
    gain: 1.2,
    threshold: -30,
    ratio: 4,
    release: 0.15,
    gate: -55,
    highpass: 60,
    presence: 4
};

export function initMicrophone() {
    const status = document.getElementById('mic-status');
    const settings = {
        gain: document.getElementById('mic-playback-gain'),
        threshold: document.getElementById('mic-compressor-threshold'),
        ratio: document.getElementById('mic-compressor-ratio'),
        release: document.getElementById('mic-compressor-release'),
        gate: document.getElementById('mic-noise-gate'),
        highpass: document.getElementById('mic-highpass'),
        presence: document.getElementById('mic-presence')
    };
    const outputs = {
        gain: document.getElementById('mic-playback-gain-value'),
        threshold: document.getElementById('mic-compressor-threshold-value'),
        ratio: document.getElementById('mic-compressor-ratio-value'),
        release: document.getElementById('mic-compressor-release-value'),
        gate: document.getElementById('mic-noise-gate-value'),
        highpass: document.getElementById('mic-highpass-value'),
        presence: document.getElementById('mic-presence-value')
    };

    let controller = null;
    let reader = null;
    let audioContext = null;
    let compressor = null;
    let playbackGain = null;
    let highpassFilter = null;
    let presenceFilter = null;
    let gateThreshold = MIC_DEFAULTS.gate;
    let nextStartTime = 0;
    let playing = false;
    let previousInput = 0;
    let previousOutput = 0;

    function updateSettingLabels() {
        outputs.gain.value = `${Number(settings.gain.value).toFixed(1)}×`;
        outputs.threshold.value = `${settings.threshold.value} dB`;
        outputs.ratio.value = `${settings.ratio.value}:1`;
        outputs.release.value = `${Math.round(Number(settings.release.value) * 1000)} ms`;
        outputs.gate.value = `${settings.gate.value} dB`;
        outputs.highpass.value = `${settings.highpass.value} Hz`;
        outputs.presence.value = `${settings.presence.value > 0 ? '+' : ''}${settings.presence.value} dB`;
    }

    function applySettings() {
        updateSettingLabels();
        if (!compressor || !playbackGain) return;
        compressor.threshold.setTargetAtTime(Number(settings.threshold.value), audioContext.currentTime, 0.03);
        compressor.ratio.setTargetAtTime(Number(settings.ratio.value), audioContext.currentTime, 0.03);
        compressor.release.setTargetAtTime(Number(settings.release.value), audioContext.currentTime, 0.03);
        playbackGain.gain.setTargetAtTime(Number(settings.gain.value), audioContext.currentTime, 0.03);
        if (highpassFilter) {
            highpassFilter.frequency.setTargetAtTime(Number(settings.highpass.value), audioContext.currentTime, 0.03);
        }
        if (presenceFilter) {
            presenceFilter.gain.setTargetAtTime(Number(settings.presence.value), audioContext.currentTime, 0.03);
        }
        gateThreshold = Number(settings.gate.value);
    }

    Object.values(settings).forEach(input => input.addEventListener('input', applySettings));
    document.getElementById('mic-settings-reset').addEventListener('click', function () {
        settings.gain.value = MIC_DEFAULTS.gain;
        settings.threshold.value = MIC_DEFAULTS.threshold;
        settings.ratio.value = MIC_DEFAULTS.ratio;
        settings.release.value = MIC_DEFAULTS.release;
        settings.gate.value = MIC_DEFAULTS.gate;
        settings.highpass.value = MIC_DEFAULTS.highpass;
        settings.presence.value = MIC_DEFAULTS.presence;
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
        highpassFilter = null;
        presenceFilter = null;
        status.textContent = statusText;
    }

    function playSamples(samples) {
        const buffer = audioContext.createBuffer(1, samples.length, SAMPLE_RATE);
        const channel = buffer.getChannelData(0);

        // Noise gate: measure the block's RMS and mute it when it sits below
        // the threshold. The 8-bit ADC has a noisy floor, so without this the
        // hiss is always audible between real sounds.
        let sumSquares = 0;
        for (let i = 0; i < samples.length; i++) {
            const centred = samples[i] - 128;
            sumSquares += centred * centred;
        }
        const rms = Math.sqrt(sumSquares / samples.length);
        // 8-bit full scale is 128, so convert RMS to dBFS.
        const rmsDb = 20 * Math.log10(Math.max(rms, 1e-6) / 128);
        const gateOpen = rmsDb >= gateThreshold;

        for (let i = 0; i < samples.length; i++) {
            const input = samples[i] - 128;
            // One-pole high-pass: removes DC offset and low-frequency rumble
            // that the ADC and the mic's bias network introduce.
            const filtered = input - previousInput + 0.995 * previousOutput;
            previousInput = input;
            previousOutput = filtered;
            channel[i] = gateOpen ? filtered / 128 : 0;
        }

        const source = audioContext.createBufferSource();
        source.buffer = buffer;
        source.connect(highpassFilter);
        // If the scheduler has fallen behind the audio clock, jump forward
        // instead of trying to catch up. Catching up would queue several
        // buffers at once and produce a burst of fast-forwarded audio.
        const now = audioContext.currentTime;
        if (nextStartTime < now + 0.02) {
            nextStartTime = now + 0.02;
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
            highpassFilter = audioContext.createBiquadFilter();
            highpassFilter.type = 'highpass';
            highpassFilter.frequency.value = MIC_DEFAULTS.highpass;
            highpassFilter.Q.value = 0.7;
            // Presence boost: lifts the 1-3 kHz band where speech consonants
            // sit. Without this the stream is all low-frequency rumble.
            presenceFilter = audioContext.createBiquadFilter();
            presenceFilter.type = 'peaking';
            presenceFilter.frequency.value = 1800;
            presenceFilter.Q.value = 1.0;
            presenceFilter.gain.value = MIC_DEFAULTS.presence;
            playbackGain = audioContext.createGain();
            highpassFilter.connect(presenceFilter);
            presenceFilter.connect(compressor);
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
            nextStartTime = audioContext.currentTime + SCHEDULE_AHEAD_S;
            let pending = [];

            while (playing) {
                const result = await reader.read();
                if (result.done) break;
                // Copy into the pending queue without per-byte push overhead.
                const chunk = result.value;
                for (let i = 0; i < chunk.length; i++) pending.push(chunk[i]);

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
