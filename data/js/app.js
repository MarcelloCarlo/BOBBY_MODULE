import { initCamera } from './camera.js';
import { initCameraSettings } from './camera-settings.js';
import { initDeviceLogs } from './device-logs.js';
import { initLcd } from './lcd.js';
import { initMicrophone } from './microphone.js';
import { initMotorControls } from './motor.js';
import { initWifiStatus } from './wifi-status.js';

document.querySelectorAll('input[type="range"]').forEach(input => {
    input.value = input.defaultValue;
});

const microphone = initMicrophone();
let cameraStreaming = false;

function updateMicrophonePlayback() {
    if (cameraStreaming) {
        microphone.start();
    } else {
        microphone.stop();
    }
}

initMotorControls();
initCameraSettings();
initLcd();
initWifiStatus();
initDeviceLogs();
initCamera(isStreaming => {
    cameraStreaming = isStreaming;
    updateMicrophonePlayback();
});
