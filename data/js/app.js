import { initCamera } from './camera.js';
import { initCameraSettings } from './camera-settings.js';
import { initLcd } from './lcd.js';
import { initMicrophone } from './microphone.js';
import { initMotorControls } from './motor.js';
import { initStandby } from './standby.js';
import { initWifiStatus } from './wifi-status.js';

const microphone = initMicrophone();
let cameraStreaming = false;
let robotInStandby = false;

function updateMicrophonePlayback() {
    if (cameraStreaming && !robotInStandby) {
        microphone.start();
    } else {
        microphone.stop();
    }
}

initMotorControls();
initCameraSettings();
initLcd();
initWifiStatus();
initCamera(isStreaming => {
    cameraStreaming = isStreaming;
    updateMicrophonePlayback();
});
initStandby(enabled => {
    robotInStandby = enabled;
    updateMicrophonePlayback();
});
