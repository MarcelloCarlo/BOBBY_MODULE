async function sendControl(variable, value) {
    const query = new URLSearchParams({ var: variable, val: value });
    const response = await fetch(`${document.location.origin}/control?${query}`);
    if (!response.ok) {
        throw new Error(`${variable} request failed (HTTP ${response.status}).`);
    }
}

function updateOutput(input) {
    const output = document.getElementById(`${input.id}Value`);
    if (output) output.textContent = input.value;
}

function setControlValue(control, value) {
    if (control.type === 'checkbox') {
        control.checked = Boolean(value);
    } else {
        control.value = value;
    }
}

function hide(element) {
    element?.classList.add('d-none');
}

function show(element) {
    element?.classList.remove('d-none');
}

function setDisabled(element, disabled) {
    if (!element) return;
    element.classList.toggle('disabled', disabled);
    element.disabled = disabled;
}

function configureCameraFeatureVisibility() {
    const agc = document.getElementById('agc');
    const aec = document.getElementById('aec');
    const awbGain = document.getElementById('awb_gain');
    const recognize = document.getElementById('face_recognize');

    if (agc) {
        const agcGain = document.getElementById('agc_gain-group');
        const gainCeiling = document.getElementById('gainceiling-group');
        if (agc.checked) {
            show(gainCeiling);
            hide(agcGain);
        } else {
            hide(gainCeiling);
            show(agcGain);
        }
    }

    if (aec) {
        const aecValue = document.getElementById('aec_value-group');
        if (aec.checked) hide(aecValue);
        else show(aecValue);
    }

    if (awbGain) {
        const whiteBalanceMode = document.getElementById('wb_mode-group');
        if (awbGain.checked) show(whiteBalanceMode);
        else hide(whiteBalanceMode);
    }

    if (recognize) {
        const enroll = document.getElementById('face_enroll');
        setDisabled(enroll, !recognize.checked);
    }
}

export function initCameraSettings() {
    const cameraSliders = ['flash', 'quality', 'framesize', 'fps']
        .map(id => document.getElementById(id))
        .filter(Boolean);

    cameraSliders.forEach(input => {
        updateOutput(input);
        input.addEventListener('input', () => updateOutput(input));
        input.addEventListener('change', () => {
            sendControl(input.id, input.value).catch(error => {
                console.error('Camera setting request failed:', error);
            });
        });
    });

    document.querySelectorAll('.close').forEach(button => {
        button.addEventListener('click', () => hide(button.parentElement));
    });

    const specializedControls = new Set(['framesize', 'face_detect', 'face_recognize']);
    document.querySelectorAll('.default-action').forEach(control => {
        if (specializedControls.has(control.id)) return;
        control.addEventListener('change', () => {
            const value = control.type === 'checkbox'
                ? (control.checked ? 1 : 0)
                : control.value;
            sendControl(control.id, value).catch(error => {
                console.error(`Camera control ${control.id} failed:`, error);
            });
        });
    });

    const enroll = document.getElementById('face_enroll');
    enroll?.addEventListener('click', () => {
        sendControl(enroll.id, 1).catch(error => {
            console.error('Face enrollment request failed:', error);
        });
    });

    const framesize = document.getElementById('framesize');
    const faceDetect = document.getElementById('face_detect');
    const faceRecognize = document.getElementById('face_recognize');

    framesize?.addEventListener('change', () => {
        if (Number(framesize.value) > 5) {
            for (const control of [faceDetect, faceRecognize]) {
                if (!control || !control.checked) continue;
                control.checked = false;
                sendControl(control.id, 0).catch(error => {
                    console.error(`Could not disable ${control.id}:`, error);
                });
            }
            setDisabled(enroll, true);
        }
    });

    faceDetect?.addEventListener('change', () => {
        if (Number(framesize?.value) > 5 && faceDetect.checked) {
            window.alert('Please select CIF or lower resolution before enabling this feature.');
            faceDetect.checked = false;
            sendControl(faceDetect.id, 0).catch(error => {
                console.error('Could not disable face detection:', error);
            });
            return;
        }
        sendControl(faceDetect.id, faceDetect.checked ? 1 : 0).catch(error => {
            console.error('Face detection request failed:', error);
        });
        if (!faceDetect.checked && faceRecognize?.checked) {
            faceRecognize.checked = false;
            sendControl(faceRecognize.id, 0).catch(error => {
                console.error('Could not disable face recognition:', error);
            });
            setDisabled(enroll, true);
        }
    });

    faceRecognize?.addEventListener('change', () => {
        if (Number(framesize?.value) > 5 && faceRecognize.checked) {
            window.alert('Please select CIF or lower resolution before enabling this feature.');
            faceRecognize.checked = false;
            sendControl(faceRecognize.id, 0).catch(error => {
                console.error('Could not disable face recognition:', error);
            });
            return;
        }
        if (faceRecognize.checked && faceDetect && !faceDetect.checked) {
            faceDetect.checked = true;
            sendControl(faceDetect.id, 1).catch(error => {
                console.error('Could not enable face detection:', error);
            });
        }
        sendControl(faceRecognize.id, faceRecognize.checked ? 1 : 0).catch(error => {
            console.error('Face recognition request failed:', error);
        });
        setDisabled(enroll, !faceRecognize.checked);
    });

    for (const id of ['agc', 'aec', 'awb_gain']) {
        document.getElementById(id)?.addEventListener('change', configureCameraFeatureVisibility);
    }

    fetch(`${document.location.origin}/status`)
        .then(response => {
            if (!response.ok) throw new Error(`Camera status request failed (HTTP ${response.status}).`);
            return response.json();
        })
        .then(status => {
            document.querySelectorAll('.default-action').forEach(control => {
                if (control.type !== 'range' &&
                    Object.prototype.hasOwnProperty.call(status, control.id)) {
                    setControlValue(control, status[control.id]);
                }
            });
            configureCameraFeatureVisibility();
        })
        .catch(error => {
            console.error("Could not load camera settings:", error);
        });
}
