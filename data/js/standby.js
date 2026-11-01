export function initStandby(onStateChange) {
    const toggle = document.getElementById('standby-toggle');
    const status = document.getElementById('standby-status');
    const motorControls = document.getElementById('robot-motor-controls');
    const motorSliders = [document.getElementById('servo'), document.getElementById('speed')];
    let inStandby = false;

    function setStandbyUi(enabled) {
        inStandby = enabled;
        window.robotInStandby = enabled;
        window.dispatchEvent(new CustomEvent('robotstandbychange', { detail: enabled }));
        onStateChange(enabled);
        motorControls.disabled = enabled;
        motorSliders.forEach(slider => {
            slider.disabled = enabled;
        });
        toggle.textContent = enabled ? 'Wake robot' : 'Enter connected standby';
        status.textContent = enabled
            ? 'Standby: motors and mic paused; Wi-Fi and camera remain available.'
            : 'Robot active; Wi-Fi and camera remain available in standby.';
    }

    async function requestStandbyState(value) {
        const query = new URLSearchParams({ var: 'standby', val: value });
        const response = await fetch(`${document.location.origin}/control?${query}`);
        if (!response.ok) throw new Error(`Standby request failed (HTTP ${response.status}).`);
        return response;
    }

    toggle.addEventListener('click', async function () {
        const previousState = inStandby;
        const requestedState = !previousState;
        toggle.disabled = true;
        if (requestedState) setStandbyUi(true);
        status.textContent = requestedState ? 'Stopping motors and microphone...' : 'Waking robot...';
        try {
            await requestStandbyState(requestedState ? '1' : '0');
            setStandbyUi(requestedState);
        } catch (error) {
            setStandbyUi(previousState);
            status.textContent = error.message;
            console.error('Robot standby request failed:', error);
        } finally {
            toggle.disabled = false;
        }
    });

    requestStandbyState('status')
        .then(response => response.text())
        .then(value => {
            if (value !== '0' && value !== '1') {
                throw new Error('Standby status response was invalid.');
            }
            setStandbyUi(value === '1');
        })
        .catch(error => {
            status.textContent = error.message;
            console.error('Could not read robot standby state:', error);
        });
}
