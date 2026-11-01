const CAR_COMMANDS = {
    Contrarotate: 15,
    clockwise: 10,
    leftup: 6,
    forward: 1,
    rightup: 7,
    turnleft: 4,
    turnright: 2,
    leftdown: 8,
    backward: 5,
    rightdown: 9
};
const MOVEMENT_RENEW_INTERVAL_MS = 300;

async function sendControl(variable, value) {
    const query = new URLSearchParams({ var: variable, val: value });
    const response = await fetch(`${document.location.origin}/control?${query}`, {
        cache: 'no-store'
    });
    if (!response.ok) {
        throw new Error(`${variable} request failed (HTTP ${response.status}).`);
    }
}

export function initMotorControls() {
    const pressedKeys = new Set();
    const pointerCommands = new Map();
    const keyToDirection = new Set(['w', 'a', 's', 'd', 'q', 'e']);
    let currentCommand = null;
    let activePointerCommand = null;
    let activeMotionCommand = null;
    let renewalTimer = null;
    let motorRequestInFlight = false;
    let pendingCarCommand = null;
    let pendingModeAction = null;
    let switchingMode = false;

    function pumpMotorRequests() {
        if (motorRequestInFlight) return;

        if (pendingCarCommand !== null) {
            const command = pendingCarCommand;
            pendingCarCommand = null;
            motorRequestInFlight = true;
            sendControl('car', command)
                .catch(error => console.error('Motor command failed:', error))
                .finally(() => {
                    motorRequestInFlight = false;
                    pumpMotorRequests();
                });
            return;
        }

        if (pendingModeAction) {
            const action = pendingModeAction;
            pendingModeAction = null;
            motorRequestInFlight = true;
            sendControl(action.variable, action.value)
                .catch(error => console.error(`Robot mode request failed (${action.id}):`, error))
                .finally(() => {
                    motorRequestInFlight = false;
                    switchingMode = false;
                    pumpMotorRequests();
                });
        }
    }

    function queueCarCommand(command) {
        pendingCarCommand = command;
        pumpMotorRequests();
    }

    function stopRenewals() {
        if (renewalTimer !== null) {
            window.clearInterval(renewalTimer);
            renewalTimer = null;
        }
    }

    function postCarCommand(command) {
        if (window.robotInStandby && command !== 3) return;
        if (switchingMode && command !== 3) return;
        if (command === 3) {
            if (activeMotionCommand === null && currentCommand === null) return;
            stopRenewals();
            activeMotionCommand = null;
            if (currentCommand === 3) return;
            currentCommand = 3;
            queueCarCommand(3);
            return;
        }

        if (command === currentCommand) return;
        currentCommand = command;
        activeMotionCommand = command;
        if (renewalTimer === null) {
            renewalTimer = window.setInterval(() => {
                if (activeMotionCommand !== null && !window.robotInStandby && !switchingMode) {
                    queueCarCommand(activeMotionCommand);
                }
            }, MOVEMENT_RENEW_INTERVAL_MS);
        }
        queueCarCommand(command);
    }

    function getKeyboardCommand() {
        const vertical = (pressedKeys.has('w') ? 1 : 0) - (pressedKeys.has('s') ? 1 : 0);
        const horizontal = (pressedKeys.has('d') ? 1 : 0) - (pressedKeys.has('a') ? 1 : 0);

        if (pressedKeys.has('q')) return 15;
        if (pressedKeys.has('e')) return 10;
        if (vertical > 0 && horizontal < 0) return 6;
        if (vertical > 0 && horizontal > 0) return 7;
        if (vertical < 0 && horizontal < 0) return 8;
        if (vertical < 0 && horizontal > 0) return 9;
        if (vertical > 0) return 1;
        if (vertical < 0) return 5;
        if (horizontal < 0) return 4;
        if (horizontal > 0) return 2;
        return 3;
    }

    function updateMovement() {
        if (window.robotInStandby) return;
        postCarCommand(activePointerCommand ?? getKeyboardCommand());
    }

    Object.entries(CAR_COMMANDS).forEach(([id, command]) => {
        const button = document.getElementById(id);
        if (!button) return;
        button.style.touchAction = 'none';

        button.addEventListener('pointerdown', event => {
            event.preventDefault();
            if (window.robotInStandby) return;
            button.setPointerCapture(event.pointerId);
            pointerCommands.set(event.pointerId, command);
            activePointerCommand = command;
            updateMovement();
        });

        const releasePointer = event => {
            if (!pointerCommands.delete(event.pointerId)) return;
            const activeCommands = Array.from(pointerCommands.values());
            activePointerCommand = activeCommands.length
                ? activeCommands[activeCommands.length - 1]
                : null;
            updateMovement();
        };
        button.addEventListener('pointerup', releasePointer);
        button.addEventListener('pointercancel', releasePointer);
        button.addEventListener('lostpointercapture', releasePointer);
    });

    const modelCommands = [
        ['model1', 'car', 11],
        ['model2', 'model', 2],
        ['model3', 'model', 3],
        ['model4', 'model', 4]
    ];
    modelCommands.forEach(([id, variable, value]) => {
        document.getElementById(id)?.addEventListener('click', () => {
            if (window.robotInStandby) return;
            stopRenewals();
            activeMotionCommand = null;
            activePointerCommand = null;
            pointerCommands.clear();
            pressedKeys.clear();
            currentCommand = null;
            switchingMode = true;
            pendingCarCommand = 3;
            pendingModeAction = { id, variable, value };
            pumpMotorRequests();
        });
    });

    function isTextInput(target) {
        return target instanceof HTMLElement &&
            (target.isContentEditable || /^(INPUT|TEXTAREA|SELECT)$/.test(target.tagName));
    }

    document.addEventListener('keydown', event => {
        const key = event.key.toLowerCase();
        if (!keyToDirection.has(key) || isTextInput(event.target)) return;
        event.preventDefault();
        if (!pressedKeys.has(key)) {
            pressedKeys.add(key);
            updateMovement();
        }
    });

    document.addEventListener('keyup', event => {
        const key = event.key.toLowerCase();
        if (!pressedKeys.delete(key)) return;
        event.preventDefault();
        updateMovement();
    });

    function stopMovement() {
        pressedKeys.clear();
        pointerCommands.clear();
        activePointerCommand = null;
        updateMovement();
    }

    window.addEventListener('robotstandbychange', () => {
        stopRenewals();
        pressedKeys.clear();
        pointerCommands.clear();
        activePointerCommand = null;
        activeMotionCommand = null;
        pendingCarCommand = null;
        pendingModeAction = null;
        switchingMode = false;
        currentCommand = null;
    });
    window.addEventListener('blur', stopMovement);
    document.addEventListener('visibilitychange', () => {
        if (document.hidden) stopMovement();
    });

    const servo = document.getElementById('servo');
    const speed = document.getElementById('speed');
    for (const input of [servo, speed]) {
        if (!input) continue;
        const output = document.getElementById(`${input.id}Value`);
        if (output) output.textContent = input.value;
        input.addEventListener('input', () => {
            if (output) output.textContent = input.value;
        });
        input.addEventListener('change', () => {
            sendControl(input.id, input.value).catch(error => {
                console.error(`Motor setting request failed (${input.id}):`, error);
            });
        });
    }

    servo?.addEventListener('wheel', event => {
        event.preventDefault();
        const direction = event.deltaY < 0 ? 1 : -1;
        const currentValue = Number(servo.value);
        const nextValue = Math.max(Number(servo.min), Math.min(Number(servo.max), currentValue + direction));
        if (nextValue !== currentValue) {
            servo.value = nextValue;
            servo.dispatchEvent(new Event('input', { bubbles: true }));
            servo.dispatchEvent(new Event('change', { bubbles: true }));
        }
    }, { passive: false });
}
