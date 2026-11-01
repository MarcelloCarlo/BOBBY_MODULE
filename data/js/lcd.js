export function initLcd() {
    const mode = document.getElementById('lcd-mode');
    const textControls = document.getElementById('lcd-text-controls');
    const textHelp = document.getElementById('lcd-text-help');
    const textInput = document.getElementById('lcd-text');
    const sendText = document.getElementById('lcd-send-text');
    const status = document.getElementById('lcd-status');

    async function sendLcdRequest(variable, value) {
        const query = new URLSearchParams({ var: variable, val: value });
        const response = await fetch(`${document.location.origin}/control?${query}`);
        if (!response.ok) throw new Error(`LCD request failed (HTTP ${response.status}).`);
    }

    function setTextVisibility(visible) {
        textControls.hidden = !visible;
        textHelp.hidden = !visible;
    }

    sendLcdRequest('lcd', mode.value).catch(error => {
        status.textContent = error.message;
    });

    mode.addEventListener('change', async function () {
        setTextVisibility(this.value === 'text');
        status.textContent = 'Sending LCD mode...';
        try {
            await sendLcdRequest('lcd', this.value);
            status.textContent = 'LCD mode command sent';
        } catch (error) {
            status.textContent = error.message;
        }
    });

    sendText.addEventListener('click', async function () {
        status.textContent = 'Sending text...';
        try {
            const displayText = textInput.value
                .replace(/\u00a0/g, ' ')
                .replace(/[\u2018\u2019\u201a\u201b]/g, "'")
                .replace(/[\u201c\u201d\u201e\u201f\u00ab\u00bb]/g, '"')
                .replace(/[\u2010-\u2015\u2212]/g, '-')
                .replace(/\u2026/g, '...')
                .replace(/\u2022/g, '*')
                .slice(0, 32);
            await sendLcdRequest('lcdtext', displayText);
            status.textContent = 'Text command sent';
        } catch (error) {
            status.textContent = error.message;
        }
    });
}
