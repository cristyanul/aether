let lastEvents = [];
let lastDrones = [];
let lastCells = [];
let specHistory = [];
let userPos = null;
let closed = false;   // the device has left: nothing more to ask it

// Text from radio, UART or another node: safe in HTML and XML text and attributes.
function esc(s) {
    return String(s ?? '')
        .replace(/[\u0000-\u001f\u007f-\u009f\ufffe\uffff]/g, '')
        .replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c]);
}

// Text is quoted, and a spreadsheet must not read it as a formula. Numbers pass unchanged.
function csvCell(v) {
    if (typeof v !== 'string') return v;
    const t = v.replace(/[\u0000-\u001f\u007f-\u009f]/g, '');
    return '"' + (/^[=+\-@]/.test(t) ? "'" : '') + t.replace(/"/g, '""') + '"';
}

// Jam band mask: 1 Wi-Fi, 2 802.15.4, 4 SDR (jam_core.h).
function jamBand(mask) {
    return ['Wi-Fi flood or deauth', '802.15.4', 'SDR'].filter((_, i) => mask & (1 << i)).join(' + ') || 'unknown';
}

const ALERT_STATES = {
    idle: 'None', queued: 'Queued', waiting: 'Waiting for your Wi-Fi to come into range',
    sent: 'Sent', failed: 'Failed', no_memory: 'Not enough memory to send right now',
    no_join: 'Could not join your Wi-Fi: check the password, or a fake network with the same name is near.'
};

const COMPANION_STATES = {
    off: 'Off', no_phone: 'No phone paired', advertising: 'Advertising', connected: 'Phone connected',
    failed: 'Could not start, see the log'
};

// Pairing happens while the page is closed, so the page tells afterwards how it went.
const PAIR_ENDS = {
    paired: 'a phone was paired', timeout: 'the time was over', pins: 'too many failed attempts',
    unsaved: 'failed, the phone could not be saved', stopped: 'stopped before a phone paired'
};

function pairEnd(st) {
    if (!PAIR_ENDS[st.pair_end]) return '';
    const min = Math.floor(st.pair_end_s / 60);
    return 'Last pairing: ' + PAIR_ENDS[st.pair_end] + ' (' + (min ? min + ' min ago' : 'just now') + ').';
}

// What the test alert does on each path.
const TEST_WEBHOOK = {
    queued: 'Webhook: queued, sent after this page is closed.',
    off: 'Webhook: off or not set up.'
};
const TEST_PHONE = {
    connected: 'Phone: connected, it gets the alert if it is subscribed.',
    away: 'Phone: paired but not connected. It gets the alert when it is back, unless Aether restarts or four newer alerts come first.',
    none: 'Phone: none paired.',
    off: 'Phone companion: off.'
};

async function companionPost(path) {
    const note = document.getElementById('companion-note');
    try {
        const res = await fetch('/api/companion/' + path, { method: 'POST' });
        const r = await res.json().catch(() => null);
        if (res.ok) return r || {};
        note.textContent = r?.status || 'Error ' + res.status;
    } catch (e) {
        note.textContent = 'Offline \u2014 could not reach Aether.';
    }
    return null;
}

async function pairPhone() {
    const r = await companionPost('pair');
    if (!r) return;
    document.getElementById('companion-note').textContent = '';
    // A line of its own: no other note may overwrite the PIN while pairing is armed.
    document.getElementById('companion-pin').textContent =
        'PIN: ' + r.companion_pin + '. Close this page, then pair within 5 minutes.';
}

async function forgetPhones() {
    if (!confirm('Remove all paired phones? They must pair again.')) return;
    if (!await companionPost('forget')) return;
    document.getElementById('companion-phones').textContent = 0;
    document.getElementById('companion-note').textContent =
        'All phones removed. Also remove Aether in the Bluetooth settings of the phone.';
}

// The device never returns the password: the field only says whether one is stored.
function showStaPassword(set) {
    const el = document.getElementById('sta_pass');
    el.value = '';
    el.placeholder = set ? 'leave blank to keep current' : '8 to 63 characters';
}

async function sendTestAlert() {
    const note = document.getElementById('alert-test-status');
    try {
        const res = await fetch('/api/alert/test', { method: 'POST' });
        const r = await res.json().catch(() => null);
        note.textContent = res.ok
            ? TEST_WEBHOOK[r.webhook] + ' ' + TEST_PHONE[r.phone]
            : (r?.status || 'Error ' + res.status);
    } catch (e) {
        note.textContent = 'Offline \u2014 could not reach Aether.';
    }
}

function ago(s) {
    return s < 60 ? 'just now' : Math.floor(s / 60) + ' min ago';
}

let lastTests = {};   // state of the two radio tests, for the waiting time

// A self-test or ping: asked for here, run after the page is closed (web_core.h).
function testText(t, ping, linkUp) {
    if (!t || t.state === 'none') return '—';
    if (t.state === 'asked') return 'Runs when you close this page';
    if (t.state === 'running') return 'Running…';
    const at = ' at ' + t.rssi + ' dBm';
    let s;
    if (t.blocked) s = 'Not run: transmitting was switched off when its turn came.';
    else if (t.cut) s = 'Stopped: the page was opened before the test had finished.';
    else if (ping && t.heard) s = 'Good: the C6 heard the ping of the S3' + at + '.';
    else if (t.heard === 3) s = 'Passed: both radios work. The C6 heard both kinds of test frame' + at + '.';
    else if (t.heard) {
        s = 'Partly: the C6 heard only the ' + (t.heard === 1 ? 'pilot' : 'drone ID') +
            ' frames' + at + '. Try again, with nothing between the two antennas.';
    } else if (t.sent) s = 'Failed: the S3 says it sent, the C6 heard nothing. Check both antennas and try again.';
    else if (linkUp) s = 'Failed: the S3 is connected, but its radio did not start the test. Try again.';
    else s = 'Failed: no answer from the S3. Check the cable and the power of the S3.';
    return s + ' (' + ago(t.age_s) + ')';
}

// The walk recording, from /api/status.
let walkArmed = false;
let walkError = '';   // stays until the next button press: the status poll must not wipe it
function showWalk(st) {
    walkArmed = !!st.walk_armed;
    const bytes = st.walk_bytes || 0;
    document.getElementById('btn-walk').textContent = walkArmed ? 'Cancel recording' : 'Record next walk';
    document.getElementById('walk-download').style.display = bytes ? '' : 'none';
    document.getElementById('btn-walk-delete').style.display = bytes ? '' : 'none';
    document.getElementById('walk-state').textContent = [
        walkError,
        walkArmed ? 'Recording starts when you close this page, after any radio test.' : '',
        bytes ? 'Stored: ' + Math.ceil(bytes / 1024) + ' KB of 384 KB.' : 'No recording stored.',
        st.walk_end === 'full' ? 'It ended early: the space was full.' : '',
        st.walk_end === 'error' ? 'It ended early: the flash could not be written.' : '',
        st.walk_end === 'memory' ? 'The last recording did not start: not enough memory.' : '',
        st.walk_dropped ? st.walk_dropped + ' records were lost while the flash was busy.' : ''
    ].filter(Boolean).join(' ');
}

async function walkPost(body) {
    walkError = '';
    try {
        const res = await fetch('/api/walk', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify(body)
        });
        if (!res.ok) throw new Error((await res.json().catch(() => null))?.status || 'Error ' + res.status);
        await fetchStatus();
        // The delete button is gone now: the focus must not be lost with it.
        if (body.delete) document.getElementById('btn-walk').focus();
    } catch (e) {
        walkError = e.message;
        document.getElementById('walk-state').textContent = walkError;
    }
}

function deleteWalk() {
    if (confirm('Delete the recording? This cannot be undone.')) walkPost({ delete: true });
}

function syncDeviceClock() {
    fetch('/api/time', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ epoch_s: Math.floor(Date.now() / 1000) })
    }).catch(() => {});
}

function connectWs() {
    if (closed) return;
    try {
        const proto = location.protocol === 'https:' ? 'wss://' : 'ws://';
        const ws = new WebSocket(proto + location.host + '/api/ws');
        ws.onmessage = (ev) => {
            try {
                const m = JSON.parse(ev.data);
                if (m.type === 'tick') {
                    drawSparkline(m.spec);   // null clears the bars at once
                    drawWaterfall(m.spec);
                }
            } catch (e) { /* ignore malformed frame */ }
        };
        ws.onclose = () => setTimeout(connectWs, 5000);
        ws.onerror = () => ws.close();
    } catch (e) { /* WS unsupported; REST polling remains active */ }
}

document.addEventListener('DOMContentLoaded', () => {
    // Sync browser wall-clock time so current-boot forensic events show HH:MM:SS.
    syncDeviceClock();
    connectWs();
    // Optional browser geolocation to center the offline airspace canvas map.
    if (navigator.geolocation) {
        navigator.geolocation.getCurrentPosition(pos => {
            userPos = { lat: pos.coords.latitude, lon: pos.coords.longitude };
        }, () => {}, { maximumAge: 60000, timeout: 4000 });
    }
    // Serialized polling so only ONE HTTP request hits the C6's single-threaded
    // httpd worker at a time (prevents socket exhaustion / partial loads).
    (async function pollLoop() {
        await fetchConfig();
        let tick = 0;
        while (!closed) {
            await fetchStatus();
            await fetchRadar();
            await fetchWorld();
            if (tick % 2 === 0) await fetchSentinel();
            if (tick % 3 === 0) {
                await fetchNear();
                await fetchEvents();
                await fetchThreatLog();
                await fetchJamLog();
            }
            tick++;
            await new Promise(r => setTimeout(r, 2000));
        }
    })();
    document.querySelectorAll('.posture-btn').forEach(btn => {
        btn.addEventListener('click', () => setPosture(parseInt(btn.dataset.posture, 10)));
    });
    document.getElementById('btn-sent-scan')?.addEventListener('click', () => sendSentinelCmd('SCAN_LTE'));
    document.getElementById('btn-sent-spec')?.addEventListener('click', () => sendSentinelCmd('SCAN_SPEC'));
    document.getElementById('btn-sent-safe')?.addEventListener('click', () => sendSentinelCmd('SAFE'));
    document.getElementById('btn-sent-bistatic').addEventListener('click', () => sendSentinelCmd('BISTATIC'));
    document.getElementById('btn-sent-selftest').addEventListener('click', () => sendSentinelCmd('SELFTEST'));
    document.getElementById('btn-walk').addEventListener('click', () => walkPost({ on: !walkArmed }));
    document.getElementById('btn-walk-delete').addEventListener('click', deleteWalk);
    document.getElementById('btn-log-csv')?.addEventListener('click', downloadLogCsv);
    document.getElementById('btn-events-csv')?.addEventListener('click', downloadEventsCsv);
    document.getElementById('btn-export-geojson')?.addEventListener('click', exportGeoJson);
    document.getElementById('btn-export-kml')?.addEventListener('click', exportKml);
    document.getElementById('btn-export-wigle')?.addEventListener('click', exportWigleCsv);
    document.getElementById('btn-export-cot')?.addEventListener('click', exportTakCot);
    document.getElementById('btn-safe').addEventListener('click', async () => {
        await fetch('/api/safe', { method: 'POST' });
        await fetchStatus();   // the button shows what the device says it is learning
    });
    document.getElementById('btn-close').addEventListener('click', closePage);
    document.getElementById('btn-alert-test').addEventListener('click', sendTestAlert);
    // maxlength counts characters, the device counts bytes.
    document.getElementById('sta_ssid').addEventListener('input', e => e.target.setCustomValidity(
        new TextEncoder().encode(e.target.value).length > 32 ? 'The network name is longer than 32 bytes' : ''));
    document.getElementById('btn-pair').addEventListener('click', pairPhone);
    document.getElementById('btn-seek-off').addEventListener('click', () => askSeek('/api/find', { on: false }));
    document.getElementById('btn-forget').addEventListener('click', forgetPhones);

    document.getElementById('config-form').addEventListener('submit', async (e) => {
        e.preventDefault();
        const payload = {
            ble_enabled: document.getElementById('ble_enabled').checked,
            ieee154_enabled: document.getElementById('ieee154_enabled').checked,
            wifi_enabled: document.getElementById('wifi_enabled').checked,
            profiles_enabled: document.getElementById('profiles_enabled').checked,
            swarm_enabled: document.getElementById('swarm_enabled').checked,
            thread_enabled: document.getElementById('thread_enabled').checked,
            awdl_enabled: document.getElementById('awdl_enabled').checked,
            jam_detect_enabled: document.getElementById('jam_detect_enabled').checked,
            sentinel_enabled: document.getElementById('sentinel_enabled').checked,
            s3_ism_tx_enabled: document.getElementById('s3_ism_tx_enabled')?.checked !== false,
            airtime_adaptive: document.getElementById('airtime_adaptive').checked,
            companion_ble_enabled: document.getElementById('companion_ble_enabled')?.checked || false,
            sentry_mode: document.getElementById('sentry_mode')?.checked || false,
            recorder_alert: parseInt(document.getElementById('recorder_alert').value, 10),
            ble_adv_ms: parseInt(document.getElementById('ble_adv_ms').value),
            ble_name_prob: parseInt(document.getElementById('ble_name_prob').value),
            ble_mfg_prob: parseInt(document.getElementById('ble_mfg_prob').value),
            ble_refresh_ms: parseInt(document.getElementById('ble_refresh_ms').value),
            ieee154_chan_mask: parseInt(document.getElementById('ieee154_chan_mask').value),
            ieee154_beacon_ms: parseInt(document.getElementById('ieee154_beacon_ms').value),
            wifi_interval_ms: parseInt(document.getElementById('wifi_interval_ms').value),
            alert_enabled: document.getElementById('alert_enabled').checked,
            alert_webhook: document.getElementById('alert_webhook').value,
            sta_ssid: document.getElementById('sta_ssid').value,
            sta_pass: document.getElementById('sta_pass').value,
            softap_ssid: document.getElementById('softap_ssid').value,
            softap_pass: document.getElementById('softap_pass').value,
            swarm_key: document.getElementById('swarm_key').value,
            lte_region: parseInt(document.getElementById('lte_region')?.value || '0', 10)
        };
        const btn = document.querySelector('.btn.primary');
        const origText = btn.innerText;
        const note = document.getElementById('config-status');
        note.textContent = '';
        btn.innerText = 'Saving...';
        
        try {
            const res = await fetch('/api/config', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(payload)
            });
            if (res.ok) {
                showStaPassword(payload.sta_ssid !== '');
                btn.innerText = 'Saved!';
                setTimeout(() => btn.innerText = origText, 2000);
            } else {
                const err = await res.json().catch(() => null);
                note.textContent = err?.status || 'Error ' + res.status;
                btn.innerText = origText;
            }
        } catch (err) {
            alert('Failed to save config');
            btn.innerText = origText;
        }
    });

    document.getElementById('btn-reboot').addEventListener('click', async () => {
        if (confirm("Reboot the device? The UI will go offline.")) {
            await fetch('/api/reboot', {method: 'POST'});
            document.getElementById('conn-status').className = 'status-badge offline';
            document.getElementById('conn-status').innerText = 'Rebooting...';
        }
    });

    document.getElementById('btn-ota').addEventListener('click', () => {
        const file = document.getElementById('fw-file').files[0];
        const status = document.getElementById('ota-status');
        if (!file) {
            status.innerText = 'Pick a .bin file first.';
            return;
        }
        if (!confirm('Flash ' + file.name + ' and reboot into it?')) return;
        const btn = document.getElementById('btn-ota');
        btn.disabled = true;
        holdClose(true);   // closing would cut the upload

        // XMLHttpRequest (not fetch) so we get real upload-progress events.
        const xhr = new XMLHttpRequest();
        xhr.open('POST', '/api/ota');
        xhr.upload.onprogress = (e) => {
            if (e.lengthComputable) {
                const pct = Math.round((e.loaded / e.total) * 100);
                status.innerText = 'Uploading... ' + pct + '% (' + (e.loaded / 1024).toFixed(0) + ' KB)';
            }
        };
        xhr.onload = () => {
            let text = xhr.responseText;
            try { text = JSON.parse(text).status || text; } catch (e) { /* plain text */ }
            status.innerText = text || (xhr.status === 200 ? 'Done.' : 'Error ' + xhr.status);
            btn.disabled = false;
            holdClose(false);
        };
        const started = Date.now();
        let sent = false;
        xhr.upload.onload = () => { sent = true; };
        xhr.onerror = () => {
            // The device gives an upload 180 s; its answer can be lost when it closes mid-upload. A file
            // that was sent in full may well be installed.
            status.innerText = !sent && Date.now() - started >= 180000
                ? 'The upload was too slow. Move closer to Aether and try again; the old version is still installed.'
                : 'Connection lost before the device answered. Wait a minute, press BOOT on Aether to open this page again, reconnect, and check the version below.';
            btn.disabled = false;
            holdClose(false);
        };
        status.innerText = 'Uploading ' + file.name + ' (' + (file.size / 1024).toFixed(0) + ' KB)...';
        xhr.send(file);
    });
});

function holdClose(on) {
    const btn = document.getElementById('btn-close');
    btn.disabled = on;
    btn.textContent = on ? 'Wait for the update to finish' : 'Close and resume sensing';
}

async function closePage() {
    const btn = document.getElementById('btn-close');
    const text = document.getElementById('paused-text');
    btn.disabled = true;
    text.textContent = 'Closing...';
    try {
        const res = await fetch('/api/close', { method: 'POST' });
        if (!res.ok) throw new Error(res.status);
    } catch (e) {
        text.textContent = 'No answer from Aether. If it has not left this page, press BOOT on the device.';
        btn.disabled = false;
        return;
    }
    closed = true;
    text.textContent = 'Closed. Press BOOT on the device to open this page again, then reload it.';
    text.focus();   // the focused button is about to go
    btn.style.display = 'none';
    document.getElementById('conn-status').className = 'status-badge offline';
    document.getElementById('conn-status').innerText = 'Closed';
}

// Learning as the device reports it. Devices and the radio level are learned only while Aether senses, so
// their windows stand still here; towers come from the S3, which keeps scanning.
function showLearning(st) {
    const left = st.learn_s || 0;
    const time = Math.floor(left / 60) + ':' + String(left % 60).padStart(2, '0');
    document.getElementById('safe-note').textContent = [
        !left ? '' : (st.learn_keep
            ? 'Learning devices after "I\'m safe", ' + time + ' left. Devices with a fixed address are stored, others are trusted until Aether restarts.'
            : 'Learning devices after start-up, ' + time + ' left: trusted for this session only.') +
            ' Device learning continues when you close this page.',
        // Without the S3 the tower window cannot close, and "I'm safe" opens none.
        st.learn_towers && st.sentinel_connected ? 'Learning towers, waiting for the first full scan.' : '',
        st.learn_jam ? 'The normal radio level is still being learned; this continues when you close this page.' : '',
        st.sentinel_connected ? '' : 'S3 not connected: "I\'m safe" learns no towers.'
    ].filter(Boolean).join(' ');
}

async function fetchConfig() {
    try {
        const res = await fetch('/api/config');
        const cfg = await res.json();
        document.getElementById('ble_enabled').checked = cfg.ble_enabled;
        document.getElementById('ieee154_enabled').checked = cfg.ieee154_enabled;
        document.getElementById('wifi_enabled').checked = cfg.wifi_enabled;
        document.getElementById('profiles_enabled').checked = cfg.profiles_enabled;
        document.getElementById('swarm_enabled').checked = cfg.swarm_enabled;
        document.getElementById('thread_enabled').checked = cfg.thread_enabled;
        document.getElementById('awdl_enabled').checked = cfg.awdl_enabled;
        document.getElementById('jam_detect_enabled').checked = cfg.jam_detect_enabled;
        document.getElementById('sentinel_enabled').checked = cfg.sentinel_enabled !== false;
        const s3tx = document.getElementById('s3_ism_tx_enabled');
        if (s3tx) s3tx.checked = cfg.s3_ism_tx_enabled !== false;
        document.getElementById('airtime_adaptive').checked = cfg.airtime_adaptive !== false;
        const cb = document.getElementById('companion_ble_enabled');
        if (cb) cb.checked = !!cfg.companion_ble_enabled;
        document.getElementById('recorder_alert').value = String(cfg.recorder_alert ?? 1);
        const sm = document.getElementById('sentry_mode');
        if (sm) sm.checked = !!cfg.sentry_mode;
        document.getElementById('alert_enabled').checked = cfg.alert_enabled;
        document.getElementById('alert_webhook').value = cfg.alert_webhook || '';
        document.getElementById('sta_ssid').value = cfg.sta_ssid || '';
        showStaPassword(cfg.sta_pass_set);

        document.getElementById('ble_adv_ms').value = cfg.ble_adv_ms;
        document.getElementById('ble_name_prob').value = cfg.ble_name_prob;
        document.getElementById('ble_mfg_prob').value = cfg.ble_mfg_prob;
        document.getElementById('ble_refresh_ms').value = cfg.ble_refresh_ms;
        document.getElementById('ieee154_chan_mask').value = cfg.ieee154_chan_mask;
        document.getElementById('ieee154_beacon_ms').value = cfg.ieee154_beacon_ms;
        document.getElementById('wifi_interval_ms').value = cfg.wifi_interval_ms;
        document.getElementById('softap_ssid').value = cfg.softap_ssid;
        document.getElementById('softap_pass').value = cfg.softap_pass;
        document.getElementById('swarm_key').value = '';   // never returned by the device (redacted)
        const lr = document.getElementById('lte_region');
        if (lr) lr.value = String(cfg.lte_region || 0);
        applyCaps(cfg.caps || {});
    } catch (e) {
        console.error(e);
    }
}

// Grey out and annotate controls the running chip's radios can't support, using
// the capability map the device reports in /api/config. "Show, disabled, with
// reason" — honest about the hardware.
function applyCaps(caps) {
    const chip = caps.chip || 'this chip';
    const gate154 = !!caps.ieee154;
    ['ieee154_enabled', 'thread_enabled',
     'ieee154_chan_mask', 'ieee154_beacon_ms'].forEach(function (id) {
        gateControl(id, gate154, chip);
    });
    // A board with one advertising instance has no companion.
    gateControl('companion_ble_enabled', !!caps.companion, chip);
    document.getElementById('companion-box').style.display = caps.companion ? '' : 'none';
}

function gateControl(id, supported, chip) {
    const el = document.getElementById(id);
    if (!el) return;
    el.disabled = !supported;
    const row = el.closest('.control-group') || el.closest('.input-group') || el.parentElement;
    if (row) row.classList.toggle('unsupported', !supported);
    const noteId = id + '-cap-note';
    let note = document.getElementById(noteId);
    if (!supported && !note && row) {
        note = document.createElement('span');
        note.id = noteId;
        note.className = 'cap-note';
        note.textContent = 'not supported on ' + chip;
        row.appendChild(note);
    } else if (supported && note) {
        note.remove();
    }
}

async function fetchStatus() {
    try {
        const res = await fetch('/api/status');
        const st = await res.json();
        if (closed) return;
        document.getElementById('stat-uptime').innerText = st.uptime + 's';
        document.getElementById('stat-heap').innerText = (st.free_heap / 1024).toFixed(1) + ' KB';
        document.getElementById('stat-ble').innerText = (st.ble_rate ?? 0) + '/s';
        document.getElementById('stat-154').innerText = (st.ieee154_rate ?? 0) + '/s';
        document.getElementById('stat-thread').innerText = (st.thread_rate ?? 0) + '/s';
        document.getElementById('stat-wifi').innerText = (st.wifi_rate ?? 0) + '/s';
        document.getElementById('stat-awdl').innerText = (st.awdl_rate ?? 0) + '/s';
        const airEl = document.getElementById('stat-airtime');
        if (airEl) airEl.innerText = st.airtime_mode || 'normal';
        const swEl = document.getElementById('stat-swarm-intel');
        if (swEl) swEl.innerText = st.swarm_intel || 0;
        if (typeof st.posture === 'number') highlightPosture(st.posture);
        const badge = document.getElementById('threat-badge');
        const n = st.threats || 0;
        badge.textContent = n;
        badge.className = n > 0 ? 'badge-alert' : 'badge-zero';
        // Nothing is judged while the page is served: only what was up when it opened.
        const jamEl = document.getElementById('jam-status');
        jamEl.textContent = st.jam_at_open ? 'Jamming was detected when this page was opened'
            : st.jam_on ? 'Paused' : 'Off';
        jamEl.className = st.jam_at_open ? 'jam-status-alert' : '';
        showLearning(st);
        showWalk(st);
        document.getElementById('seek-note').textContent = seekError || seekText(st);
        document.getElementById('btn-seek-off').hidden = !(st.find?.state === 1 || st.ring === 'asked');
        document.getElementById('alert-state').textContent = ALERT_STATES[st.alert_state] || 'None';
        document.getElementById('companion-state').textContent = COMPANION_STATES[st.companion_state] || 'Off';
        document.getElementById('companion-phones').textContent = st.companion_phones || 0;
        document.getElementById('companion-pair-end').textContent = pairEnd(st);
        const warn = document.getElementById('swarm-key-warning');
        if (warn) warn.style.display = st.swarm_default_key ? '' : 'none';
        const apWarn = document.getElementById('ap-open-warning');
        if (apWarn) apWarn.style.display = st.ap_open ? '' : 'none';
        if (st.version) document.getElementById('fw-version').textContent = st.version;
        document.getElementById('conn-status').className = 'status-badge';
        document.getElementById('conn-status').innerText = 'Connected';
    } catch (e) {
        if (closed) return;
        document.getElementById('conn-status').className = 'status-badge offline';
        document.getElementById('conn-status').innerText = 'Disconnected';
    }
}

const SVG_NS = 'http://www.w3.org/2000/svg';

function fmtMac(hex) {
    return (hex.match(/.{2}/g) || []).join(':').toUpperCase();
}
function rssiToRadius(rssi) {                  // -40 (close) -> 15, -90 (far) -> 88
    const v = Math.max(-90, Math.min(-40, rssi));
    return 15 + ((-40 - v) / 50) * 73;
}
function idToAngle(hex) {                       // stable, decorative (no real bearing)
    let h = 0;
    for (let i = 0; i < hex.length; i++) h = (h * 31 + hex.charCodeAt(i)) & 0xffff;
    return (h % 360) * Math.PI / 180;
}
// Build the static radar chrome (rings, sweep, center) exactly once, so the
// sweep animates continuously and isn't restarted on every poll.
function ensureRadarChrome(svg) {
    if (svg.querySelector('.radar-ring')) return;
    [88, 63, 38].forEach(r => {
        const c = document.createElementNS(SVG_NS, 'circle');
        c.setAttribute('cx', 100); c.setAttribute('cy', 100); c.setAttribute('r', r);
        c.setAttribute('class', 'radar-ring');
        svg.appendChild(c);
    });
    const sweep = document.createElementNS(SVG_NS, 'line');
    sweep.setAttribute('x1', 100); sweep.setAttribute('y1', 100);
    sweep.setAttribute('x2', 100); sweep.setAttribute('y2', 12);
    sweep.setAttribute('class', 'radar-sweep');
    svg.appendChild(sweep);
    const you = document.createElementNS(SVG_NS, 'circle');
    you.setAttribute('cx', 100); you.setAttribute('cy', 100); you.setAttribute('r', 3);
    you.setAttribute('class', 'radar-you');
    svg.appendChild(you);
}
function drawRadar(devices) {
    const svg = document.getElementById('radar');
    ensureRadarChrome(svg);
    // Update blips in place (keyed by id) so they glide via CSS transition and
    // the persistent sweep/chrome keeps animating.
    const seen = {};
    devices.forEach(d => {
        seen[d.id] = true;
        const rad = rssiToRadius(d.rssi), ang = idToAngle(d.id);
        const cx = (100 + rad * Math.cos(ang)).toFixed(1);
        const cy = (100 + rad * Math.sin(ang)).toFixed(1);
        let b = svg.querySelector('.blip[data-id="' + d.id + '"]');
        if (!b) {
            b = document.createElementNS(SVG_NS, 'circle');
            b.setAttribute('data-id', d.id);
            b.setAttribute('r', 5);
            b.appendChild(document.createElementNS(SVG_NS, 'title'));
            b.addEventListener('click', () => showBlip(b._dev));
            svg.appendChild(b);
        }
        b._dev = d;
        b.setAttribute('cx', cx);
        b.setAttribute('cy', cy);
        b.setAttribute('class', 'blip ' +
            (d.cat === 'threat' ? 'blip-threat' : d.cat === 'peer' ? 'blip-peer' : 'blip-trusted'));
        b.firstChild.textContent = fmtMac(d.id) + ' · ' + d.rssi + ' dBm';
    });
    // Drop blips for devices that are no longer present.
    svg.querySelectorAll('.blip').forEach(b => { if (!seen[b.getAttribute('data-id')]) b.remove(); });
}
// Why a device is on the radar, in words.
function whyText(d) {
    if (d.cat === 'peer') return 'Maybe: another Aether reported it.';
    if (d.cat !== 'threat') return 'You trust it.';
    return ['May be following you', 'Likely following you', 'Very likely following you'][d.sure] + ': ' + [
        'with you for ' + d.minutes + ' min',
        d.scenes ? 'stayed through ' + d.scenes + (d.scenes === 1 ? ' move' : ' moves') : 'another Aether reported it',
        d.away ? 'away from its owner' : '',
        d.trend > 0 ? 'was getting closer' : d.trend < 0 ? 'was getting farther away' : ''
    ].filter(Boolean).join(', ') + '.';
}
function showBlip(d) {
    const el = document.getElementById('blip-detail');
    const isPeer = d.cat === 'peer';
    const isThreat = d.cat === 'threat' || isPeer;
    el.style.display = 'block';
    // Coarse RSSI range estimate (no bearing — distance = signal strength only).
    const dist = (d.dist_dm != null) ? ' · ~' + (d.dist_dm / 10).toFixed(1) + ' m' : '';
    el.innerHTML = '<div class="bd-mac">' + fmtMac(d.id) + '</div>' +
        '<div class="bd-meta">' + d.rssi + ' dBm' + dist + ' · ' + esc(d.kind) + ' · ' + esc(d.radio.toUpperCase()) +
        '</div><div class="bd-meta">' + whyText(d) + '</div>';
    const btn = document.createElement('button');
    btn.className = 'btn' + (isThreat ? ' danger' : '');
    btn.textContent = isThreat ? 'Trust (ignore)' : 'Untrust';
    btn.onclick = () => setAllow(d.id, isThreat);   // threat/peer -> trust; trusted -> untrust
    el.appendChild(btn);
    if (!isPeer) el.appendChild(findButton(d.id, d.radio));   // a peer's report does not say on which radio
    if (d.ring) {
        const ring = document.createElement('button');
        ring.className = 'btn';
        ring.textContent = 'Make it ring';
        ring.onclick = () => askRing(d.id);
        el.appendChild(ring);
    }
}
function findButton(id, radio) {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'btn';
    b.textContent = 'Find it';
    b.onclick = () => askSeek('/api/find', { id: id, radio: radio });
    return b;
}
// What was heard before the page was opened: access points by signal, then the rest by how much they sent, so
// that a streaming camera comes first.
async function fetchNear() {
    try {
        const res = await fetch('/api/near');
        const devices = (await res.json()).devices || [];
        // Names are any bytes from the air, so they come as hex.
        const text = hex => new TextDecoder().decode(Uint8Array.from(hex.match(/../g) || [], b => parseInt(b, 16)));
        const label = d => esc(text(d.name)).trim() || '<code>' + fmtMac(d.id) + '</code>';
        const aps = devices.filter(d => d.ap).sort((a, b) => b.rssi - a.rssi);
        const rows = aps.concat(devices.filter(d => !d.ap).sort((a, b) => b.bytes - a.bytes));
        const network = d => {
            if (d.ap) return 'access point';
            if (d.radio === 'ble') return 'Bluetooth';
            const ap = aps.find(a => a.id === d.net);
            return ap ? label(ap) : /[^0]/.test(d.net) ? '<code>' + fmtMac(d.net) + '</code>' : 'not known';
        };
        document.getElementById('near-count').textContent = rows.length;
        const tbl = document.getElementById('near-table');
        tbl.innerHTML = '<tr><th>device</th><th>network</th><th>dBm</th><th>KB</th><th>heard</th><th></th></tr>' +
            (rows.length ? '' : '<tr><td colspan="6" style="color:#a1a1aa;">None heard.</td></tr>') +
            rows.map(d => '<tr><td>' + label(d) + '</td><td>' + network(d) + '</td><td>' + d.rssi + '</td><td>' +
                (d.bytes / 1024).toFixed(1) + '</td><td>' + d.age_s + ' s ago</td><td></td></tr>').join('');
        tbl.querySelectorAll('tr').forEach((tr, i) => {
            if (i && rows[i - 1]) tr.lastElementChild.appendChild(findButton(rows[i - 1].id, rows[i - 1].radio));
        });
    } catch (e) { /* offline */ }
}
async function askSeek(url, body) {
    let said = '';
    try {
        const res = await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify(body) });
        const r = await res.json().catch(() => null);
        if (!res.ok) said = r?.status ?? ('Error ' + res.status);
    } catch (e) {
        said = 'Offline — could not reach Aether.';
    }
    seekError = said;
    fetchStatus();
}
function askRing(id) {
    if (confirm('Ask this tag to play its sound once this page is closed?\n\nWhoever put it there may hear it too. ' +
        'If you do not feel safe, go to a public place or to the police first.\n\nAether connects to the tag for this, ' +
        'so it transmits, also in Silent.')) askSeek('/api/ring', { id: id });
}
let seekError = '';
const RING_TEXTS = {
    asked: 'Close this page: Aether then asks the tag to ring.',
    connecting: 'The tag is being asked to ring.', asking: 'The tag is being asked to ring.', playing: 'The tag is playing its sound.',
    done: 'The tag took the request to play its sound.',
    not_found: 'The tag did not answer: it is out of reach, or it has a new address. Find it on the radar again.',
    unsupported: 'This tag knows none of the ways Aether can ask.',
    refused: 'The tag refused: it does not play for others while its owner is near.',
    lost: 'The link to the tag ended before it said that it played.'
};
// What was asked for on this page and how the last search or ringing went.
function seekText(st) {
    const f = st.find || {}, out = [];
    if (f.state === 1) out.push('Close this page to find ' + fmtMac(f.id) + ': the light on Aether flashes white, faster the closer you are. ' +
        'Dim violet: not heard right now. Press BOOT to end.');
    if (f.state > 1) out.push('Search for ' + fmtMac(f.id) + ': ' + (f.heard
        ? 'strongest signal ' + f.best + ' dBm, last heard ' + ago(f.silent_s) + '.' : 'it was not heard.'));
    if (RING_TEXTS[st.ring]) out.push(RING_TEXTS[st.ring]);
    return out.join(' ');
}
const ALLOW_NOTES = {
    ok: '',
    session: 'This device changes its address. With the S3 connected, Aether tries to recognise it after a change, but it can lose trust. Trust always ends when Aether restarts.',
    full: 'The trusted list is full. Remove a device first.',
    'not saved': 'Could not save. The change lasts until Aether restarts.'
};
async function setAllow(id, on) {
    const note = document.getElementById('allow-note');
    try {
        const res = await fetch('/api/allow', { method: 'POST', headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ id: id, on: on }) });
        const r = await res.json().catch(() => null);
        note.textContent = ALLOW_NOTES[r?.status] ?? ('Error ' + res.status);
    } catch (e) {
        note.textContent = 'Offline — could not reach Aether.';
    }
    document.getElementById('blip-detail').style.display = 'none';
    fetchRadar();
}
async function fetchRadar() {
    try {
        const res = await fetch('/api/radar');
        const data = await res.json();
        const devices = data.devices || [];
        drawRadar(devices);
        const shown = devices.filter(d => d.cat === 'threat').length;
        const more = document.getElementById('radar-more');
        more.hidden = !(data.flagged > shown);
        more.textContent = more.hidden ? '' : data.flagged + ' devices are flagged. The radar shows ' + shown +
            ': trackers and other devices in turn, those that stayed with you longest first.';
        const rssiByMac = {};
        devices.forEach(d => { if (d.cat === 'trusted') rssiByMac[d.id] = d.rssi; });
        const trusted = data.trusted || [];
        const ul = document.getElementById('trusted-list');
        ul.innerHTML = '';
        trusted.forEach(id => {
            const li = document.createElement('li');
            const present = rssiByMac[id] !== undefined;
            const span = document.createElement('span');
            span.innerHTML = '<code>' + fmtMac(id) + '</code> <span class="meta">' +
                (present ? rssiByMac[id] + ' dBm' : 'out of range') + '</span>';
            const rm = document.createElement('button');
            rm.className = 'rm'; rm.textContent = '✕';
            rm.onclick = () => setAllow(id, false);
            li.appendChild(span); li.appendChild(rm);
            ul.appendChild(li);
        });
        document.getElementById('trusted-count').textContent = trusted.length;
        renderKindAlerts(data.kinds || []);
    } catch (e) { /* offline */ }
}

// Persistent threat journal (relative timestamps: boot counter + minutes-since-boot,
// since the device has no RTC).
let lastLog = [];
async function fetchThreatLog() {
    try {
        const res = await fetch('/api/threatlog');
        const data = await res.json();
        lastLog = data.log || [];
        document.getElementById('log-count').textContent = lastLog.length;
        const tbl = document.getElementById('log-table');
        if (!tbl) return;
        let html = '<tr><th>when</th><th>kind</th><th>MAC</th><th>dBm</th><th>min</th><th>sc</th></tr>';
        lastLog.forEach(e => {
            html += '<tr><td>b' + e.boot + '+' + e.uptime_min + 'm</td><td>' + esc(e.kind) +
                '</td><td><code>' + fmtMac(e.id) + '</code></td><td>' + e.rssi +
                '</td><td>' + e.minutes + '</td><td>' + e.scenes + '</td></tr>';
        });
        tbl.innerHTML = html;
    } catch (e) { /* offline */ }
}
// Jam episode journal (relative timestamps: boot counter + minutes-since-boot,
// since the device has no RTC).
async function fetchJamLog() {
    try {
        const res = await fetch('/api/jamlog');
        const data = await res.json();
        const log = data.log || [];
        document.getElementById('jam-log-count').textContent = log.length;
        const tbl = document.getElementById('jam-log-table');
        if (!tbl) return;
        let html = '<tr><th>when</th><th>band</th><th>intensity</th><th>dur</th></tr>';
        if (log.length === 0) {
            html += '<tr><td colspan="4" style="color:#a1a1aa;">No jamming episodes recorded.</td></tr>';
        }
        log.forEach(e => {
            const intensity = [];
            if (e.band & 6) intensity.push(e.peak + ' dBm');
            if (e.band & 1) intensity.push((e.rate ?? 0) + '/s');
            html += '<tr><td>b' + e.boot + '+' + e.uptime_min + 'm</td><td>' + jamBand(e.band) +
                '</td><td>' + intensity.join(' · ') + '</td><td>' + e.dur + 's</td></tr>';
        });
        tbl.innerHTML = html;
    } catch (e) { /* offline */ }
}

// Unified forensic timeline: jam episodes, confirmed followers, kind-level tracker
// alerts and boots, newest-first. Relative timestamps (boot counter + minutes).
async function fetchEvents() {
    try {
        const res = await fetch('/api/events');
        const data = await res.json();
        const log = data.log || [];
        lastEvents = log;
        document.getElementById('event-log-count').textContent = log.length;
        const tbl = document.getElementById('event-log-table');
        if (!tbl) return;
        let html = '<tr><th>when</th><th>event</th><th>detail</th></tr>';
        if (log.length === 0) {
            html += '<tr><td colspan="3" style="color:#a1a1aa;">No events recorded.</td></tr>';
        }
        [['drone', 'drone sightings'], ['rogue_ap', 'fake access points'], ['recorder', 'recording devices']].forEach(([kind, what]) => {
            const n = Number(data.dropped?.[kind]) || 0;
            if (n) html += '<tr><td colspan="3">' + n + ' more ' + what + ' were not logged (too many at once)</td></tr>';
        });
        const missed = Number(data.dropped?.follower) || 0;
        if (missed) html += '<tr><td colspan="3">' + missed + ' devices were flagged as followers since the last start, ' +
            'but stopped being flagged before their turn in this list (too many at once)</td></tr>';
        log.forEach(e => {
            let label = e.kind, detail = '';
            if (e.kind === 'jam') {
                label = e.dur ? 'Jamming ended after ' + e.dur + 's' : 'Jamming started';
                const intensity = [];
                if (e.band & 6) intensity.push(e.peak + ' dBm');
                if (e.band & 1) intensity.push((e.rate ?? 0) + '/s');
                detail = [jamBand(e.band), ...intensity].join(' · ');
            } else if (e.kind === 'follower') {
                label = 'Follower';
                detail = (e.radio === 1 ? 'Wi-Fi' : 'BLE') + ' · ' + e.tracker +
                    ' · ' + e.rssi + ' dBm · ' + e.minutes + ' min';
            } else if (e.kind === 'kind_alert') {
                label = 'Tracker alert';
                detail = e.tracker + ' · ' + e.present + ' present, ' + e.baseline + ' expected';
            } else if (e.kind === 'cell_anomaly') {
                label = 'LTE anomaly';
                detail = 'B' + e.band + ' PCI ' + e.pci + ' · ' + ((e.sig_x10 || 0) / 10).toFixed(1) + ' dB · f=0x' + (e.flags || 0).toString(16);
            } else if (e.kind === 'drone') {
                label = 'Drone / VTX';
                detail = (e.src || 'RF') + ' · ' + (e.freq || 0) + ' MHz · ' + e.rssi + ' dBm';
            } else if (e.kind === 'rogue_ap') {
                label = 'Evil Twin';
                detail = "'" + (e.ssid || '') + "' · ch " + e.ch + ' · ' + e.rssi + ' dBm';
            } else if (e.kind === 'recorder') {
                label = 'Recording device';
                detail = e.what + ' · ' + e.maker + ' · ' + e.sure + ' · ' + e.rssi + ' dBm';
            } else if (e.kind === 'boot') {
                label = 'Boot';
                detail = 'device started';
            }
            const whenStr = e.epoch_s ? new Date(e.epoch_s * 1000).toTimeString().slice(0, 8)
                                      : ('b' + e.boot + '+' + e.uptime_min + 'm');
            html += '<tr><td>' + whenStr + '</td><td>' + esc(label) +
                '</td><td>' + esc(detail) + '</td></tr>';
        });
        tbl.innerHTML = html;
    } catch (e) { /* offline */ }
}

function downloadLogCsv() {
    const rows = [['boot', 'uptime_min', 'kind', 'mac', 'rssi', 'minutes', 'scenes']];
    lastLog.forEach(e => rows.push([e.boot, e.uptime_min, e.kind, fmtMac(e.id), e.rssi, e.minutes, e.scenes]));
    const csv = rows.map(r => r.map(csvCell).join(',')).join('\n');
    const blob = new Blob([csv], { type: 'text/csv' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = 'aether-threats.csv';
    a.click();
    URL.revokeObjectURL(a.href);
}

function downloadText(filename, content, mime) {
    const blob = new Blob([content], { type: mime });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = filename;
    a.click();
    URL.revokeObjectURL(a.href);
}

function downloadEventsCsv() {
    const rows = [['when', 'boot', 'uptime_min', 'kind', 'detail']];
    lastEvents.forEach(e => {
        const when = e.epoch_s ? new Date(e.epoch_s * 1000).toISOString() : ('b' + e.boot + '+' + e.uptime_min + 'm');
        rows.push([when, e.boot, e.uptime_min, e.kind, JSON.stringify(e)]);
    });
    downloadText('aether-events.csv', rows.map(r => r.map(csvCell).join(',')).join('\n'), 'text/csv');
}

function exportGeoJson() {
    const features = [];
    if (userPos) {
        features.push({
            type: 'Feature',
            geometry: { type: 'Point', coordinates: [userPos.lon, userPos.lat] },
            properties: { kind: 'observer', name: 'Aether' }
        });
    }
    lastDrones.filter(d => d.has_loc).forEach(d => {
        features.push({
            type: 'Feature',
            geometry: { type: 'Point', coordinates: [d.lon, d.lat, d.alt || 0] },
            properties: { kind: 'drone', src: d.src, label: d.label, rssi: d.rssi, freq_mhz: d.freq }
        });
    });
    downloadText('aether-airspace.geojson', JSON.stringify({ type: 'FeatureCollection', features }, null, 2), 'application/geo+json');
}

function exportKml() {
    let body = '';
    lastDrones.filter(d => d.has_loc).forEach(d => {
        body += '<Placemark><name>' + esc(d.label || 'drone') + '</name>' +
            '<description>' + esc(d.src) + ' ' + d.freq + ' MHz ' + d.rssi + ' dBm</description>' +
            '<Point><coordinates>' + d.lon + ',' + d.lat + ',' + (d.alt || 0) + '</coordinates></Point></Placemark>';
    });
    const kml = '<?xml version="1.0" encoding="UTF-8"?><kml xmlns="http://www.opengis.net/kml/2.2"><Document><name>Aether Airspace</name>' + body + '</Document></kml>';
    downloadText('aether-airspace.kml', kml, 'application/vnd.google-earth.kml+xml');
}

function exportWigleCsv() {
    const rows = [
        'WigleWifi-1.4,appRelease=aether,model=ESP32-C6,release=1,device=aether,display=webui,board=esp32c6,brand=Aether',
        'MAC,SSID,AuthMode,FirstSeen,Channel,RSSI,CurrentLatitude,CurrentLongitude,AltitudeMeters,AccuracyMeters,Type'
    ];
    const nowIso = new Date().toISOString();
    const lat = userPos ? userPos.lat.toFixed(6) : '0';
    const lon = userPos ? userPos.lon.toFixed(6) : '0';
    lastDrones.forEach(d => {
        const dlat = d.has_loc ? d.lat.toFixed(6) : lat;
        const dlon = d.has_loc ? d.lon.toFixed(6) : lon;
        rows.push([csvCell(d.src), csvCell(d.label || 'drone'), '[RID]', nowIso, d.freq, d.rssi, dlat, dlon, d.alt || 0, 10, 'BLE/WIFI'].join(','));
    });
    downloadText('aether-wigle.csv', rows.join('\n'), 'text/csv');
}

function exportTakCot() {
    const now = new Date();
    const stale = new Date(now.getTime() + 120000);
    const items = lastDrones.filter(d => d.has_loc).map(d =>
        '<event version="2.0" uid="aether-' + esc(d.label || 'drone') + '" type="a-u-A-M-H-Q" how="m-g" time="' +
        now.toISOString() + '" start="' + now.toISOString() + '" stale="' + stale.toISOString() + '">' +
        '<point lat="' + d.lat + '" lon="' + d.lon + '" hae="' + (d.alt || 0) + '" ce="25" le="25"/>' +
        '<detail><contact callsign="' + esc(d.label || 'DRONE') + '"/><remarks>' + esc(d.src) + ' ' + d.freq + 'MHz ' + d.rssi + 'dBm</remarks></detail></event>'
    );
    const xml = '<?xml version="1.0" encoding="UTF-8"?><events>' + items.join('\n') + '</events>';
    downloadText('aether-airspace-cot.xml', xml, 'application/xml');
}

function drawWaterfall(spec) {
    const cv = document.getElementById('spec-waterfall');
    if (!cv || !spec || !spec.bins || !spec.bins.length) return;
    specHistory.unshift(spec.bins.slice());
    if (specHistory.length > 40) specHistory.pop();
    const ctx = cv.getContext('2d');
    const w = cv.width, h = cv.height;
    ctx.clearRect(0, 0, w, h);
    const nbins = spec.bins.length;
    const bw = w / nbins;
    const rh = h / 40;
    specHistory.forEach((row, r) => {
        row.forEach((dbm, i) => {
            const t = Math.max(0, Math.min(1, (dbm + 98) / 72));
            const red = Math.round(t > 0.5 ? 255 : t * 2 * 255);
            const grn = Math.round(t > 0.5 ? (1 - (t - 0.5) * 2) * 220 : t * 2 * 180);
            const blu = Math.round(t < 0.35 ? 120 : 20);
            ctx.fillStyle = 'rgb(' + red + ',' + grn + ',' + blu + ')';
            ctx.fillRect(i * bw, r * rh, Math.ceil(bw), Math.ceil(rh));
        });
    });
}

function drawAirspaceMap(drones) {
    const cv = document.getElementById('airspace-map');
    if (!cv) return;
    const ctx = cv.getContext('2d');
    const w = cv.width, h = cv.height;
    ctx.clearRect(0, 0, w, h);
    ctx.strokeStyle = 'rgba(255,255,255,0.08)';
    ctx.lineWidth = 1;
    for (let x = w / 4; x < w; x += w / 4) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke(); }
    for (let y = h / 4; y < h; y += h / 4) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke(); }
    const located = drones.filter(d => d.has_loc);
    if (!located.length) {
        ctx.fillStyle = '#a1a1aa';
        ctx.font = '11px sans-serif';
        ctx.fillText('No geolocated RemoteID tracks yet', 12, h / 2);
        return;
    }
    const cx = userPos ? userPos.lon : located.reduce((a, d) => a + d.lon, 0) / located.length;
    const cy = userPos ? userPos.lat : located.reduce((a, d) => a + d.lat, 0) / located.length;
    let span = 0.005;
    located.forEach(d => {
        span = Math.max(span, Math.abs(d.lon - cx) * 2.4, Math.abs(d.lat - cy) * 2.4);
    });
    if (userPos) {
        ctx.fillStyle = '#38bdf8';
        ctx.beginPath(); ctx.arc(w / 2, h / 2, 4, 0, Math.PI * 2); ctx.fill();
    }
    located.forEach(d => {
        const px = w / 2 + ((d.lon - cx) / span) * (w - 24);
        const py = h / 2 - ((d.lat - cy) / span) * (h - 24);
        ctx.fillStyle = '#f97316';
        ctx.beginPath(); ctx.arc(px, py, 4, 0, Math.PI * 2); ctx.fill();
        ctx.fillStyle = '#f8fafc';
        ctx.font = '10px sans-serif';
        ctx.fillText((d.label || 'drone').slice(0, 10) + ' ' + (d.alt || 0) + 'm', px + 6, py + 3);
    });
}

// Kind-level tracker alerts: a commercial tracker (AirTag/SmartTag/Tile) rotates
// its MAC, so it's detected at the kind level — "N present vs your baseline".
function renderKindAlerts(kinds) {
    const box = document.getElementById('kind-alerts');
    if (!box) return;
    if (!kinds.length) { box.style.display = 'none'; box.innerHTML = ''; return; }
    box.style.display = '';
    box.innerHTML = kinds.map(k => {
        const extra = Math.max(0, (k.present || 0) - (k.baseline || 0));
        return '⚠ <strong>' + esc(k.kind) + '</strong> tracker following you — ' +
            k.present + ' present, ' + k.baseline + ' expected (' +
            (k.away ? 'away from its owner' : extra + ' unexplained') + ', stayed through ' + k.scenes + ' moves)';
    }).join('<br>');
}

async function sendSentinelCmd(cmd) {
    const st = document.getElementById('sent-cmd-status');
    if (st) st.textContent = 'Sending ' + cmd + '…';
    try {
        const res = await fetch('/api/sentinel/cmd', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ cmd })
        });
        const r = await res.json().catch(() => null);
        if (r?.status === 'asked') lastTests[cmd] = 'asked';
        const both = lastTests.SELFTEST === 'asked' && lastTests.BISTATIC === 'asked';
        if (st) {
            st.textContent = !res.ok ? (r?.status || 'Error ' + res.status)
                : r?.status === 'asked'
                    ? 'Runs when you close this page. Open it again after about ' + (both ? 40 : 30) +
                      ' seconds to see the result.'
                    : 'Sent ' + cmd + ' to S3';
        }
    } catch (e) {
        if (st) st.textContent = 'Offline — could not send ' + cmd;
    }
}

function drawSparkline(spec) {
    const bars = document.getElementById('spec-bars');
    const lbl = document.getElementById('sent-spec-label');
    if (!lbl) return;
    if (!spec || !spec.bins || !spec.bins.length) {
        lbl.textContent = 'Wideband RF Spectrum (no spectrum data)';
        if (bars) bars.innerHTML = '';
        return;
    }
    lbl.textContent = spec.center_mhz + ' MHz (' + spec.bw_mhz + ' MHz) · peak ' + spec.peak_dbm + ' dBm · floor ' + spec.floor_dbm + ' dBm';
    if (!bars) return;
    const bins = spec.bins;
    const step = (spec.bw_mhz || 80) / bins.length;
    const f0 = (spec.center_mhz || 2440) - (spec.bw_mhz || 80) / 2;
    bars.innerHTML = bins.map((dbm, i) => {
        const norm = Math.max(0, Math.min(1, (dbm + 100) / 80));
        const pct = Math.max(4, Math.round(norm * 100));
        const color = dbm >= -60 ? '#ef4444' : dbm >= -76 ? '#f59e0b' : '#22c55e';
        const f = Math.round(f0 + i * step);
        return '<div class="spec-bar" title="' + f + ' MHz: ' + dbm + ' dBm" style="height:' + pct + '%;background:' + color + ';"></div>';
    }).join('');
}

// The last poll's S3 counters: the CFO row shows the difference between two heartbeats.
let cfoPrev = null;
function showCfoListening(d) {
    const el = document.getElementById('sent-cfo');
    const cur = d.connected ? { up: d.uptime_s, ms: d.cfo_window_ms, hits: d.cfo_hits } : null;
    // Same heartbeat as the last poll: keep what is shown.
    if (!el || (cur && cfoPrev && cur.up === cfoPrev.up)) return;
    let text = '—';
    if (cur && cfoPrev) {
        const s = cur.up - cfoPrev.up, ms = cur.ms - cfoPrev.ms, hits = cur.hits - cfoPrev.hits;
        // Negative after an S3 restart. uptime_s is whole seconds, so the share can round past 100.
        if (s > 0 && ms >= 0 && hits >= 0) {
            text = Math.min(100, Math.round(ms / (s * 10))) + '% · ' + Math.round(hits * 60 / s) + '/min';
        }
    }
    el.textContent = text;
    cfoPrev = cur;
}

async function fetchSentinel() {
    try {
        const res = await fetch('/api/sentinel');
        const d = await res.json();
        const badge = document.getElementById('sentinel-badge');
        if (badge) {
            if (!d.connected) {
                badge.textContent = 'offline';
                badge.className = 'badge-zero';
            } else if (d.lte_anomaly) {
                badge.textContent = 'ANOMALY';
                badge.className = 'badge-alert';
            } else if (d.tx_caps) {
                badge.textContent = 'ISM TX armed';
                badge.className = 'badge-zero';
            } else {
                badge.textContent = 'RX-only';
                badge.className = 'badge-zero';
            }
        }
        document.getElementById('sent-old-fw').hidden = !(d.connected && d.old_fw);
        const xtal = document.getElementById('sent-xtal');
        if (xtal) xtal.textContent = d.connected ? (d.xtal_ppb + ' ppb') : '—';
        const lte = document.getElementById('sent-lte');
        if (lte) lte.textContent = d.lte_ready ? 'yes' : 'no';
        const fr = document.getElementById('sent-frames');
        if (fr) fr.textContent = (d.rx_frames || 0) + ' / ' + (d.crc_errors || 0);
        const bi = document.getElementById('sent-bistatic');
        if (bi && d.bistatic) {
            const b = d.bistatic;
            if (b.rx > 0) {
                const base = (b.base_x10 / 10).toFixed(1);
                const dlt = (b.delta_x10 / 10).toFixed(1);
                bi.textContent = b.rssi + ' dBm (base ' + base + ', Δ' + dlt + ' dB, ' + b.prr + '%)' + (b.motion ? ' · MOTION' : '');
            } else {
                bi.textContent = b.tx > 0 ? ('waiting (' + b.tx + ' sent)') : 'idle';
            }
        }
        document.getElementById('sent-selftest').textContent = testText(d.selftest, false, d.connected);
        lastTests = { SELFTEST: d.selftest?.state, BISTATIC: d.ping?.state };
        document.getElementById('sent-ping').textContent = testText(d.ping, true, d.connected);
        document.getElementById('btn-sent-bistatic').disabled = !d.connected;
        document.getElementById('btn-sent-selftest').disabled = !d.connected;
        document.getElementById('sent-test-note').textContent = d.connected
            ? 'Bistatic Ping and RF Self-Test run after this page is closed: their reply is heard by the Bluetooth scan, which is off here.'
            : 'Bistatic Ping and RF Self-Test need the S3, which is not connected.';
        const txEl = document.getElementById('sent-tx-counts');
        if (txEl) txEl.textContent = (d.tx_cfo || 0) + ' / ' + (d.tx_bistatic || 0);
        showCfoListening(d);
        drawSparkline(d.spec);
        drawWaterfall(d.spec);
        const cells = d.cells || [];
        lastCells = cells;
        const cc = document.getElementById('sent-cell-count');
        if (cc) cc.textContent = cells.length;
        const tbl = document.getElementById('sent-cell-table');
        if (tbl) {
            let html = '<tr><th>band</th><th>MHz</th><th>PCI</th><th>PLMN</th><th>TAC</th><th>sig</th><th>SNR</th><th>state</th></tr>';
            if (!cells.length) {
                html += '<tr><td colspan="8" style="color:#a1a1aa;">No LTE cells reported yet.</td></tr>';
            }
            cells.forEach(c => {
                const st = c.anom ? '<span style="color:#f87171;">ANOM 0x' + c.anom.toString(16) + '</span>' : 'ok';
                const mhz = (c.mhz != null) ? c.mhz.toFixed(1) : '—';
                const snr = (c.snr != null) ? c.snr.toFixed(1) : '—';
                html += '<tr><td>B' + c.band + '</td><td>' + mhz + '</td><td>' + c.pci + '</td><td>' + (c.plmn || '—') + '</td><td>' + c.tac + '</td><td>' + c.sig.toFixed(1) + '</td><td>' + snr + '</td><td>' + st + '</td></tr>';
            });
            tbl.innerHTML = html;
        }
    } catch (e) { /* offline */ }
}

function highlightPosture(p) {
    document.querySelectorAll('.posture-btn').forEach(btn => {
        btn.classList.toggle('active', parseInt(btn.dataset.posture, 10) === p);
    });
}

async function setPosture(p) {
    highlightPosture(p);
    try {
        const res = await fetch('/api/posture', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ posture: p })
        });
        if (!res.ok) alert((await res.json().catch(() => null))?.status || 'Error ' + res.status);
    } catch (e) { /* offline */ }
}

async function fetchWorld() {
    try {
        const res = await fetch('/api/world');
        const d = await res.json();
        const s = d.summary || {};
        const drones = d.drones || [];
        lastDrones = drones;
        drawAirspaceMap(drones);
        document.getElementById('wc-drones').textContent = Math.max(s.drones || 0, drones.length);
        document.getElementById('wc-cameras').textContent = s.cameras || 0;
        document.getElementById('wc-smarthome').textContent = s.smarthome || 0;
        document.getElementById('wc-trackers').textContent = s.trackers || 0;
        document.getElementById('wc-personal').textContent = s.personal || 0;
        document.getElementById('wc-aps').textContent = s.aps || 0;
        const dw = document.getElementById('wc-downgrades');
        if (dw) dw.textContent = s.downgrades || 0;
        const dt = document.getElementById('wc-deauth');
        if (dt) dt.textContent = s.deauth_targeted || 0;
        const mt = document.getElementById('wc-matter');
        if (mt) mt.textContent = s.matter_devices || 0;

        const eb = document.getElementById('evil-twin-banner');
        if (eb) {
            if (s.evil_twins > 0) {
                eb.style.display = '';
                eb.textContent = '⚠ Evil-Twin AP detected: ' + s.evil_twins + ' open/downgrade spoof(s) (latest: "' + (s.last_evil_ssid || '') + '")';
            } else {
                eb.style.display = 'none';
            }
        }
        const kb = document.getElementById('karma-banner');
        if (kb) {
            if (s.karma_aps > 0) {
                kb.style.display = '';
                kb.textContent = '⚠ Karma/Mana trap suspected: ' + s.karma_aps + ' BSSID(s) advertising 4+ distinct SSIDs';
            } else {
                kb.style.display = 'none';
            }
        }

        const recorders = d.recorders || [];
        document.getElementById('recorder-count').textContent = recorders.length;
        document.getElementById('recorder-table').innerHTML =
            '<tr><th>what</th><th>maker</th><th>certainty</th><th>dBm</th><th>heard</th><th></th></tr>' +
            (recorders.length ? '' : '<tr><td colspan="6" style="color:#a1a1aa;">None heard.</td></tr>') +
            recorders.map(r => '<tr><td>' + esc(r.what) + '</td><td>' + esc(r.maker) + '</td><td>' + esc(r.sure) +
                '</td><td>' + r.rssi + '</td><td>' + ago(r.age_s) + '</td><td></td></tr>').join('');
        // The row's button is added here, not written as text: its id and radio never pass through HTML.
        document.getElementById('recorder-table').querySelectorAll('tr').forEach((tr, i) => {
            if (i && recorders[i - 1]) tr.lastElementChild.appendChild(findButton(recorders[i - 1].id, recorders[i - 1].radio));
        });

        const dc = document.getElementById('drone-count');
        if (dc) dc.textContent = drones.length;
        const tbl = document.getElementById('drone-table');
        if (tbl) {
            let html = '<tr><th>src</th><th>id / label</th><th>freq</th><th>rssi</th><th>loc</th></tr>';
            if (!drones.length) {
                html += '<tr><td colspan="5" style="color:#a1a1aa;">Airspace clear.</td></tr>';
            }
            drones.forEach(dr => {
                const loc = dr.has_loc ? (dr.lat.toFixed(4) + ',' + dr.lon.toFixed(4) + ' ' + dr.alt + 'm') : '—';
                html += '<tr><td>' + esc(dr.src) + '</td><td>' + esc(dr.label) + '</td><td>' + dr.freq + '</td><td>' + dr.rssi + '</td><td>' + loc + '</td></tr>';
            });
            tbl.innerHTML = html;
        }
    } catch (e) { /* offline */ }
}
