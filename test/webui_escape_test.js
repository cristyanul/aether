// Text from radio reaches the page: it must stay text in HTML, KML, CoT and CSV.
'use strict';
const assert = require('assert');
const fs = require('fs');
const path = require('path');
const vm = require('vm');

const LABEL = '"><img src=x onerror=1>&\'';
const drone = { src: LABEL, label: LABEL, rssi: -60, freq: 2437, has_loc: true, lat: 45.1, lon: 25.2, alt: 30 };
const api = {
    '/api/world': { summary: {}, drones: [drone, { ...drone, label: '=1+1' }] },
    '/api/events': { log: [
        { kind: 'rogue_ap', boot: 1, uptime_min: 2, ch: 6, rssi: -40, ssid: LABEL },
        { kind: 'drone', boot: 1, uptime_min: 2, src: LABEL, rssi: -40, freq: 2437 },
        { kind: LABEL, boot: 1, uptime_min: 2 },
        { kind: 'follower', boot: 1, uptime_min: 2, radio: 0, tracker: LABEL, rssi: -40, minutes: 3 },
    ], dropped: { drone: 7, rogue_ap: 2 } },
    '/api/threatlog': { log: [
        { boot: 1, uptime_min: 2, kind: LABEL, id: 'aabbccddeeff', rssi: -50, minutes: 3, scenes: 2 },
        { boot: 1, uptime_min: 3, kind: '=1+1', id: 'aabbccddeeff', rssi: -50, minutes: 3, scenes: 2 },
    ] },
};

const els = {};
const canvas = new Proxy({}, { get: () => () => {} });
const element = () => ({ innerHTML: '', textContent: '', style: {}, getContext: () => canvas, click() {}, appendChild() {} });
const sockets = [];
const files = [];
const page = vm.createContext({
    document: {
        addEventListener() {},
        getElementById: id => (els[id] ||= element()),
        createElement: element,
    },
    fetch: async url => ({ ok: true, json: async () => api[url] }),
    Blob: class { constructor(parts) { files.push(parts.join('')); } },
    URL: { createObjectURL: () => '', revokeObjectURL() {} },
    WebSocket: class { constructor() { sockets.push(this); } },
    location: { protocol: 'http:', host: '192.168.4.1' },
});
vm.runInContext(fs.readFileSync(path.join(__dirname, '../webui/app.js'), 'utf8'), page);

(async () => {
    assert.strictEqual(page.esc('a&<>"\'\u0000\n\u007f\u009fb'), 'a&amp;&lt;&gt;&quot;&#39;b');
    assert.strictEqual(page.esc(undefined), '');

    await page.fetchWorld();
    await page.fetchEvents();
    await page.fetchThreatLog();
    page.renderKindAlerts([{ kind: LABEL, present: 3, baseline: 1, scenes: 2 }]);
    page.showBlip({ id: 'aabbccddeeff', cat: 'threat', rssi: -50, kind: LABEL, radio: LABEL, minutes: 3, scenes: 2 });
    // Case-insensitive: the blip detail writes the radio in capitals.
    for (const id of ['drone-table', 'event-log-table', 'log-table', 'kind-alerts', 'blip-detail']) {
        const html = els[id].innerHTML;
        assert(/&lt;img src=x/i.test(html), id + ' did not render the label');
        assert(!/<img/i.test(html), id + ' has raw markup');
    }
    const events = els['event-log-table'].innerHTML;
    assert(events.includes('7 more drone sightings were not logged (too many at once)'));
    assert(events.includes('2 more fake access points were not logged (too many at once)'));

    page.downloadLogCsv();
    page.downloadEventsCsv();
    const [logCsv, eventsCsv] = files.splice(0);
    assert(logCsv.includes(',"' + LABEL.replace(/"/g, '""') + '",'), 'threat CSV quotes');
    assert(logCsv.includes(',"\'=1+1",'), 'threat CSV formula cell');
    assert(eventsCsv.includes(',"' + LABEL.replace(/"/g, '""') + '",'), 'event CSV quotes');
    assert(eventsCsv.includes('"{""kind"":""rogue_ap""'), 'event CSV detail');

    // The live tick clears old bars as soon as the sweep is gone.
    page.connectWs();
    const tick = spec => sockets[0].onmessage({ data: JSON.stringify({ type: 'tick', spec }) });
    tick({ center_mhz: 2440, bw_mhz: 80, peak_dbm: -40, floor_dbm: -90, bins: [-90, -40] });
    assert(els['spec-bars'].innerHTML.includes('spec-bar'));
    tick(null);
    assert.strictEqual(els['spec-bars'].innerHTML, '');
    assert(els['sent-spec-label'].textContent.includes('no spectrum data'));

    page.exportKml();
    page.exportTakCot();
    page.exportWigleCsv();
    const [kml, cot, csv] = files;
    const escaped = page.esc(LABEL);
    assert(kml.includes('<name>' + escaped + '</name>'));
    assert(kml.includes('<description>' + escaped + ' '));
    assert(cot.includes('uid="aether-' + escaped + '"'));
    assert(cot.includes('callsign="' + escaped + '"'));
    assert(cot.includes('<remarks>' + escaped + ' '));
    assert(!kml.includes('<img') && !cot.includes('<img'));

    const quoted = '"' + LABEL.replace(/"/g, '""') + '"';
    assert(csv.includes('\n' + quoted + ',' + quoted + ',[RID],'), 'WiGLE quotes');
    assert(csv.includes(',"\'=1+1",'), 'WiGLE formula cell');
    assert.strictEqual(page.csvCell('@x'), '"\'@x"');
    assert.strictEqual(page.csvCell('+x'), '"\'+x"');
    assert.strictEqual(page.csvCell('\t-x'), '"\'-x"');
    assert.strictEqual(page.csvCell(-60), -60);   // numbers stay numbers

    // The page is only served while sensing is paused: the jam row holds what was up when it opened.
    const status = async st => { api['/api/status'] = st; await page.fetchStatus(); };
    await status({ jam_active: 1, jam_at_open: 1, learn_s: 161, learn_towers: 1, sentinel_connected: 1 });
    assert.strictEqual(els['jam-status'].textContent, 'Jamming was detected when this page was opened');
    assert.strictEqual(els['btn-safe'].textContent, 'Learning devices, 2:41 left');
    assert(els['safe-note'].textContent.includes('hears no devices while this page is open'));
    await status({ jam_at_open: 0, learn_s: 0, learn_towers: 1, sentinel_connected: 1 });
    assert.strictEqual(els['jam-status'].textContent, 'Paused');
    assert.strictEqual(els['btn-safe'].textContent, 'Learning towers, waiting for the first full scan');
    assert.strictEqual(els['safe-note'].textContent, '');
    // Without the S3 the tower window never closes: it must not be shown as running.
    await status({ learn_s: 0, learn_towers: 1, sentinel_connected: 0 });
    assert.strictEqual(els['btn-safe'].textContent, 'I\'m safe — learn surroundings');
    assert.strictEqual(els['safe-note'].textContent, 'S3 not connected: "I\'m safe" learns no towers.');

    assert.strictEqual(page.jamBand(1), 'Wi-Fi flood or deauth');
    assert.strictEqual(page.jamBand(2), '802.15.4');
    assert.strictEqual(page.jamBand(4), 'SDR');
    assert.strictEqual(page.jamBand(6), '802.15.4 + SDR');
    console.log('OK');
})().catch(e => { console.error(e); process.exit(1); });
