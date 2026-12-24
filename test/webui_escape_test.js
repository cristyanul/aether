// Text from radio reaches the page: it must stay text in HTML, KML, CoT and CSV.
'use strict';
const assert = require('assert');
const fs = require('fs');
const path = require('path');
const vm = require('vm');

const LABEL = '"><img src=x onerror=1>&\'';
const drone = { src: LABEL, label: LABEL, rssi: -60, freq: 2437, has_loc: true, lat: 45.1, lon: 25.2, alt: 30 };
const api = {
    '/api/world': { summary: {}, drones: [drone, { ...drone, label: '=1+1' }],
        recorders: [{ what: LABEL, maker: LABEL, sure: LABEL, rssi: -50, age_s: 70 }] },
    '/api/near': { devices: [
        { id: 'aabbccddee01', radio: 'wifi', net: 'aabbccddeeff', name: '', rssi: -50, bytes: 2048, age_s: 4 },
        { id: 'aabbccddee02', radio: 'ble', net: '000000000000', name: Buffer.from(LABEL).toString('hex'), rssi: -40, bytes: 90, age_s: 5 },
        { id: 'aabbccddee03', radio: 'wifi', net: '000000000000', name: '', rssi: -70, bytes: 900000, age_s: 6 },
        { id: 'aabbccddeefe', radio: 'wifi', ap: 1, net: '000000000000', name: 'fffe00c328', rssi: -80, bytes: 9, age_s: 7 },
        { id: 'aabbccddeeff', radio: 'wifi', ap: 1, net: '000000000000', name: Buffer.from(LABEL).toString('hex'), rssi: -60, bytes: 9, age_s: 8 },
    ] },
    '/api/events': { log: [
        { kind: 'rogue_ap', boot: 1, uptime_min: 2, ch: 6, rssi: -40, ssid: LABEL },
        { kind: 'drone', boot: 1, uptime_min: 2, src: LABEL, rssi: -40, freq: 2437 },
        { kind: LABEL, boot: 1, uptime_min: 2 },
        { kind: 'follower', boot: 1, uptime_min: 2, radio: 0, tracker: LABEL, rssi: -40, minutes: 3 },
    ], dropped: { follower: 4, drone: 7, rogue_ap: 2 } },
    '/api/threatlog': { log: [
        { boot: 1, uptime_min: 2, kind: LABEL, id: 'aabbccddeeff', rssi: -50, minutes: 3, scenes: 2 },
        { boot: 1, uptime_min: 3, kind: '=1+1', id: 'aabbccddeeff', rssi: -50, minutes: 3, scenes: 2 },
    ] },
};

const els = {};
const canvas = new Proxy({}, { get: () => () => {} });
const element = () => ({ innerHTML: '', textContent: '', style: {}, getContext: () => canvas, click() {}, appendChild() {}, querySelectorAll: () => [] });
const sockets = [];
const files = [];
const page = vm.createContext({
    TextDecoder,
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
    await page.fetchNear();
    await page.fetchEvents();
    await page.fetchThreatLog();
    page.renderKindAlerts([{ kind: LABEL, present: 3, baseline: 1, scenes: 2 }]);
    page.showBlip({ id: 'aabbccddeeff', cat: 'threat', rssi: -50, kind: LABEL, radio: LABEL, minutes: 3, scenes: 1, sure: 1, trend: 1, away: 1 });
    assert(els['blip-detail'].innerHTML.includes('Likely following you: with you for 3 min, stayed through 1 move, away from its owner, was getting closer.'));
    assert.strictEqual(page.seekText({ ring: 'none', find: { state: 0 } }), '');
    assert(page.seekText({ ring: 'refused', find: { state: 3, id: 'aabbccddeeff', heard: 1, best: -48, silent_s: 5 } })
        .includes('strongest signal -48 dBm'));
    assert(page.seekText({ ring: 'asked', find: { state: 1, id: 'aabbccddeeff' } }).startsWith('Close this page to find'));
    page.renderKindAlerts([{ kind: LABEL, present: 1, baseline: 1, scenes: 3, away: 1 }]);
    assert(els['kind-alerts'].innerHTML.includes('(away from its owner, stayed through 3 moves)'));
    // Case-insensitive: the blip detail writes the radio in capitals.
    for (const id of ['near-table', 'drone-table', 'recorder-table', 'event-log-table', 'log-table', 'kind-alerts', 'blip-detail']) {
        const html = els[id].innerHTML;
        assert(/&lt;img src=x/i.test(html), id + ' did not render the label');
        assert(!/<img/i.test(html), id + ' has raw markup');
    }
    // Access points by signal, then the others by bytes, each with its network's name.
    const near = els['near-table'].innerHTML.split('<tr>').slice(2);
    assert.deepStrictEqual(near.map(r => r.match(/(\d) s ago/)[1]), ['8', '7', '6', '4', '5']);
    assert(near[1].startsWith('<td>\ufffd\ufffd\ufffd(</td><td>access point</td>'), 'a name that is not UTF-8');
    assert(near[2].includes('<code>AA:BB:CC:DD:EE:03</code></td><td>not known</td>'));
    assert(near[3].includes('</td><td>' + page.esc(LABEL) + '</td><td>-50</td><td>2.0</td>'));
    const events = els['event-log-table'].innerHTML;
    assert(events.includes('4 devices were flagged as followers since the last start, but stopped being flagged before'));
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
    const status = async st => { api['/api/status'] = { jam_on: 1, sentinel_connected: 1, ...st }; await page.fetchStatus(); };
    const note = () => els['safe-note'].textContent;
    const later = ' Device learning continues when you close this page.';
    await status({ jam_active: 1, jam_at_open: 1, learn_s: 161, learn_towers: 1, learn_jam: 1 });
    assert.strictEqual(els['jam-status'].textContent, 'Jamming was detected when this page was opened');
    assert.strictEqual(note(), 'Learning devices after start-up, 2:41 left: trusted for this session only.' + later +
        ' Learning towers, waiting for the first full scan.' +
        ' The normal radio level is still being learned; this continues when you close this page.');
    assert(!els['btn-safe'] || !els['btn-safe'].textContent, 'the button keeps its name');
    await status({ learn_s: 180, learn_keep: 1 });
    assert.strictEqual(els['jam-status'].textContent, 'Paused');
    assert.strictEqual(note(), 'Learning devices after "I\'m safe", 3:00 left. Devices with a fixed address are stored, others are trusted until Aether restarts.' + later);
    await status({ jam_on: 0, learn_s: 0, learn_jam: 0 });
    assert.strictEqual(els['jam-status'].textContent, 'Off');
    assert.strictEqual(note(), '');
    // Without the S3 the tower window never closes: it must not be shown as running.
    await status({ learn_towers: 1, sentinel_connected: 0 });
    assert.strictEqual(note(), 'S3 not connected: "I\'m safe" learns no towers.');

    for (const [connected, old_fw, hidden] of [[true, true, false], [true, false, true], [false, true, true]]) {
        api['/api/sentinel'] = { connected, old_fw };
        await page.fetchSentinel();
        assert.strictEqual(els['sent-old-fw'].hidden, hidden);
    }

    assert.strictEqual(page.jamBand(1), 'Wi-Fi flood or deauth');
    assert.strictEqual(page.jamBand(2), '802.15.4');
    assert.strictEqual(page.jamBand(4), 'SDR');
    assert.strictEqual(page.jamBand(6), '802.15.4 + SDR');
    console.log('OK');
})().catch(e => { console.error(e); process.exit(1); });
