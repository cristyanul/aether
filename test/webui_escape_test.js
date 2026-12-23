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
    ] },
};

const els = {};
const canvas = new Proxy({}, { get: () => () => {} });
const element = () => ({ innerHTML: '', textContent: '', style: {}, getContext: () => canvas, click() {} });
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
});
vm.runInContext(fs.readFileSync(path.join(__dirname, '../webui/app.js'), 'utf8'), page);

(async () => {
    assert.strictEqual(page.esc('a&<>"\'\u0000\n\u007f\u009fb'), 'a&amp;&lt;&gt;&quot;&#39;b');
    assert.strictEqual(page.esc(undefined), '');

    await page.fetchWorld();
    await page.fetchEvents();
    for (const id of ['drone-table', 'event-log-table']) {
        const html = els[id].innerHTML;
        assert(html.includes('&lt;img src=x'), id + ' did not render the label');
        assert(!html.includes('<img'), id + ' has raw markup');
    }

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

    assert.strictEqual(page.jamBand(1), 'Wi-Fi flood or deauth');
    assert.strictEqual(page.jamBand(2), '802.15.4');
    assert.strictEqual(page.jamBand(4), 'SDR');
    assert.strictEqual(page.jamBand(6), '802.15.4 + SDR');
    console.log('OK');
})().catch(e => { console.error(e); process.exit(1); });
