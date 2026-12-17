// Exercise the shipped inline script with an isolated DOM and HTTP recorder.
// No browser, socket, service, USB or motor access.
const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const html = fs.readFileSync(path.resolve(__dirname, '../arm2/index.html'), 'utf8');
const source = html.match(/<script>([\s\S]+?)<\/script>/)[1];
const baseline = {
    mode: 'manual', epoch: 'e1', read_only: false, lease: true, feedback_valid: true,
    active: false, fault: null, q: [0, 0, 0, 0], pose: [354.52, -.78, 226.61, 0],
    ticks: [2048, 2048, 2048, 2048, 2560, 2514]
};
const flush = () => new Promise(resolve => setImmediate(resolve));
const pointer = { pointerId: 1, button: 0, isPrimary: true, preventDefault() {} };

async function load({initial={}, initialError=null, legacy=false,
                     location={hostname:'127.0.0.1', port:'8765', protocol:'http:'}}={}) {
    const nodes = {}, buttons = [], requests = [], intervals = new Set(), timeouts = [];
    const clock = {ms:0, period:0};
    const context = new Proxy({}, { get: (t, key) => t[key] ?? (() => {}) });
    const element = () => ({
        dataset: {}, textContent: '', value: '', style: {},
        classList: {add() {}, remove() {}, toggle() {}},
        append() {}, setAttribute() {}, setPointerCapture() {},
        addEventListener(event, fn) { this['on' + event] = fn; },
        getContext: () => context, clientWidth: 420, clientHeight: 300
    });
    const get = id => nodes[id] ??= element();
    function buttonsIn(markup) {
        for (const [tag] of markup.matchAll(/<button\b[^>]*>/g)) {
            const id = tag.match(/\bid="([^"]+)"/)?.[1];
            const button = id ? get(id) : element();
            for (const [, key, value] of tag.matchAll(/data-(\w+)="([^"]+)"/g)) button.dataset[key] = value;
            buttons.push(button);
        }
    }
    buttonsIn(html.split('<script>')[0]);
    get('joints').append = row => buttonsIn(row.innerHTML);
    get('speed').value = '35';
    const document = {
        ...element(), getElementById: get, createElement: element,
        querySelectorAll: selector => buttons.filter(b =>
            Object.keys(b.dataset).some(key => selector.includes('[data-' + key + ']')))
    };
    const env = vm.createContext({
        document, window: element(), location, crypto, AbortController, performance:{now:()=>clock.ms},
        AbortSignal:legacy ? {} : AbortSignal, devicePixelRatio: 1,
        requestAnimationFrame: fn => fn(), onresize: null,
        setTimeout(fn) { timeouts.push(fn); return fn; },
        clearTimeout(fn) { if (timeouts.includes(fn)) timeouts.splice(timeouts.indexOf(fn),1); },
        setInterval(fn, period) { clock.period=period; intervals.add(fn); return fn; },
        clearInterval: fn => intervals.delete(fn),
        fetch(_, options) {
            return new Promise(resolve => {
                const packet = JSON.parse(options.body);
                requests.push({...packet, ms:clock.ms, reply(payload) { resolve({ok: true, json: () => payload}); }});
            });
        }
    });
    vm.runInContext(source, env);
    async function reply(index, state = {}, error = null) {
        requests.at(index).reply(error ? {ok: false, error} : {ok: true, state: {...baseline, ...state}});
        await flush();
    }
    if (requests.length) await reply(0, initial, initialError);
    else await flush();
    return { get, env, requests, reply, intervals, buttons, clock, tick: () => intervals.forEach(fn => fn()),
        poll: () => timeouts.shift()(), back: buttons.find(b => b.dataset.tcp === '0' && b.dataset.d === '-1') };
}

test('feedback never edits the target and missing coordinates cannot move the arm', async () => {
    const {get, poll, requests, reply} = await load();
    get('x').value = '322.5';
    poll();
    await reply(-1, {pose: [355, 0, 200, 7.29]});
    assert.equal(get('x').value, '322.5');
    get('y').value = '';
    get('movel').onclick();
    assert.equal(requests.length, 2);
});

test('slow replies cannot starve an unchanged joint hold or build an unbounded queue', async () => {
    const {requests,reply,clock,buttons,tick} = await load();
    const base = buttons.find(b => b.dataset.k === 'j0' && b.dataset.d === '1');
    base.onpointerdown(pointer);
    let next = 1;
    for (clock.ms=1; clock.ms<=3000; clock.ms++) {
        while (next < requests.length && requests[next].ms + 130 <= clock.ms) {
            await reply(next++, {active:true});
        }
        if (clock.ms % clock.period === 0) tick();
        assert.ok(requests.length-next <= 2);
    }
    const jogs = requests.slice(1);
    assert.ok(jogs.every(r=>r.cmd==='jog' && r.epoch==='e1' && r.owner===jogs[0].owner &&
        JSON.stringify(r.v)===JSON.stringify([2,0,0,0])));
    const maxGap = Math.max(...jogs.slice(1).map((r,i)=>r.ms-jogs[i].ms));
    assert.equal(maxGap,105);
    base.onpointerup(pointer);
    assert.equal(requests.at(-1).cmd, 'release');
});

test('joint hold reports distinct goal and encoder plateaus from fresh board frames', async () => {
    const {get, requests, reply, clock, buttons, tick} = await load();
    const joint = buttons.find(b=>b.dataset.k==='j2' && b.dataset.d==='1');
    joint.onpointerdown(pointer);
    for (let i=0; i<7; i++) {
        clock.ms = 35*i;
        if (i) tick();
        await reply(-1,{active:true, frame:50+i, peak_jog_gap_ms:63,
            goal_ticks:[2048,2048,2048,2048+Math.floor(i/2),2560,2514],
            ticks:[2048,2048,2048,i===6?2051:2048,2560,2514]});
    }
    joint.onpointerup(pointer);
    assert.equal(requests.at(-1).cmd, 'release');
    assert.match(get('log').textContent,/肘部.*目标未变 35 ms.*反馈未变 175 ms/);
});

test('a failed older renewal ends a press even if the newer one succeeded', async () => {
    const {back, requests, reply, tick} = await load();
    back.onpointerdown(pointer);
    tick();
    await reply(2, {active:true,frame:15});
    await reply(1, {}, 'serial_timeout');
    tick();
    assert.deepEqual(requests.map(r=>r.cmd),['status_fast','tcp','tcp','release']);
});

test('out-of-order renewals cannot regress feedback or reinstate an expired press', async () => {
    const {back, requests, reply, tick, env} = await load();
    back.onpointerdown(pointer);
    tick();
    assert.equal(requests.length, 3);
    await reply(2, {active:true, frame:22});
    await reply(1, {active:true, frame:21});
    assert.equal(vm.runInContext('state.frame',env),22);
    tick(); tick();
    await reply(4, {epoch:'e2',last_error:'jog_input_expired'});
    await reply(3, {active:true,frame:23});
    tick();
    assert.deepEqual(requests.map(r=>r.cmd), ['status_fast','tcp','tcp','tcp','tcp','release']);
    assert.equal(vm.runInContext('state.epoch',env),'e2');
});

test('cancel releases once even during unanswered Jog requests and ignores late replies', async () => {
    const {back, requests, reply, tick, intervals, env} = await load();
    back.onpointerdown(pointer);
    tick();
    tick();
    assert.equal(requests.length, 3);
    assert.deepEqual(requests[1].v, [-12, 0, 0]);
    assert.equal(requests[1].frame, 'B');
    back.onpointercancel(pointer);
    back.onlostpointercapture(pointer);
    assert.equal(intervals.size, 0);
    assert.equal(requests.length, 4);
    assert.equal(requests[3].cmd, 'release');
    await reply(3, {epoch:'e2'});
    await reply(2, {active:true});
    await reply(1, {active:true});
    assert.equal(vm.runInContext('state.epoch', env), 'e2');
});

test('an expired epoch in a poll never restarts a held direction', async () => {
    const {back, requests, reply, tick, poll} = await load();
    back.onpointerdown(pointer);
    await reply(1, {active: true});
    assert.equal(back.disabled, false);
    poll();
    await reply(2, {epoch: 'e2'});
    tick();
    assert.equal(requests.at(-1).cmd, 'release');
    assert.equal(requests.at(-1).epoch, 'e1');
    assert.equal(requests.filter(r => r.cmd === 'tcp').length, 1);
});

test('Jog failure stops renewals, retains the fault and still allows stop', async () => {
    const {back, requests, reply, tick, get} = await load();
    back.onpointerdown(pointer);
    await reply(1, {}, 'jog_timeout');
    tick();
    assert.equal(requests.at(-1).cmd, 'release');
    await reply(-1, {mode: 'fault', lease: false, fault: 'jog_timeout'});
    assert.match(get('fault').textContent, /jog_timeout/);
    assert.equal(back.disabled, true);
    get('stop').onclick();
    assert.equal(requests.at(-1).cmd, 'stop');
});

test('six directions generate the intended B vector and stop on window blur', async () => {
    const {env, requests, reply, buttons, tick} = await load();
    const directions = buttons.filter(b => b.dataset.tcp != null);
    assert.equal(directions.length, 6);
    for (const [i, button] of directions.entries()) {
        const v = [0, 0, 0];
        v[Math.floor(i/2)] = i % 2 ? 12 : -12;
        button.onpointerdown(pointer);
        for (let j=0; j<8; j++) {
            assert.deepEqual(requests.at(-1).v, v);
            assert.equal(requests.at(-1).frame, 'B');
            assert.equal(requests.at(-1).epoch, 'e'+(i+1));
            await reply(-1, {active:true, epoch:'e'+(i+1)});
            if (j < 7) tick();
        }
        env.window.onblur();
        tick();
        assert.equal(requests.at(-1).cmd, 'release');
        await reply(-1, {epoch:'e'+(i+2)});
    }
});

test('the CAD endpoint matches the screenshot pose and missing feedback clears the trail', async () => {
    const {env, poll, reply} = await load();
    const endpoint = vm.runInContext('armPoints([-6.591796875,5.361328125,1.40625,0.52734375]).at(-1)',env);
    const expected = [370.28633016902876,-43.575062452228494,183.61709892668773];
    for (let i=0; i<3; i++) assert.ok(Math.abs(endpoint[i]-expected[i]) < 1e-8);
    poll();
    await reply(-1, {pose:null, q:null, feedback_valid:false});
    assert.equal(vm.runInContext('trail.length', env), 0);
});

test('gripper step waits for completion and can always be released', async () => {
    const {get, requests, reply, tick, poll} = await load();
    get('open').onpointerdown(pointer);
    assert.equal(requests[1].tick, 2496);
    await reply(1, {active:true});
    tick();
    assert.equal(requests.length, 2);
    poll();
    await reply(2, {active:false, ticks:[2048,2048,2048,2048,2560,2496]});
    tick();
    assert.equal(requests[3].tick, 2478);
    get('open').onpointerup(pointer);
    assert.equal(requests.at(-1).cmd, 'release');
});

test('automatic startup home displays progress without taking control', async () => {
    const {get, requests, reply, poll, back} = await load({initial:{mode:'checking',lease:false}});
    assert.match(get('link').textContent,/自检/);
    poll();
    await reply(-1,{mode:'homing', lease:false, startup_home:true, active:true});
    assert.match(get('link').textContent,/自动回位/);
    assert.ok(back.disabled && get('rearm').disabled && !get('stop').disabled);
    poll();
    await reply(-1,{mode:'ready',lease:false});
    assert.equal(get('rearm').disabled,false);
    assert.ok(requests.every(r=>r.cmd==='status_fast'));
});

test('only an explicit press can rearm a healthy idle device', async () => {
    const {get, back, requests, reply, poll} = await load();
    poll();
    await reply(1, {mode:'ready', lease:false});
    assert.equal(back.disabled, true);
    assert.equal(requests.length, 2);
    assert.equal(get('rearm').disabled, false);
    get('rearm').onclick();
    assert.equal(requests.at(-1).cmd, 'rearm');
    await reply(-1, {epoch:'e2'});
    assert.equal(back.disabled, false);
    poll();
    await reply(-1, {mode:'fault', lease:false, fault:'jog_timeout'});
    assert.equal(get('rearm').disabled, true);
    assert.equal(back.disabled, true);
});

test('MoveL defaults to horizontal and supports preserving the measured pitch', async () => {
    const {get, requests, reply, poll} = await load();
    const pose = [365, -40, 193, 7.295];
    poll();
    await reply(-1, {pose});
    get('readb').onclick();
    get('movel').onclick();
    assert.deepEqual(requests.at(-1).pose, [365, -40, 193, 0]);
    await reply(-1, {pose});
    get('pitchMode').value = 'hold';
    get('movel').onclick();
    assert.deepEqual(requests.at(-1).pose, pose);
});

test('stale polls and a cancelled base hold cannot undo the new session', async () => {
    const {get, requests, reply, poll, env, buttons, tick} = await load();
    const base = buttons.find(b => b.dataset.k === 'j0' && b.dataset.d === '1');
    get('speed').value = '100';
    base.onpointerdown(pointer);
    assert.deepEqual(requests[1].v, [3.51, 0, 0, 0]);
    await reply(1, {active:true});
    poll();
    base.onpointercancel(pointer);
    await reply(3, {epoch:'e2'});
    await reply(2, {active:true});
    tick();
    assert.equal(requests.length, 4);
    assert.equal(vm.runInContext('state.epoch',env),'e2');
});

test('a lost status reply cancels the hold, even if Jog is still in flight', async () => {
    const {requests, reply, poll, back, tick} = await load();
    back.onpointerdown(pointer);
    poll();
    await reply(2, {}, 'serial_timeout');
    assert.equal(requests.at(-1).cmd, 'release');
    assert.equal(requests.at(-1).epoch, 'e1');
    tick();
    assert.equal(requests.length, 4);
});

test('hard stop is independent of a pending release or move response', async () => {
    const {requests, reply, get, env, back} = await load();
    back.onpointerdown(pointer);
    back.onpointerup(pointer);
    get('stop').onclick();
    assert.deepEqual(requests.map(r => r.cmd), ['status_fast','tcp','release','stop']);
    await reply(3, {epoch:'e3', mode:'ready', lease:false});
    await reply(2, {epoch:'e2'});
    await reply(1, {active:true});
    assert.equal(vm.runInContext('state.epoch',env),'e3');
    assert.equal(back.disabled,true);
});

test('tracking errors show the measured offset and end the press', async () => {
    const {get, back, requests, reply, tick} = await load();
    back.onpointerdown(pointer);
    await reply(1, {active:true, tcp_tracking:{lateral_mm:1.978, pitch_deg:.351, reduced:true}});
    assert.match(get('tracking').textContent, /1\.98 mm/);
    assert.match(get('tracking').textContent, /减速/);
    tick();
    await reply(2, {last_error:'tcp_tracking_error', epoch:'e2',
        tcp_tracking:{lateral_mm:2.966, pitch_deg:.527, reduced:false}});
    assert.match(get('fault').textContent, /偏差/);
    assert.equal(requests.at(-1).cmd, 'release');
    tick();
    assert.equal(requests.filter(r => r.cmd === 'tcp').length, 2);
});

test('first failed status explains the service address and retry only reads status', async () => {
    const {get, requests, reply, back} = await load({initialError:'HTTP 503'});
    assert.match(get('link').textContent, /后台/);
    assert.match(get('fault').textContent, /127\.0\.0\.1:8765/);
    assert.match(get('log').textContent, /HTTP 503/);
    assert.equal(get('reconnect').disabled, true);
    assert.equal(back.disabled, true);
    get('retry').onclick();
    assert.deepEqual(requests.map(r => r.cmd), ['status_fast', 'status_fast']);
    await reply(-1, {mode:'ready', lease:false});
    assert.equal(get('rearm').disabled, false);
    assert.equal(back.disabled, true);
});

test('serial loss clears cached pose and reconnect never sends rearm or movement', async () => {
    const {get, requests, reply, poll, back} = await load();
    poll();
    await reply(1, {mode:'disconnected', fault:'serial_disconnected:serial_timeout',
        lease:null, can_reconnect:true, serial_port:'COM17', verified:true, tcp_tracking:{lateral_mm:3, pitch_deg:1}});
    assert.match(get('link').textContent, /串口/);
    assert.match(get('fault').textContent, /COM17/);
    assert.equal(get('ticks').textContent, '—');
    assert.equal(get('pitch').textContent, '—');
    assert.equal(get('tracking').hidden, true);
    assert.equal(get('readb').disabled, true);
    assert.equal(get('rearm').disabled, true);
    assert.equal(get('reconnect').disabled, false);
    get('reconnect').onclick();
    get('reconnect').onclick();
    assert.equal(get('reconnect').disabled, true);
    assert.equal(requests.at(-1).epoch, 'e1');
    await reply(-1, {mode:'ready', lease:false, epoch:'e2'});
    assert.deepEqual(requests.map(r => r.cmd), ['status_fast','status_fast','reconnect']);
    assert.equal(get('rearm').disabled, false);
    assert.equal(back.disabled, true);
});

test('reconnect requires an explicit server capability and cannot override a fault', async () => {
    for (const initial of [{mode:'disconnected'}, {mode:'fault', fault:'jog_timeout', can_reconnect:true}]) {
        const {get, requests} = await load({initial});
        assert.equal(get('reconnect').disabled, true);
        get('reconnect').onclick();
        assert.equal(requests.length, 1);
    }
});

test('failed reconnect reads the new epoch before allowing a second attempt', async () => {
    const offline = {mode:'disconnected', fault:'serial_disconnected:serial_timeout',
        lease:null, can_reconnect:true, serial_port:'COM17'};
    const {get,requests,reply} = await load({initial:offline});
    get('reconnect').onclick();
    await reply(1, {}, 'port_missing');
    assert.equal(requests.at(-1).cmd,'status_fast');
    assert.equal(get('reconnect').disabled,true);
    await reply(2, {...offline,epoch:'e2'});
    get('reconnect').onclick();
    assert.equal(requests.at(-1).epoch,'e2');
    assert.equal(requests.at(-1).cmd,'reconnect');
});

test('legacy webviews can read status without AbortSignal.timeout', async () => {
    const {get, requests, poll} = await load({legacy:true});
    assert.equal(get('link').textContent, '实机手动控制');
    poll();
    assert.equal(requests.length, 2);
});

test('a failed stop without a cached state never claims a verified stop', async () => {
    const {get, requests, reply, poll} = await load({initialError:'HTTP 503'});
    get('stop').onclick();
    assert.equal(requests.at(-1).cmd, 'stop');
    await reply(-1, {}, 'HTTP 503');
    assert.match(get('fault').textContent, /未能确认停止/);
    assert.equal(get('retry').disabled, false);
    poll();
    await reply(-1, {mode:'ready', lease:false, verified:false});
    assert.match(get('fault').textContent, /未能确认停止/);
    poll();
    await reply(-1, {mode:'ready', lease:false, verified:true});
    assert.equal(get('fault').hidden, true);
});

test('serial loss during a hold cancels the timer before allowing explicit reconnect', async () => {
    const {get, requests, back, tick, reply, poll} = await load();
    back.onpointerdown(pointer);
    poll();
    await reply(2, {mode:'disconnected', fault:'serial_disconnected:serial_timeout',
        lease:null, can_reconnect:true, serial_port:'COM17'});
    assert.equal(get('reconnect').disabled,true);
    assert.equal(requests.at(-1).cmd,'release');
    await reply(3, {}, 'serial_timeout');
    await reply(1, {active:true});
    tick();
    assert.equal(get('reconnect').disabled,false);
    assert.equal(back.disabled,true);
    assert.equal(get('ticks').textContent,'—');
    assert.equal(requests.length,4);
});

test('localhost uses the same-origin service and gets the standby controls', async () => {
    const {get,requests} = await load({location:{protocol:'http:',hostname:'localhost',port:'8765'},
        initial:{mode:'ready',lease:false}});
    assert.deepEqual(requests.map(r => r.cmd), ['status_fast']);
    assert.equal(get('rearm').disabled,false);
});

test('a local file or mismatched origin gives the service URL without sending commands', async () => {
    for (const location of [{protocol:'file:', hostname:''}, {protocol:'http:', hostname:'example.org', port:'8765'}]) {
        const {get, requests} = await load({location});
        assert.equal(requests.length, 0);
        assert.match(get('fault').textContent,/http:\/\/127\.0\.0\.1:8765/);
    }
});
