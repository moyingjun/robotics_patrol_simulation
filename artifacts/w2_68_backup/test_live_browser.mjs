// Run explicitly during acceptance. This starts a real four-station mission.
import { spawn } from 'node:child_process';
import { mkdtemp, readFile, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';

const expectedRun = process.argv[2];
const recheck = process.argv.includes('--recheck');
const narrow = process.argv.includes('--one-station');
if (!expectedRun) throw new Error('Pass the exact active demo run_id.');
const url = 'http://127.0.0.1:8934/';
const status = await (await fetch(url + 'api/w2/status')).json();
if (status.run_id !== expectedRun) throw new Error('Unexpected live run.');
const chrome = process.env.DEMO_CHROME ||
  'C:/Program Files/Google/Chrome/Application/chrome.exe';
const profile = await mkdtemp(join(tmpdir(), 'w267-browser-'));
const browser = spawn(chrome, ['--headless=new', '--no-first-run', '--window-size=1500,1000',
  '--remote-debugging-port=0', '--user-data-dir=' + profile, url], { stdio: 'ignore', windowsHide: true });
let socket;
const errors = [];

async function until(fn, seconds) {
  const end = Date.now() + seconds * 1000;
  while (Date.now() < end) {
    const result = await fn();
    if (result) return result;
    await delay(350);
  }
  throw new Error('Timed out waiting for workbench state.');
}

try {
  const port = await until(async () => {
    try { return (await readFile(join(profile, 'DevToolsActivePort'), 'utf8')).split('\n')[0]; }
    catch { return null; }
  }, 20);
  const pages = await (await fetch('http://127.0.0.1:' + port + '/json/list')).json();
  socket = new WebSocket(pages.find(page => page.url === url).webSocketDebuggerUrl);
  await new Promise((resolve, reject) => {
    socket.addEventListener('open', resolve, { once: true });
    socket.addEventListener('error', reject, { once: true });
  });
  let id = 0;
  const pending = new Map();
  socket.addEventListener('message', event => {
    const row = JSON.parse(event.data);
    if (row.method === 'Runtime.exceptionThrown') errors.push(row.params.exceptionDetails.text);
    if (row.id && pending.has(row.id)) {
      pending.get(row.id)(row);
      pending.delete(row.id);
    }
  });
  async function send(method, params = {}) {
    const requestId = ++id;
    const result = await new Promise(resolve => {
      pending.set(requestId, resolve);
      socket.send(JSON.stringify({ id: requestId, method, params }));
    });
    if (result.error) throw new Error(JSON.stringify(result.error));
    return result.result;
  }
  async function evaluate(expression) {
    const row = await send('Runtime.evaluate', { expression, returnByValue: true });
    if (row.exceptionDetails) throw new Error(row.exceptionDetails.text);
    return row.result.value;
  }
  async function click(selector) {
    const match = JSON.stringify(selector);
    return evaluate(`(() => {
      const el = document.querySelector(${match});
      if (!el || el.disabled || !el.getClientRects().length) return false;
      el.click();
      return true;
    })()`);
  }
  await send('Runtime.enable');
  await until(() => click('button[data-page="task"]'), 20);
  const title = await evaluate('document.title');
  if (!title.includes('仓储巡检工作台')) throw new Error(title);
  if (process.argv.includes('--map-check')) {
    const panel = '#w26719-obstacle > div > button';
    const ui = number => `${panel}:nth-of-type(${number})`;
    const readStatus = async () => {
      const row = await (await fetch(url + 'api/w2/status')).json();
      if (row.run_id !== expectedRun) throw new Error('Run changed.');
      return row;
    };
    const isIdle = row => ['IDLE','COMPLETED'].includes(row.patrol?.state);
    if (!isIdle(await readStatus())) throw new Error('Map click acceptance needs a resting robot.');
    if (await evaluate('document.querySelector("#map-follow").dataset.active === "true"')) {
      await click('#map-follow');
    }
    await click('#map-fit');
    await delay(550);
    const map = await (await fetch(url + 'api/w2/telemetry/map')).json();
    const [wx,wy] = [2.65,-0.60];
    const [ox,oy] = map.origin;
    const fx = (wx-ox)/(map.resolution_m*map.width);
    const fy = 1-(wy-oy)/(map.resolution_m*map.height);
    const screen = await evaluate(`(() => {
      const r = document.querySelector("#map-overlay").getBoundingClientRect();
      return {x:r.left+r.width*${fx},y:r.top+r.height*${fy}};
    })()`);
    const mouse = async point => {
      for (const type of ['mousePressed','mouseReleased']) {
        await send('Input.dispatchMouseEvent',{...point,type,button:'left',clickCount:1});
      }
    };
    await until(() => click(ui(1)), 10);
    await mouse(screen);
    try {
      await until(() => click(ui(2)), 14);
    } catch (error) {
      console.error(await evaluate(`JSON.stringify({
        hit: document.elementFromPoint(${screen.x},${screen.y})?.outerHTML.slice(0,180),
        panel: document.querySelector("#w26719-obstacle").innerText
      })`));
      throw error;
    }
    const proof = await until(async () => {
      const o = (await readStatus()).obstacle;
      return o.pose_confirmed && Math.hypot(o.pose_map[0]-wx,o.pose_map[1]-wy)<.03 ? o : null;
    }, 18);
    const capture = await send('Page.captureScreenshot', {format:'png'});
    await writeFile('artifacts/w2_67_22/logs/' + expectedRun + '/browser-map-click.png',Buffer.from(capture.data,'base64'));
    const cube = await until(() => evaluate(`(() => {
      const m = document.querySelector(".obstacle-body");
      if (!m) return null;
      const r = m.getBoundingClientRect();
      return {x:r.left+r.width/2,y:r.top+r.height/2};
    })()`), 10);
    await mouse(cube);
    await until(() => click(ui(3)), 12);
    await until(async () => (await readStatus()).obstacle?.verified_absent === true, 18);
    console.log(JSON.stringify({actual_map_click: true, proof, removed:true, browser_exceptions:errors}));
  } else {
  if (recheck) {
    await until(() => evaluate(`(() => {
      const text = document.querySelector('#voice-text');
      if (!text) return false;
      window.demoVoiceText = [];
      new MutationObserver(() => window.demoVoiceText.push(text.textContent))
        .observe(text, {childList:true, subtree:true, characterData:true});
      return true;
    })()`), 20);
  }
  await until(() => evaluate('document.querySelectorAll("#patrol-scope-options input:checked").length === 4'), 35);
  if (narrow) {
    await evaluate(`(() => {
      for (const el of document.querySelectorAll("#patrol-scope-options input:checked")) {
        if (el.value !== "obs_A1") el.click();
      }
    })()`);
    await until(() => evaluate('document.querySelectorAll("#patrol-scope-options input:checked").length === 1'), 10);
  }
  await until(() => click('#patrol-preview'), 15);
  try {
    let retries = 0;
    await until(async () => {
      const readyToStart = await evaluate('!document.querySelector("#patrol-start").disabled');
      if (readyToStart) {
        const gate = await (await fetch(url + 'api/w2/readiness?mode=AUTO_PATROL')).json();
        if (gate.run_id === expectedRun && !gate.checks?.some(check => check.blocks)) {
          if (await click('#patrol-start')) {
            await delay(400);
            const accepted = await evaluate('document.querySelector("#patrol-note").textContent');
            if (!accepted.includes('启动失败：运行未就绪')) return true;
          }
        }
      }
      const note = await evaluate('document.querySelector("#patrol-note").textContent');
      const transient = /请等待机器人定位、停稳并释放控制权|现场数据还未同步|启动失败：运行未就绪/.test(note);
      if (transient && retries < 2) {
        await delay(2000);
        if (await click('#patrol-preview')) {
          retries++;
          return false;
        }
      }
      if (note.startsWith('预览失败') && (!transient || retries >= 2)) {
        throw new Error(note);
      }
      return false;
    }, 180);
  } catch (error) {
    console.error(await evaluate('document.querySelector("#patrol-note").textContent'));
    throw error;
  }
  const task = await until(async () => {
    const row = await (await fetch(url + 'api/w2/status')).json();
    if (row.run_id !== expectedRun) throw new Error('Run changed during dispatch.');
    return row.patrol?.task_id && row.patrol.task_id !== status.patrol?.task_id ? row.patrol : null;
  }, 35);
  const capture = await send('Page.captureScreenshot', { format: 'png' });
  await writeFile('artifacts/w2_67_22/logs/' + expectedRun + (narrow ? '/browser-narrow.png' : '/browser-patrol.png'),
    Buffer.from(capture.data, 'base64'));
  console.log(JSON.stringify({ run_id: expectedRun, title, task_id: task.task_id,
    state: task.state, browser_exceptions: errors }));
  if (process.argv.includes('--obstacle')) {
    const readStatus = async () => {
      const row = await (await fetch(url + 'api/w2/status')).json();
      if (row.run_id !== expectedRun) throw new Error('Run changed.');
      return row;
    };
    const op = async body => {
      const response = await fetch(url + 'api/w2/demo/obstacle', {
        method: 'POST', headers: {'Content-Type': 'application/json', Origin: url.slice(0,-1)},
        body: JSON.stringify({run_id:expectedRun,...body}),
      });
      const answer = await response.json();
      if (!answer.ok) throw new Error(JSON.stringify(answer));
      return answer;
    };
    const pose_map = [2.65,-0.6];
    await op({op:'check',pose_map});
    await until(async () => (await readStatus()).patrol.stations?.obs_A2 === 'NAVIGATING', 120);
    const spawned = await op({op:'spawn',pose_map,yaw:0});
    console.log(JSON.stringify({spawned}));
    const proof = await until(async () => {
      const row = await readStatus();
      if (['FAILED','ABORTED_SAFE_HOME','INCOMPLETE'].includes(row.patrol.state)) throw new Error(JSON.stringify(row.patrol));
      if (row.obstacle?.status === 'SPAWN_UNVERIFIED' || row.obstacle?.status === 'SPAWN_FAILED') throw new Error(JSON.stringify(row.obstacle));
      return row.obstacle?.detour === 'DETOUR_COMPLETE' && row.obstacle?.lidar_confirmed
        && row.obstacle?.costmap_confirmed ? row.obstacle : null;
    }, 120);
    const capture = await send('Page.captureScreenshot', {format:'png'});
    await writeFile('artifacts/w2_67_22/logs/' + expectedRun + '/browser-detour.png',
      Buffer.from(capture.data,'base64'));
    await op({op:'remove',entity:proof.entity});
    await until(async () => (await readStatus()).obstacle?.verified_absent === true, 20);
    await until(async () => (await readStatus()).patrol.state === 'COMPLETED', 230);
    console.log(JSON.stringify({detour:proof, removed:true, mission:'COMPLETED'}));
  }
  if (recheck) {
    async function terminal(taskId, seconds) {
      return until(async () => {
        const row = await (await fetch(url + 'api/w2/status')).json();
        if (row.run_id !== expectedRun) throw new Error('Run changed.');
        if (row.patrol?.task_id !== taskId) return null;
        if (['FAILED', 'INCOMPLETE', 'ABORTED_SAFE_HOME', 'STOPPED'].includes(row.patrol.state)) {
          throw new Error('Mission ended with ' + row.patrol.state);
        }
        return row.patrol.state === 'COMPLETED' ? row.patrol : null;
      }, seconds);
    }
    await terminal(task.task_id, 320);
    const slot = narrow ? 'B1-L1-C1' : 'A1-L1-C1';
    const request = JSON.stringify('请补检 ' + slot + ' 这一个货位，完成后返回 HOME。');
    await until(() => evaluate(`(() => {
      const el = document.querySelector('#recheck-input');
      if (!el || el.disabled) return false;
      el.value = ${request};
      el.dispatchEvent(new Event('input', {bubbles:true}));
      return true;
    })()`), 25);
    await until(() => click('#recheck-preview'), 20);
    const previewText = await until(async () => {
      const row = await evaluate(`({
        ready: !document.querySelector("#recheck-confirm").disabled,
        text: document.querySelector("#recheck-summary").innerText,
        status: document.querySelector("#recheck-status").innerText
      })`);
      if (row.status.includes('失败') || row.status.includes('拒绝')) throw new Error(row.status);
      return row.ready && row.text.includes(slot) ? row.text : null;
    }, 55);
    await click('#recheck-confirm');
    const recheckTask = await until(async () => {
      const row = await (await fetch(url + 'api/w2/status')).json();
      if (row.run_id !== expectedRun) throw new Error('Run changed.');
      return row.patrol?.task_id && row.patrol.task_id !== task.task_id ? row.patrol.task_id : null;
    }, 30);
    await terminal(recheckTask, 140);
    const voiceText = await evaluate('window.demoVoiceText');
    if (!voiceText.some(note => /巡检|返航|观察点/.test(note))) throw new Error('No Chinese mission event text.');
    await until(() => click('#stop-button'), 10);
    await until(() => click('#stop-confirm'), 10);
    await until(async () => {
      const row = await (await fetch(url + 'api/w2/status')).json();
      return row.run_id === expectedRun && row.system?.stop_latched === true;
    }, 20);
    console.log(JSON.stringify({ recheck_task_id: recheckTask, preview: previewText,
      state: 'COMPLETED', web_stop_latched: true, voice_events_zh: voiceText, browser_exceptions: errors }));
  }
  }
} finally {
  socket?.close();
  browser.kill();
}
