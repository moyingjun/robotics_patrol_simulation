// Run from the repository root: node --experimental-vm-modules --test frontend/round-session.test.mjs
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { setImmediate } from "node:timers/promises";
import { test } from "node:test";
import { createContext, SourceTextModule } from "node:vm";

const sharedURL = new URL("./session/static/rack-labels.js", import.meta.url);
const mapURL = new URL("./session/static/mapview.js", import.meta.url);
const ledgerURL = new URL("./round-session.js", import.meta.url);
const resolve = (specifier, importer) => new URL(specifier, importer.identifier);
async function sourceModule(url, context) {
  return new SourceTextModule(await readFile(url, "utf8"), { context, identifier: url.href });
}

test("all 16 positions use the same map and ledger rack names", async () => {
  const context = createContext();
  const shared = await sourceModule(sharedURL, context);
  const map = await sourceModule(mapURL, context);
  await map.link((specifier, importer) => {
    assert.equal(resolve(specifier, importer).href, sharedURL.href);
    return shared;
  });
  await map.evaluate();
  const { describeSlot, rackLabel } = shared.namespace;
  const racks = [["A1", "A"], ["A2", "B"], ["B2", "C"], ["B1", "D"]];
  const cells = [["L1-C1", "下层左格"], ["L1-C2", "下层右格"],
    ["L2-C1", "上层左格"], ["L2-C2", "上层右格"]];
  for (const [rack, label] of racks) {
    assert.equal(map.namespace.displayRack(rack), label);
    for (const [cell, position] of cells) {
      const id = rack + "-" + cell;
      assert.equal(map.namespace.displaySlot(id), label + "-" + cell);
      assert.equal(describeSlot(id), label + " 架 · " + position);
    }
  }
  assert.equal(rackLabel("B2"), "C");
  assert.equal(rackLabel("B1"), "D");
  for (const unknown of ["C-L2-C2", "Z9-L1-C1", "B2-L3-C1", "B2-L2-C9", " B2-L2-C2", "B2-L2-C2\n", "constructor"]) {
    assert.equal(describeSlot(unknown), null);
    assert.equal(map.namespace.displaySlot(unknown), unknown);
  }
  assert.equal(rackLabel("constructor"), null);
  assert.equal(describeSlot(undefined), null);
});

class Element {
  constructor(tag) {
    this.tag = tag;
    this.children = [];
    this.attrs = {};
    this.dataset = {};
    this.style = {};
    this.textContent = "";
    this.open = false;
  }
  append(node) { this.children.push(node); node.parent = this; }
  remove() { this.parent.children = this.parent.children.filter(node => node !== this); }
  replaceChildren() { this.children = []; }
  setAttribute(key, value) { this.attrs[key] = value; }
  addEventListener(type, listener) { this[type] = listener; }
  get value() { return this.selectedValue ?? this.children[0]?.value ?? ""; }
  set value(value) { this.selectedValue = value; }
  querySelectorAll() { return descendants(this).filter(node => node.tag === "details" && node.open); }
}

function descendants(node) {
  return node.children.flatMap(child => [child, ...descendants(child)]);
}

function visibleText(node) {
  const children = node.tag === "details" && !node.open ? node.children.slice(0, 1) : node.children;
  return [node.textContent, ...children.map(visibleText)].join(" ");
}

async function expand(node) {
  node.open = true;
  await node.toggle?.();
}

test("terminal history labels, original evidence URLs and stock values", async () => {
  const run = "w26717b_20261203T120000_abcdef01";
  const task = "0123456789abcdef0123456789abcdef";
  const internalSlot = "B2-L2-C2";
  const unknownSlot = "B1-L3-C1";
  const identity = "warehouse-identity-0123456789abcdef";
  const capture = "23abcdef45678901abcdef45";
  const prefix = "/api/round/" + run;
  const panel = new Element("div");
  const requests = [];
  const generated = "2026-12-03T12:24:36Z";
  const data = {
    "/api/round/session": {state: "FAILED", message: "历史可读", recovery_allowed: true, round_id: "round-original"},
    "/api/round/history": [{
      run_id: run, archived: true, scene: "stock", report: true, clean_shutdown: true,
      scene_result: {edit: {slot: internalSlot, identity}},
      tasks: [{task_id: task, task_state: "COMPLETED", generated_at: generated,
        counts: {correct: 1, wrong: 0, empty: 0, abnormal: 0, unobserved: 1}, arrived: ["obs_B2"]}],
    }],
    [prefix + "/slots/" + task]: {slots: [
      {slot_id: internalSlot, status: "OCCUPIED", observation: {sim_time_s: 2.5},
        verification: {identity, details: {name: "扳手套装"}}, photo: {capture_id: capture}},
      {slot_id: unknownSlot, status: "UNOBSERVED"},
    ]},
    "/api/round/catalog": {slots: [internalSlot, unknownSlot], bins: {}},
  };
  const context = createContext({
    document: {getElementById: id => id === "round-session" ? panel : null, createElement: tag => new Element(tag)},
    window: {addEventListener() {}},
    setTimeout() {},
    AbortSignal, URLSearchParams,
    async fetch(path, options) {
      requests.push({path, options});
      assert.ok(path in data || path === "/api/round/next", path);
      return {ok: true, json: async () => data[path]};
    },
  });
  const shared = await sourceModule(sharedURL, context);
  const ledger = new SourceTextModule(await readFile(ledgerURL, "utf8"), {
    context, identifier: "http://fixture.test/round-session.js",
    async importModuleDynamically(specifier) {
      assert.equal(specifier, "/defense-panel.js");
      const unrelatedPanel = new SourceTextModule("", { context });
      await unrelatedPanel.link(() => assert.fail("unexpected defense panel import"));
      await unrelatedPanel.evaluate();
      return unrelatedPanel;
    },
  });
  await ledger.link((specifier, importer) => {
    assert.equal(resolve(specifier, importer).href, "http://fixture.test/static/rack-labels.js");
    return shared;
  });
  await ledger.evaluate();
  await setImmediate();

  const all = () => descendants(panel);
  const bySummary = (pattern) => all().find(node => node.tag === "details" && pattern.test(node.children[0].textContent));
  const history = bySummary(/^观测台账/);
  const round = bySummary(/^历史轮次/);
  const taskCard = bySummary(/^正常完成/);
  const time = new Intl.DateTimeFormat("zh-CN", {timeZone: "Asia/Shanghai", dateStyle: "short", timeStyle: "medium"})
    .format(new Date(generated));
  assert.equal(round.children[0].textContent, "历史轮次 · 编辑下一轮货位 · " + time);
  assert.equal(taskCard.children[0].textContent, "正常完成 · " + time);
  await expand(history);
  await expand(round);
  await expand(taskCard);
  const slotCard = bySummary(/^C 架/);
  assert.equal(slotCard.children[0].textContent, "C 架 · 上层右格 · 有货 · 仿真 2.5 秒");
  const unknownCard = bySummary(/^位置未识别/);
  assert.equal(unknownCard.children[0].textContent, "位置未识别 · 未观测");
  await expand(slotCard);
  await expand(unknownCard);
  const image = all().find(node => node.tag === "img");
  assert.equal(image.alt, "C 架 · 上层右格的现场照片");
  assert.equal(image.src, prefix + "/photo/" + task + "?slot=" + internalSlot + "&capture=" + capture);
  assert.deepEqual(all().filter(node => node.tag === "a").map(node => node.href),
    [prefix + "/report", prefix + "/brief/" + task]);
  for (const id of [run, task.slice(0, 8), internalSlot, unknownSlot, identity, capture]) {
    assert.ok(!visibleText(history).includes(id), id);
  }
  for (const [card, id] of [[round, run], [taskCard, task], [slotCard, identity], [unknownCard, unknownSlot]]) {
    const tech = card.children.find(node => node.children[0]?.textContent === "技术详情");
    assert.equal(tech.open, false);
    await expand(tech);
    assert.ok(visibleText(tech).includes(id), id);
  }

  const select = label => all().find(node => node.attrs["aria-label"] === label);
  const scene = select("下一轮场景");
  scene.value = "stock";
  await scene.onchange();
  const stock = select("要编辑的货位");
  assert.deepEqual(stock.children.map(node => [node.textContent, node.value]), [["C 架 · 上层右格", internalSlot]]);
  const next = all().find(node => node.id === "next-round");
  stock.value = unknownSlot;
  await next.onclick();
  assert.ok(!requests.some(request => request.path === "/api/round/next"));
  stock.value = internalSlot;
  await next.onclick();
  const nextRequest = requests.find(request => request.path === "/api/round/next");
  assert.equal(nextRequest.options.method, "POST");
  assert.deepEqual(JSON.parse(nextRequest.options.body), {
    round_id: "round-original", scene: "stock", edit: {slot: internalSlot, identity: null},
  });
});
