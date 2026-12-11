// Exercise the actual heartbeat sender with a fake browser/API; no network.
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const html = fs.readFileSync(path.join(__dirname, "index.html"), "utf8");
const script = html.match(/<script>([\s\S]*?)<\/script>/)[1];
new vm.Script(script); // Parse the full page script as well.
const sender = script.slice(script.indexOf("function sendCmd()"), script.indexOf("setInterval(sendCmd"));
const calls = [];
const values = { "#pvx": ".02", "#pvy": ".03", "#pwz": ".1" };
const context = vm.createContext({ commandToken: null, commandGeneration: 2, pErr: "", pol: { mode: "live" },
  $: key => ({ value: values[key] }), P: (endpoint, body) => { calls.push({ endpoint, body }); return Promise.resolve({}); } });
vm.runInContext(sender, context);
vm.runInContext(script.slice(script.indexOf("function updateCommandOwnership"), script.indexOf("async function pollPolicy")), context);
(async () => {
  vm.runInContext("sendCmd()", context);
  assert.equal(calls.length, 0, "observer page must not send stale sliders");
  context.commandToken = "owned-run";
  vm.runInContext("sendCmd()", context);
  assert.equal(calls.length, 1);
  assert.equal(calls[0].body.command_token, "owned-run");
  assert.equal(calls[0].body.vx, .02);
  context.pol.mode = "idle";
  vm.runInContext("sendCmd()", context);
  assert.equal(calls.length, 1, "idle page must not refresh a command");
  context.pol.mode = "live";
  context.P = () => Promise.reject(new Error("expired run"));
  vm.runInContext("sendCmd()", context);
  await Promise.resolve();
  assert.equal(context.commandToken, null);
  assert.equal(context.pErr, "expired run");
  context.commandToken = "new-run";
  vm.runInContext("updateCommandOwnership({mode:'idle',command_generation:1})", context);
  assert.equal(context.commandToken, "new-run", "delayed old idle poll must not revoke the new owner");
  vm.runInContext("updateCommandOwnership({mode:'idle',command_generation:2})", context);
  assert.equal(context.commandToken, null);
  console.log("PASS observer/owner/idle/revoked-token browser command behavior");
})().catch(error => { console.error(error); process.exitCode = 1; });
