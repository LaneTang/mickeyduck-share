import { Action, Ros, Service, Topic } from "roslib";

const el = (id) => document.getElementById(id);
const motion = ["walk", "turn", "stand", "look", "nod", "home", "joint", "relax"];
const joints = ["left_hip_yaw","left_hip_roll","left_hip_pitch","left_knee","left_ankle",
  "neck_pitch","head_pitch","head_yaw","head_roll","mouth",
  "right_hip_yaw","right_hip_roll","right_hip_pitch","right_knee","right_ankle"];
for (const name of joints) el("joint-name").add(new Option(name, name));
function record(message) {
  const item = document.createElement("li");
  item.textContent = message;
  el("history").prepend(item);
  if (el("history").children.length > 50) el("history").lastChild.remove();
}

function connect() {
  const ros = new Ros();
  const session = crypto.randomUUID().replaceAll("-", "");
  let challenge = "", confirmed = -Infinity, goal;
  const pending = new Map();
  const topic = (name, messageType) => new Topic({
    ros, name, messageType, reconnect_on_close: false, queue_length: 1, queue_size: 1,
  });
  const echo = topic("/console/heartbeat", "std_msgs/msg/String");
  const task = topic("/task", "std_msgs/msg/String");
  const action = new Action({ros, name: "/primitive", actionType: "duck_interfaces/action/Primitive"});
  const estop = new Service({ros, name: "/estop", serviceType: "std_srvs/srv/Trigger"});
  function refresh() {
    const fresh = ros.isConnected && performance.now() - confirmed < 150;
    el("link").textContent = fresh ? "Heartbeat live" : ros.isConnected ? "Waiting for heartbeat" : "Disconnected";
    for (const name of motion) el(name).disabled = !fresh || !!goal;
    el("stop").disabled = !ros.isConnected || !goal;
    el("estop").disabled = el("send").disabled = !ros.isConnected;
  }
  const timer = setInterval(refresh, 60);
  ros.on("connection", () => {
    echo.advertise();
    topic("/console/heartbeat_ack", "std_msgs/msg/String").subscribe(msg => {
      const [sender, key] = msg.data.split("/");
      if (sender === session && pending.has(key)) {
        confirmed = Math.max(confirmed, pending.get(key));
        refresh();
      }
    });
    topic("/console/challenge", "std_msgs/msg/String").subscribe(msg => {
      if (!ros.isConnected) return;
      challenge = msg.data;
      const now = performance.now();
      for (const [key, sent] of pending) if (now - sent >= 150) pending.delete(key);
      pending.set(challenge, now);
      echo.publish({data: session + "/" + challenge});
      refresh();
    });
    topic("/robot_state", "duck_interfaces/msg/RobotState").subscribe(msg => {
      const volts = Number.isFinite(msg.battery_voltage) ? msg.battery_voltage.toFixed(1) + " V" : "";
      const tilt = Number.isFinite(msg.tilt) ? "tilt " + (msg.tilt * 180 / Math.PI).toFixed(1) + "°" : "";
      el("state").textContent = [msg.mode, msg.active_primitive, volts, tilt].filter(Boolean).join(" · ");
      el("sensors").textContent = msg.sensor_names.map((name,i) =>
        name + " " + msg.sensor_health[i] + " (" + msg.sensor_rate_hz[i].toFixed(0) + " Hz)").join(" · ");
    });
    topic("/camera/image/compressed", "sensor_msgs/msg/CompressedImage").subscribe(msg => {
      el("camera").src = "data:image/jpeg;base64," + msg.data;
      el("camera").hidden = false;
    });
    topic("/tof/range", "sensor_msgs/msg/Range").subscribe(msg => {
      el("range").textContent = Number.isFinite(msg.range) ? msg.range.toFixed(2) + " m" : "No target";
    });
    topic("/planner/log", "std_msgs/msg/String").subscribe(msg => record(msg.data));
  });
  for (const name of motion) el(name).onclick = () => {
    if (goal || !ros.isConnected || performance.now() - confirmed >= 150) return;
    const args = {};
    const fields = {walk: ["speed","duration"], turn: ["angle"], look: ["yaw","pitch"],
                    nod: ["times"], joint: ["joint-angle"]}[name] || [];
    if (name === "joint") args.name = el("joint-name").value;
    for (const key of fields) {
      if (!el(key).reportValidity() || !Number.isFinite(el(key).valueAsNumber)) return;
      args[key === "joint-angle" ? "angle" : key] = el(key).valueAsNumber;
    }
    const finished = result => {
      goal = undefined;
      record(name + " · " + (typeof result === "string" ? result : JSON.stringify(result)));
      refresh();
    };
    goal = action.sendGoal({name, args_json: JSON.stringify(args), console_session: session, challenge},
                           finished, undefined, finished);
    record(name + " requested");
    refresh();
  };
  el("stop").onclick = () => { if (ros.isConnected && goal) action.cancelGoal(goal); };
  el("estop").onclick = () => {
    if (ros.isConnected) estop.callService({}, reply => record("E-stop · " + reply.message), record);
  };
  el("task").onsubmit = event => {
    event.preventDefault();
    if (ros.isConnected) task.publish({data: el("text").value});
  };
  ros.on("close", () => {
    clearInterval(timer);
    confirmed = -Infinity;
    refresh();
    el("state").textContent = "Telemetry disconnected";
    el("sensors").textContent = "";
    el("camera").hidden = true;
    el("range").textContent = "Waiting for ToF";
    setTimeout(connect, 1000);
  });
  ros.on("error", () => { el("link").textContent = "Tunnel unavailable"; });
  ros.connect("ws://127.0.0.1:9090");
}
connect();
