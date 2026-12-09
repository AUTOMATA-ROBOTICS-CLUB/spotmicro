#pragma once
// The web page the robot serves at http://192.168.4.1/ on its WiFi access
// point. Each button and slider sends the matching serial command to /cmd
// (e.g. "b 150", "t 0 5 0", "w 30 0 0"); the reply is the body pose and
// stride the robot is heading for, plus any message, such as a move refused
// for being out of reach.

static const char ROBOT_PAGE[] = R"html(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>SpotMicro</title>
<style>
  :root { --bg: #f4f4f2; --card: #fff; --text: #1d1d1b; --muted: #6b6b66;
          --accent: #2f6f4f; --warn: #a33a2a; --line: #dcdcd6; }
  @media (prefers-color-scheme: dark) {
    :root { --bg: #161615; --card: #22221f; --text: #ecece6; --muted: #9a9a92;
            --accent: #6cc093; --warn: #f0826f; --line: #383834; }
  }
  * { box-sizing: border-box; }
  body { margin: 0; padding: 16px; background: var(--bg); color: var(--text);
         font: 16px/1.4 system-ui, sans-serif; }
  main { max-width: 520px; margin: 0 auto; }
  h1 { font-size: 20px; margin: 0 0 4px; }
  #status { color: var(--muted); margin: 0 0 16px; min-height: 1.4em; }
  #status.warn { color: var(--warn); }
  .buttons { display: grid; grid-template-columns: repeat(4, 1fr); gap: 8px;
             margin-bottom: 16px; }
  button { padding: 12px 0; border: 1px solid var(--line); border-radius: 8px;
           background: var(--card); color: var(--text); font: inherit;
           cursor: pointer; }
  button.main { background: var(--accent); border-color: var(--accent);
                color: var(--bg); }
  button.stop, button.level { width: 100%; margin-top: 12px; }
  button:disabled { opacity: .5; cursor: default; }
  section { background: var(--card); border: 1px solid var(--line);
            border-radius: 8px; padding: 12px 14px; margin-bottom: 12px; }
  h2 { font-size: 14px; margin: 0 0 6px; color: var(--muted);
       text-transform: uppercase; letter-spacing: .04em; }
  label { display: grid; grid-template-columns: 1fr auto; margin-top: 8px; }
  label span:last-child { font-variant-numeric: tabular-nums; }
  input[type=range] { grid-column: 1 / 3; width: 100%; accent-color: var(--accent); }
  small { color: var(--muted); }
</style>
</head>
<body>
<main>
  <h1>SpotMicro</h1>
  <p id="status">connecting...</p>
  <div class="buttons">
    <button class="main" data-cmd="h">Stand</button>
    <button data-cmd="z">Rest</button>
    <button data-cmd="c">Centre</button>
    <button data-cmd="o">Off</button>
  </div>
  <section>
    <h2>Walk <small>per step</small></h2>
    <label><span>Forward</span><span id="walkForward-value"></span>
      <input type="range" id="walkForward" step="5" data-group="w"></label>
    <label><span>Sideways <small>+ left</small></span><span id="walkLeft-value"></span>
      <input type="range" id="walkLeft" step="5" data-group="w"></label>
    <label><span>Turn <small>+ left</small></span><span id="walkTurn-value"></span>
      <input type="range" id="walkTurn" step="1" data-group="w"></label>
    <button class="stop" data-cmd="w">Stop walking</button>
  </section>
  <section>
    <h2>Level <small>GY-87</small></h2>
    <small>Holds the body at the Tilt angles below, measured against gravity,
      so it stays level on a slope.</small>
    <button class="level" id="level" data-cmd="l">Level: off</button>
  </section>
  <section>
    <h2>Height</h2>
    <label><span>Body height</span><span id="height-value"></span>
      <input type="range" id="height" step="1" data-group="b"></label>
  </section>
  <section>
    <h2>Shift</h2>
    <label><span>Forward</span><span id="forward-value"></span>
      <input type="range" id="forward" step="1" data-group="s"></label>
    <label><span>Left</span><span id="left-value"></span>
      <input type="range" id="left" step="1" data-group="s"></label>
  </section>
  <section>
    <h2>Tilt</h2>
    <label><span>Pitch <small>+ nose up</small></span><span id="pitch-value"></span>
      <input type="range" id="pitch" step="0.5" data-group="t"></label>
    <label><span>Roll <small>+ right side down</small></span><span id="roll-value"></span>
      <input type="range" id="roll" step="0.5" data-group="t"></label>
    <label><span>Yaw <small>+ nose left</small></span><span id="yaw-value"></span>
      <input type="range" id="yaw" step="0.5" data-group="t"></label>
  </section>
  <section>
    <h2>Gait</h2>
    <label><span>Step height</span><span id="stepHeight-value"></span>
      <input type="range" id="stepHeight" step="1" data-group="g"></label>
    <label><span>Steps per second</span><span id="stepRate-value"></span>
      <input type="range" id="stepRate" step="0.1" data-group="g"></label>
  </section>
</main>
<script>
const fields = ["walkForward", "walkLeft", "walkTurn", "height", "forward",
                "left", "roll", "pitch", "yaw", "stepHeight", "stepRate"];
const units = {walkForward: " mm", walkLeft: " mm", walkTurn: "°",
               height: " mm", forward: " mm", left: " mm", roll: "°",
               pitch: "°", yaw: "°", stepHeight: " mm",
               stepRate: "/s"};
const slider = id => document.getElementById(id);
const status = document.getElementById("status");

function showValue(id) {
  slider(id + "-value").textContent = slider(id).value + units[id];
}

// The serial command for a slider group, from the current slider values.
function groupCommand(group) {
  const v = id => slider(id).value;
  if (group === "w") return "w " + v("walkForward") + " " + v("walkLeft") + " " + v("walkTurn");
  if (group === "b") return "b " + v("height");
  if (group === "s") return "s " + v("forward") + " " + v("left");
  if (group === "g") return "g " + v("stepHeight") + " " + v("stepRate");
  return "t " + v("roll") + " " + v("pitch") + " " + v("yaw");
}

// One request at a time; while one is out, only the newest command waits.
let busy = false, waiting = null;
async function send(cmd, syncSliders) {
  if (busy) { waiting = [cmd, syncSliders]; return; }
  busy = true;
  try {
    const reply = await fetch("/cmd?c=" + encodeURIComponent(cmd));
    show(await reply.json(), syncSliders);
  } catch (e) {
    status.textContent = "no connection to the robot";
    status.className = "warn";
  }
  busy = false;
  if (waiting) { const [c, s] = waiting; waiting = null; send(c, s); }
}

function setRange(id, min, max) { slider(id).min = min; slider(id).max = max; }

// Shows the robot's reply. Sliders are set from it after a button, or when a
// command was refused, so they always show what the robot is really doing.
function show(state, syncSliders) {
  const l = state.limits;
  setRange("walkForward", -l.stride, l.stride);
  setRange("walkLeft", -l.sideStride, l.sideStride);
  setRange("walkTurn", -l.turn, l.turn);
  setRange("height", l.minHeight, l.maxHeight);
  for (const id of ["forward", "left"]) setRange(id, -l.shift, l.shift);
  for (const id of ["roll", "pitch", "yaw"]) setRange(id, -l.tilt, l.tilt);
  setRange("stepHeight", l.minStepHeight, l.maxStepHeight);
  setRange("stepRate", l.minStepRate, l.maxStepRate);
  if (syncSliders || state.message) {
    for (const id of fields) { slider(id).value = state[id]; showValue(id); }
  }
  const levelButton = document.getElementById("level");
  levelButton.disabled = !state.imu;
  levelButton.textContent = !state.imu ? "Level: no GY-87"
                          : state.level ? "Level: on" : "Level: off";
  levelButton.className = state.level ? "level main" : "level";
  if (state.message) {
    status.textContent = state.message;
    status.className = "warn";
  } else if (!state.on) {
    status.textContent = "servos off - press Stand";
    status.className = "";
  } else {
    const walking = state.walkForward || state.walkLeft || state.walkTurn;
    status.textContent = walking ? "walking" : "standing";
    status.className = "";
  }
}

for (const button of document.querySelectorAll("button"))
  button.onclick = () => send(button.dataset.cmd, true);
for (const id of fields) {
  slider(id).oninput = () => {
    showValue(id);
    send(groupCommand(slider(id).dataset.group), false);
  };
}
send("p", true);
</script>
</body>
</html>
)html";
