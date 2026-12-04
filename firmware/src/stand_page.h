#pragma once
// The web page stand serves at http://192.168.4.1/ on its WiFi access point.
// Each button and slider sends the matching serial command to /cmd (e.g.
// "b 150", "t 0 5 0"); the reply is the body pose the robot is heading for,
// plus any message, such as a move refused for being out of reach.

static const char STAND_PAGE[] = R"html(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>SpotMicro stand</title>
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
  <h1>SpotMicro stand</h1>
  <p id="status">connecting...</p>
  <div class="buttons">
    <button class="main" data-cmd="h">Stand</button>
    <button data-cmd="z">Rest</button>
    <button data-cmd="c">Centre</button>
    <button data-cmd="o">Off</button>
  </div>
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
</main>
<script>
const fields = ["height", "forward", "left", "roll", "pitch", "yaw"];
const units = {height: " mm", forward: " mm", left: " mm",
               roll: "°", pitch: "°", yaw: "°"};
const slider = id => document.getElementById(id);
const status = document.getElementById("status");

function showValue(id) {
  slider(id + "-value").textContent = slider(id).value + units[id];
}

// The serial command for a slider group, from the current slider values.
function groupCommand(group) {
  const v = id => slider(id).value;
  if (group === "b") return "b " + v("height");
  if (group === "s") return "s " + v("forward") + " " + v("left");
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

// Shows the robot's reply. Sliders are set from it after a button, or when a
// move was refused, so they always show where the body is really going.
function show(state, syncSliders) {
  slider("height").min = state.limits.minHeight;
  slider("height").max = state.limits.maxHeight;
  for (const id of ["forward", "left"]) {
    slider(id).min = -state.limits.shift; slider(id).max = state.limits.shift;
  }
  for (const id of ["roll", "pitch", "yaw"]) {
    slider(id).min = -state.limits.tilt; slider(id).max = state.limits.tilt;
  }
  if (syncSliders || state.message) {
    for (const id of fields) { slider(id).value = state[id]; showValue(id); }
  }
  if (state.message) {
    status.textContent = state.message;
    status.className = "warn";
  } else {
    status.textContent = state.on ? "standing by" : "servos off - press Stand";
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
