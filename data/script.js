// ------------------------------------------------------------ Elements
const inputResolution = document.getElementById("NBPresolution");
const buttonLaunch    = document.getElementById("NBPlaunch");
const outputResult    = document.getElementById("NBPresult");
const statusLight     = document.getElementById("NBPstatus");

const inputStepStart    = document.getElementById("stepResponseStartPosition");
const inputStepHight    = document.getElementById("stepResponseStepHight");
const inputStepDuration = document.getElementById("stepResponseDuration");
const buttonStepLaunch  = document.getElementById("stepResponseLaunch");
const stepStatusLight   = document.getElementById("stepResponseStatus");
const buttonLogDownload = document.getElementById("logDownload");

const buttonNBPdived  = document.getElementById("NBPdived");    // "Abgetaucht"
const buttonNBPstayed = document.getElementById("NBPstayed");   // "Geblieben"

// greyed out (disabled) by default, highlighted (enabled) on the ESP's signal
function setNBPmanualButtons(enabled) {
  buttonNBPdived.disabled  = !enabled;
  buttonNBPstayed.disabled = !enabled;
}

const zeroPositionLight = document.getElementById("zeroPositionKonwn");
const upperLimitLight   = document.getElementById("upperLimitSwitch");
const lowerLimitLight   = document.getElementById("lowerLimitSwitch");

const outPressureBalluff = document.getElementById("pressureBalluff");
const outPressureBosch   = document.getElementById("pressureBosch");     // shown as "Pressure BME280"
const outDepthBottom     = document.getElementById("depthBottom");

// readout fields: number with 2 decimals ("-" if the value is not a number)
function showNumber(el, value) {
  const n = Number(value);
  el.value = Number.isFinite(n) ? n.toFixed(2) : "-";
}
const inputMoveSteps    = document.getElementById("moveSteps");
const buttonMoveSteps   = document.getElementById("moveStepsButton");
const inputMoveTo       = document.getElementById("moveTo");
const buttonMoveTo      = document.getElementById("moveToButton");
const buttonReferenceBE = document.getElementById("referenceBE");

// ------------------------------------------------------------ State
let NBPlaunchConfirmed = false;
let NBPdeterminedSuccesfull = false;

let stepResponseLaunchConfirmed = false;
let stepResponseSuccefull = false;

let zeroPositionKonwn = false;
let upperLimitSwitch = false;
let lowerLimitSwitch = false;

let logTimes = [];
let logPressures = [];
let logSteppers = [];

let socket;

// red (default) / orange (launch confirmed) / green (successful, has priority)
function setLight(el, confirmed, success) {
  el.classList.remove("orange", "green");
  if (success)        el.classList.add("green");
  else if (confirmed) el.classList.add("orange");
}

function updateLights() {
  setLight(statusLight, NBPlaunchConfirmed, NBPdeterminedSuccesfull);
  setLight(stepStatusLight, stepResponseLaunchConfirmed, stepResponseSuccefull);
  setLight(zeroPositionLight, false, zeroPositionKonwn);   // red / green only
  setLight(upperLimitLight, false, upperLimitSwitch);
  setLight(lowerLimitLight, false, lowerLimitSwitch);
}

// ------------------------------------------------------------ Log -> CSV
function downloadCsv() {
  let csv = "time_ms,pressure,stepper\n";
  for (let i = 0; i < logTimes.length; i++) {
    csv += logTimes[i] + "," + logPressures[i] + "," + logSteppers[i] + "\n";
  }
  const blob = new Blob([csv], { type: "text/csv;charset=utf-8;" });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = "log.csv";
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
}

// ------------------------------------------------------------ WebSocket
function connect() {
  socket = new WebSocket("ws://" + window.location.hostname + ":81/");

  socket.onopen  = () => console.log("connected");
  socket.onclose = () => setTimeout(connect, 1000);   // reconnect after 1 s

  // ESP -> page
  socket.onmessage = (event) => {
    const msg = JSON.parse(event.data);
    switch (msg.type) {
      case "NBPresolution": inputResolution.value = msg.value; break;
      case "NBPresult":     outputResult.textContent = msg.value; break;
      case "NBPlaunchConfirmed":
        NBPlaunchConfirmed = !!msg.value;
        updateLights();
        break;
      case "NBPdeterminedSuccesfull":
        NBPdeterminedSuccesfull = !!msg.value;
        updateLights();
        break;

      case "stepResponseLaunchConfirmed":
        stepResponseLaunchConfirmed = !!msg.value;
        updateLights();
        break;
      case "stepResponseSuccefull":
        stepResponseSuccefull = !!msg.value;
        updateLights();
        break;

      case "NBPenableManualButtons":
        setNBPmanualButtons(msg.value !== false);   // signal without value counts as "enable"
        break;

      case "zeroPositionKonwn":
        zeroPositionKonwn = !!msg.value;
        updateLights();
        break;

      case "upperLimitSwitch":
        upperLimitSwitch = !!msg.value;
        updateLights();
        break;
      case "lowerLimitSwitch":
        lowerLimitSwitch = !!msg.value;
        updateLights();
        break;

      case "pressureBalluff": showNumber(outPressureBalluff, msg.value); break;
      case "pressureBosch":   showNumber(outPressureBosch, msg.value);   break;
      case "depthBottom":     showNumber(outDepthBottom, msg.value);     break;

      case "logChunk":
        if (msg.start === 0) { logTimes = []; logPressures = []; logSteppers = []; }   // new transfer
        logTimes.push(...msg.t);
        logPressures.push(...msg.p);
        logSteppers.push(...(msg.s || new Array(msg.t.length).fill("")));   // empty if the ESP sends no "s"
        if (msg.last) {
          buttonLogDownload.disabled = false;
          downloadCsv();
        }
        break;
    }
  };
}

function send(obj) {
  if (socket && socket.readyState === WebSocket.OPEN) {
    socket.send(JSON.stringify(obj));
  }
}

// ------------------------------------------------------------ page -> ESP
// NBP: the resolution is only sent together with the launch
buttonLaunch.addEventListener("click", () => {
  const value = parseInt(inputResolution.value, 10);
  if (Number.isNaN(value)) return;
  NBPlaunchConfirmed = false;             // new run -> light back to red until the ESP confirms
  NBPdeterminedSuccesfull = false;
  updateLights();
  send({ type: "NBPlaunch", value: value });
});

// Step response
buttonStepLaunch.addEventListener("click", () => {
  const startPosition = parseInt(inputStepStart.value, 10);
  const stepHight     = parseInt(inputStepHight.value, 10);
  const duration      = parseInt(inputStepDuration.value, 10);
  if ([startPosition, stepHight, duration].some(Number.isNaN)) return;   // invalid input
  stepResponseLaunchConfirmed = false;    // new run -> light back to red until the ESP confirms
  stepResponseSuccefull = false;
  updateLights();
  send({ type: "stepResponseLaunch", startPosition, stepHight, duration });
});

// NBP feedback buttons: each button sends its own message type with value true, then both grey out again
function sendNBPmanualResult(type) {
  setNBPmanualButtons(false);
  send({ type: type, value: true });
}
buttonNBPdived.addEventListener("click",  () => sendNBPmanualResult("NBPmanualResultDive"));   // Abgetaucht
buttonNBPstayed.addEventListener("click", () => sendNBPmanualResult("NBPmanualResultStay"));   // Geblieben

// Manual control
buttonReferenceBE.addEventListener("click", () => {
  send({ type: "referenceBE", value: true });
});

buttonMoveSteps.addEventListener("click", () => {
  const value = parseInt(inputMoveSteps.value, 10);
  if (Number.isNaN(value)) return;
  send({ type: "moveSteps", value: value });
});

buttonMoveTo.addEventListener("click", () => {
  const value = parseInt(inputMoveTo.value, 10);
  if (Number.isNaN(value)) return;
  send({ type: "moveTo", value: value });
});

// Log download
buttonLogDownload.addEventListener("click", () => {
  buttonLogDownload.disabled = true;      // re-enabled when the last chunk arrived
  send({ type: "logRequest" });
});

updateLights();
connect();
