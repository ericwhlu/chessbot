'use strict';

const element = id => document.getElementById(id);
const video = element('video');
const statusLine = element('status');
let stream;
let report;
let busy = false;

function clearResult(message) {
  report = null;
  element('result').hidden = true;
  statusLine.textContent = message;
}

function controls() {
  element('start').disabled = busy;
  element('devices').disabled = busy;
  element('file').disabled = busy;
  element('scan').disabled = busy || !stream || video.readyState < 2;
}
video.addEventListener('loadeddata', controls);

function stopCamera() {
  if (stream) stream.getTracks().forEach(track => track.stop());
  stream = null;
  video.srcObject = null;
  element('live').hidden = true;
  element('start').textContent = 'Start camera';
  controls();
}
window.addEventListener('pagehide', stopCamera);

async function startCamera(deviceId) {
  stopCamera();
  busy = true;
  controls();
  clearResult('Opening camera…');
  try {
    if (!navigator.mediaDevices?.getUserMedia) throw new Error('Camera access is unavailable. Open a board photo.');
    const settings = {width: {ideal: 1920}, height: {ideal: 1080}};
    if (deviceId) settings.deviceId = {exact: deviceId};
    stream = await navigator.mediaDevices.getUserMedia({video: settings, audio: false});
    video.srcObject = stream;
    element('live').hidden = false;
    await video.play();
    const track = stream.getVideoTracks()[0];
    const cameras = (await navigator.mediaDevices.enumerateDevices()).filter(d => d.kind === 'videoinput');
    element('devices').replaceChildren(...cameras.map((d, i) => new Option(d.label || 'Camera ' + (i + 1), d.deviceId)));
    element('devices').value = track.getSettings().deviceId;
    track.addEventListener('ended', () => {
      stopCamera();
      clearResult('Camera disconnected. Reconnect it or open a photo.');
    }, {once: true});
    element('start').textContent = 'Stop camera';
    statusLine.textContent = 'Frame the entire board, then scan.';
  } catch (error) {
    stopCamera();
    clearResult('Could not start camera. Check camera permissions or open a photo. ' + error.message);
  } finally {
    busy = false;
    controls();
  }
}

async function readFrame(file) {
  busy = true;
  controls();
  clearResult('Reading the board…');
  let bitmap;
  try {
    if (file) {
      if (file.size > 25 * 1024 * 1024) throw new Error('Choose an image smaller than 25 MB.');
      bitmap = await createImageBitmap(file);
    }
    const source = bitmap || video;
    const width = bitmap ? bitmap.width : video.videoWidth;
    const height = bitmap ? bitmap.height : video.videoHeight;
    if (!width || !height) throw new Error('Wait for the camera preview.');
    const scale = Math.min(1, 1920 / Math.max(width, height), Math.sqrt(2100000 / (width * height)));
    const canvas = document.createElement('canvas');
    canvas.width = Math.round(width * scale);
    canvas.height = Math.round(height * scale);
    canvas.getContext('2d').drawImage(source, 0, 0, canvas.width, canvas.height);
    const blob = await new Promise(resolve => canvas.toBlob(resolve, 'image/png'));
    if (!blob) throw new Error('Could not read the frame. Try another image.');
    const response = await fetch('/api/physical-scan', {method: 'POST', body: blob});
    if (!response.ok) {
      const reason = await response.json().catch(() => ({}));
      throw new Error(reason.error || 'Scan failed. Try a smaller image or retry in a moment.');
    }
    report = await response.json();
    element('annotated').src = report.debug_image;
    element('placement').textContent = report.placement_fen;
    element('warnings').replaceChildren(...report.warnings.map(message => {
      const item = document.createElement('li');
      item.textContent = message;
      return item;
    }));
    const occupied = report.capture_slots.filter(s => s.state === 'occupied');
    const uncertain = report.capture_slots.filter(s => s.state === 'uncertain');
    const positions = entries => entries.map(s => s.slot + ' rank ' + s.rank).join(', ');
    element('slots').textContent = 'Occupied: ' + (positions(occupied) || 'none') +
      (uncertain.length ? '. Check: ' + positions(uncertain) : '');
    statusLine.textContent = report.status === 'review' ? 'Review the marked squares or slots before using this placement.' : 'Board read.';
    element('result').hidden = false;
  } catch (error) {
    clearResult(error.message);
  } finally {
    bitmap?.close();
    busy = false;
    element('file').value = '';
    controls();
  }
}

element('start').onclick = () => stream ? stopCamera() : startCamera();
element('devices').onchange = event => startCamera(event.target.value);
element('scan').onclick = () => readFrame();
element('file').onchange = event => { if (event.target.files[0]) readFrame(event.target.files[0]); };
element('save').onclick = () => {
  if (!report) return;
  const url = URL.createObjectURL(new Blob([JSON.stringify(report, null, 2)], {type: 'application/json'}));
  const link = document.createElement('a');
  link.href = url;
  link.download = 'chessmate-scan.json';
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
};
