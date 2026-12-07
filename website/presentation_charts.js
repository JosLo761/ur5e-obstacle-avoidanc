// Draw evidence from the same saved frames as the paired arm viewer.
// Coordinates here are display coordinates; the browser never evaluates FK
// or re-integrates the simulated motion. Full-rate metrics live in the table.
const chartHost = document.getElementById('recording-charts');
const SVG_NS = 'http://www.w3.org/2000/svg';
const series = [
  ['baseline', '#a9402b', '6 4'],
  ['avoidance', '#087267', '']
];
let chartCase = '';
let chartCursors = [];

function svgElement(tag, attributes, text) {
  const element = document.createElementNS(SVG_NS, tag);
  for (const [key, value] of Object.entries(attributes)) {
    element.setAttribute(key, value);
  }
  if (text !== undefined) element.textContent = text;
  return element;
}

function createTraceChart(data, key, label, ticks, bounds, reference) {
  const svg = svgElement('svg', {
    viewBox: '0 0 420 186', role: 'img', 'aria-label': label
  });
  const left = 56, right = 401, top = 29, bottom = 141;
  const lastTime = recordings.times.at(-1);
  const x = time => left + (right - left) * time / lastTime;
  const y = value => bottom - (bottom - top) *
    (value - bounds[0]) / (bounds[1] - bounds[0]);
  const line = (x1, y1, x2, y2, stroke, dash = '') => svg.append(
    svgElement('line', {x1, y1, x2, y2, stroke, 'stroke-dasharray': dash})
  );
  const text = (x, y, content, extra = {}) => svg.append(
    svgElement('text', {x, y, fill: '#263f4d', ...extra}, content)
  );
  text(left, 16, label, {'font-weight': 700});
  for (const tick of ticks) {
    line(left, y(tick[0]), right, y(tick[0]), '#dce5e8');
    text(left - 7, y(tick[0]) + 4, tick[1], {'text-anchor': 'end'});
  }
  for (const time of [0, 1, 2, 3, 4, 5, 6]) {
    line(x(time), top, x(time), bottom, '#dce5e8');
    text(x(time), bottom + 16, String(time), {'text-anchor': 'middle'});
  }
  svg.append(svgElement('rect', {
    x: left, y: top, width: right - left, height: bottom - top,
    fill: 'none', stroke: '#8497a3'
  }));
  line(left, y(reference), right, y(reference), '#6c7c86', '2 3');
  text((left + right) / 2, 176, 'Simulation time [s]', {'text-anchor': 'middle'});

  // The logarithmic panel floors zeros for display. The readouts and the
  // submitted metrics retain the original values.
  const project = key === 'error' ? value => Math.log10(Math.max(0.001, value)) : value => value;
  for (const [mode, color, dash] of series) {
    const points = data[mode].frames.map((frame, index) =>
      `${x(recordings.times[index]).toFixed(2)},${y(project(frame[key])).toFixed(2)}`
    ).join(' ');
    svg.append(svgElement('polyline', {
      points, fill: 'none', stroke: color, 'stroke-width': 2, 'stroke-dasharray': dash
    }));
  }
  const cursor = svgElement('line', {
    y1: top, y2: bottom, stroke: '#243140', 'stroke-width': 1.5
  });
  svg.append(cursor);
  chartHost.append(svg);
  return {cursor, x};
}

function updateCharts(index, data) {
  if (chartCase !== caseSelect.value) {
    chartCase = caseSelect.value;
    chartHost.replaceChildren();
    const gaps = series.flatMap(([mode]) => data[mode].frames.map(frame => frame.gap));
    const minimum = Math.min(0, ...gaps);
    const maximum = Math.max(1, ...gaps);
    const upper = Math.ceil(maximum / 20) * 20;
    const gapTicks = [0, upper / 2, upper].map(value => [value, value.toFixed(0)]);
    // Add enough room below zero that a negative contact margin is visible.
    const lower = Math.floor(Math.min(-5, minimum) / 5) * 5;
    chartCursors = [
      createTraceChart(data, 'error', 'Flange tracking error [mm]',
        [[-3, '0.001'], [-2, '0.01'], [-1, '0.1'], [0, '1'], [1, '10'], [2, '100']],
        [-3, 2], 0),
      createTraceChart(data, 'gap', 'Minimum surface clearance [mm]',
        gapTicks, [lower, upper], 0)
    ];
  }
  for (const {cursor, x} of chartCursors) {
    const location = x(recordings.times[index]);
    cursor.setAttribute('x1', location);
    cursor.setAttribute('x2', location);
  }
}

function jumpToFrame(index) {
  if (index < 0) return;
  stopPlayback();
  scrub.value = index;
  renderRecording();
}

document.getElementById('jump-contact').addEventListener('click', () => {
  const first = selectedCase().baseline.frames.findIndex(frame => frame.contacts > 0);
  jumpToFrame(first);
});
document.getElementById('jump-clearance').addEventListener('click', () => {
  const frames = selectedCase().avoidance.frames;
  const lowest = frames.reduce((best, frame, i) => frame.gap < frames[best].gap ? i : best, 0);
  jumpToFrame(lowest);
});
