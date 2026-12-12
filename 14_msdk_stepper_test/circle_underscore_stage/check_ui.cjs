const fs = require('fs');
const vm = require('vm');
const html = fs.readFileSync('scara_robot_top_view.html', 'utf8');
const js = html.match(/<script>([\s\S]*?)<\/script>/)[1];
const elements = {};
let greenLineSegments = 0;
let circleLineSegments = 0;
let pathSegments = 0;
const ctx = new Proxy({}, {
  get(target, key) {
    if (key === 'lineTo') return () => { pathSegments++ };
    if (key === 'stroke') return () => {
      if (target.strokeStyle === '#00e879') greenLineSegments = Math.max(greenLineSegments, pathSegments);
      if (target.lineWidth === 3) circleLineSegments = Math.max(circleLineSegments, pathSegments);
      pathSegments = 0;
    };
    if (key === 'beginPath') return () => { pathSegments = 0 };
    if (key === 'setTransform' || key === 'clearRect' || key === 'moveTo' ||
        key === 'arc' || key === 'fill' || key === 'save' || key === 'restore' ||
        key === 'fillText' || key === 'setLineDash') return () => {};
    return target[key];
  },
  set(target, key, value) { target[key] = value; return true }
});
function node(id) {
  return {
    value: id === 'theta1' ? '-20.3' : id === 'theta2' ? '44.7' : '',
    textContent: '', listeners: {}, children: [], style: {},
    addEventListener(type, fn) { this.listeners[type] = fn },
    append(...items) { this.children.push(...items) },
    replaceChildren(...items) { this.children = items },
    setAttribute(name, value) { this[name] = value },
    getBoundingClientRect() { return { width: 800, height: 800, left: 0, top: 0 } },
    setPointerCapture() {}, getContext() { return ctx }
  };
}
function element(id) {
  if (!elements[id]) elements[id] = node(id);
  return elements[id];
}
const queue = [];
const env = {
  document: { getElementById: element, createElement: node },
  window: { addEventListener() {} },
  devicePixelRatio: 1,
  requestAnimationFrame(fn) { queue.push(fn); return queue.length },
  cancelAnimationFrame() {},
  console, Math
};
vm.runInNewContext(js, env);
element('trace-circle').onclick();
let frames = 0;
while (queue.length && frames < 400) { queue.shift()(); frames++ }
if (frames !== 360) throw Error(`expected 360 circle frames; got ${frames}`);
if (!element('status').textContent.includes('complete')) throw Error('circle did not complete');
if (circleLineSegments < 300) throw Error(`trace missing: ${circleLineSegments} segments`);
const y = parseFloat(element('ypos').textContent);
const x = parseFloat(element('xpos').textContent);
if (Math.abs(x - 345) > 1 || Math.abs(y + 20) > 1) throw Error(`circle did not close: ${x},${y}`);
element('circle-x').value='250';
element('circle-y').value='0';
element('circle-radius').value='50';
element('circle-form').listeners.submit({preventDefault() {}});
if (element('circle-list').children.length !== 2) throw Error('second circle not added');
element('trace-circle').onclick();
let secondFrames=0;
while (queue.length && secondFrames < 400) { queue.shift()(); secondFrames++ }
if (secondFrames !== 360 || !element('status').textContent.includes('C2 complete')) throw Error('second circle did not trace');
element('circle-radius').value='400';
element('circle-form').listeners.submit({preventDefault() {}});
if (element('circle-list').children.length !== 2) throw Error('unreachable circle was accepted');
element('circle-list').children[0].children[1].onclick();
if (element('circle-list').children.length !== 1) throw Error('circle removal failed');
element('clear-path').onclick();
if (!element('status').textContent.includes('cleared')) throw Error('clear failed');
greenLineSegments = 0;
element('theta1').value = '-20.0';
element('theta1').listeners.input();
if (greenLineSegments < 1) throw Error('slider movement left no line');
element('clear-path').onclick();
greenLineSegments = 0;
const tipX = 400 + parseFloat(element('xpos').textContent) * (800 * .46 / 372);
const tipY = 400 - parseFloat(element('ypos').textContent) * (800 * .46 / 372);
element('view').listeners.pointerdown({ clientX: tipX, clientY: tipY, pointerId: 1 });
element('view').listeners.pointermove({ clientX: 600, clientY: 300 });
if (greenLineSegments < 1) throw Error('target drag left no line');
console.log(`Circle UI: two 360-frame traces, add/remove/reject, slider and drag lines; first closed at (${x}, ${y}) mm`);
