import { createIcons, createElement, Box, Hand, Axis3d, RotateCcw, ChevronLeft, ChevronRight,
         StepBack, Play, Pause, StepForward, Download } from 'lucide';
import { hands } from './hands.js';

const $ = id => document.getElementById(id);
const data = JSON.parse($('payload').textContent);
$('payload').remove();
const replay = data.replay;
const fingers = [...$('fingers').children];
let finger = 0, current, render;
createIcons({ icons: {Box, Hand, Axis3d, RotateCcw, ChevronLeft, ChevronRight, StepBack, Play, Pause, StepForward, Download} });
$('mode').textContent = replay ? (replay.synthetic ? '合成回放' : '离线回放') : '实时仿真';
$('side').textContent = data.side === 'right' ? '右手' : '左手';
$('profile').textContent = data.profile;
$('profile').title = data.profile + ' · SHA-256 ' + data.sha256;
$('timeline').hidden = !replay;
$('live').hidden = !!replay;
function status(text, error = false) {
  $('status').textContent = text;
  $('status').classList.toggle('error', error);
}
try {
  render = hands($('scene'), data);
} catch (error) {
  status('三维视图加载失败，请检查 WebGL', true);
  throw error;
}
const labels = ['外壳间隙 / mm', '对指权重', '末节夹角', '手指最近点', '拇指尖沿手指 / mm'];
const readings = ['a', 'b'].map(id => labels.map((label, index) => {
  const span = document.createElement('span'), number = document.createElement('b');
  span.append(number, label);
  if (index === 0) span.title = '负值表示凸包重叠，测量上限为 50 mm';
  if (index === 3) span.title = '手指末节上距拇指末节最近的位置，0% 为 DIP，100% 为指尖';
  if (index === 4) span.title = '拇指尖在掌面坐标沿手指方向的位置，0 为四指掌指关节连线，越大越靠指尖';
  $(id).append(span);
  return number;
}));
function show(frame) {
  current = frame;
  const i = finger;
  $('distance').textContent = frame.distance[i].toFixed(1);
  $('angle').textContent = frame.angle[i].toFixed(1) + '°';
  $('location').textContent = Math.round(frame.t[i] * 100) + '%';
  if (!replay) {
    $('bendHuman').textContent = frame.bend.toFixed(1) + '°';
    $('bendA').textContent = frame.a.bend.toFixed(1) + '°';
    $('bendB').textContent = frame.b.bend.toFixed(1) + '°';
    $('reachA').textContent = frame.a.reach.toFixed(1);
    $('reachB').textContent = frame.b.reach.toFixed(1);
  }
  $('band').textContent = 'B 对指阈值 ' + data.on[i].toFixed(1) + ' / ' + data.off[i].toFixed(1) + ' mm';
  [frame.a, frame.b].forEach((pose, j) => {
    const values = [pose.gap[i] >= 50 ? '≥50' : pose.gap[i].toFixed(2),
                    pose.beta[i].toFixed(2), pose.angle[i].toFixed(1) + '°',
                    Math.round(pose.t[i]*100) + '%', pose.reach.toFixed(1)];
    values.forEach((v, k) => { readings[j][k].textContent = v; });
  });
  render(frame, i);
  if (!frame.a.accepted || !frame.b.accepted) status('求解未接受，保留上帧', true);
}
function select(i) {
  finger = i;
  fingers.forEach((b, k) => b.setAttribute('aria-pressed', k === i));
  if (current) show(current);
}
function control(button, running) {
  button.replaceChildren(createElement(running ? Pause : Play));
  button.title = running ? '暂停' : '播放';
}
function live() {
  let frozen = false, last, received = 0;
  const source = new EventSource('/events');
  fingers.forEach((b, i) => b.onclick = () => select(i));
  select(0);
  status('等待 MANUS');
  function update() {
    if (frozen || !last) return;
    status('实时 · 只读');
    show(last);
    $('liveTime').textContent = last.time.toFixed(2) + ' s';
  }
  source.onmessage = event => {
    const msg = JSON.parse(event.data);
    received = performance.now();
    if (msg.error) return status(msg.error, true);
    if (msg.progress) return status('骨长标定 ' + msg.progress.join(' / '));
    last = msg.frame;
    update();
  };
  source.onerror = () => status('连接中断', true);
  setInterval(() => {
    if (received && performance.now() - received > 500) status('输入中断', true);
  }, 200);
  $('freeze').onclick = () => {
    frozen = !frozen;
    control($('freeze'), !frozen);
    if (frozen) status('画面暂停'); else update();
  };
}

function timeline() {
  const {frames, windows} = replay;
  const count = frames.length, end = count - 1, seek = $('seek');
  const free = frames.findIndex(f => f.phase === 'free');
  const curves = $('metric'), chapters = $('segment');
  let index = 0, playing = false, cursorTime, lastTick, pending, events = [];
  const names = {relaxed:'放松', fingers_together:'并指', fingers_spread:'张开', l_shape:'L 形',
    big_c:'大 C', thumb_to_pinky_base:'拇指到小指根', thumb_to_palm:'拇指到掌心', fist:'握拳',
    pinch_index:'食指对指', pinch_middle:'中指对指', pinch_ring:'无名指对指', pinch_pinky:'小指对指'};
  const targets = ['pinch_index','pinch_middle','pinch_ring','pinch_pinky'];
  const jumps = [{index:0, label:'从头开始'}];
  for (const w of windows) {
    const k = frames.findIndex(f => f.time >= w.t_start);
    if (k >= 0) jumps.push({index:k, label:(names[w.gesture] || w.gesture) + ' · 第 ' + w.round + ' 轮',
                            finger:targets.indexOf(w.gesture)});
  }
  if (free >= 0) jumps.push({index:free, label:'自由动作'});
  chapters.add(new Option('跳转片段', ''));
  jumps.forEach((j, i) => chapters.add(new Option(j.label, i)));
  seek.max = end;
  function clock(t) {
    const centiseconds = Math.round(t * 100);
    return Math.floor(centiseconds / 6000) + ':' + ((centiseconds % 6000) / 100).toFixed(2).padStart(5, '0');
  }
  function display(k) {
    index = Math.min(end, Math.max(k, 0));
    const frame = frames[index];
    seek.value = index;
    $('cursor').style.left = (100 * index / Math.max(1, end)) + '%';
    $('clock').textContent = clock(frame.time) + ' / ' + clock(frames[end].time);
    $('number').textContent = (index + 1) + ' / ' + count + ' 帧';
    const phase = frame.phase.split('@')[0];
    status(phase === 'free' ? '自由动作' : names[phase] || '准备阶段');
    show(frame);
  }
  function play(value) {
    cancelAnimationFrame(pending);
    playing = value;
    control($('play'), playing);
    if (playing) {
      if (index === end) display(0);
      lastTick = performance.now();
      cursorTime = frames[index].time;
      pending = requestAnimationFrame(tick);
    }
  }
  function tick(now) {
    if (!playing) return;
    cursorTime += (now - lastTick) / 1000 * parseFloat($('speed').value);
    lastTick = now;
    let k = index;
    while (k < end && frames[k + 1].time <= cursorTime) ++k;
    if (k !== index) display(k);
    if (index === end) play(false); else pending = requestAnimationFrame(tick);
  }
  function jump(k) { play(false); display(k); }
  // Group near-pinch frames, retaining the largest A/B gap difference per approach.
  function approaches() {
    const result = [];
    let previous = -Infinity;
    for (let k = 0; k < count; ++k) {
      const f = frames[k];
      if (f.phase !== 'free' || Math.max(f.a.engage[finger], f.b.engage[finger]) < .5) continue;
      const delta = Math.abs(f.a.gap[finger] - f.b.gap[finger]);
      if (f.time - previous > .3) result.push({k, delta});
      else if (result.at(-1).delta < delta) result[result.length - 1] = {k, delta};
      previous = f.time;
    }
    return result;
  }
  function draw() {
    const canvas = $('trace'), scale = window.devicePixelRatio;
    const width = canvas.clientWidth, height = canvas.clientHeight;
    canvas.width = width * scale;
    canvas.height = height * scale;
    const ctx = canvas.getContext('2d');
    ctx.scale(scale, scale);
    const metric = curves.value;
    const human = ['angle', 't', 'bend'].includes(metric);
    $('inputLegend').hidden = !human;
    const scalar = metric === 'bend' || metric === 'reach';
    let max = metric === 'gap' ? 50 : metric === 'angle' || metric === 'bend' ? 180 : 1;
    let min = metric === 'gap' ? Math.floor(frames.reduce((v, f) =>
      Math.min(v, f.a.gap[finger], f.b.gap[finger]), -5)) : 0;
    if (metric === 'reach') {
      min = 10 * Math.floor(frames.reduce((v, f) => Math.min(v, f.a.reach, f.b.reach), 0) / 10);
      max = 10 * Math.ceil(frames.reduce((v, f) => Math.max(v, f.a.reach, f.b.reach), 10) / 10);
    }
    const x = k => 40 + (width - 40) * k / Math.max(1, end);
    const y = v => 8 + (height - 16) * (max - v) / (max - min);
    ctx.fillStyle = '#edf7f3';
    if (free >= 0) ctx.fillRect(x(free), 0, width - x(free), height);
    ctx.font = '11px system-ui';
    ctx.fillStyle = '#52636a';
    ctx.textAlign = 'right';
    for (const v of [min, (min + max)/2, max]) {
      ctx.fillText(v, 32, y(v) + 4);
      ctx.fillStyle = v === 0 ? '#b5bfc5' : '#dce3e6';
      ctx.fillRect(40, y(v), width - 40, 1);
      ctx.fillStyle = '#52636a';
    }
    function line(color, get) {
      ctx.beginPath();
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.5;
      frames.forEach((f, k) => ctx.lineTo(x(k), y(scalar ? get(f)[metric] : get(f)[metric][finger])));
      ctx.stroke();
    }
    line('#1864c3', f => f.a);
    line('#bc5016', f => f.b);
    if (human && metric !== 'reach') line('#178166', f => f);
  }
  function choose(i) {
    select(i);
    events = approaches();
    $('prevEvent').disabled = $('nextEvent').disabled = !events.length;
    $('eventCount').textContent = '自由段接近 · ' + events.length + ' 处';
    draw();
  }
  fingers.forEach((b, i) => b.onclick = () => choose(i));
  $('prevEvent').onclick = () => jump(([...events].reverse().find(e => e.k < index) || events.at(-1)).k);
  $('nextEvent').onclick = () => jump((events.find(e => e.k > index) || events[0]).k);
  chapters.onchange = () => {
    const j = jumps[chapters.value];
    if (!j) return;
    if (j.finger >= 0) choose(j.finger);
    jump(j.index);
    chapters.value = '';
  };
  curves.onchange = draw;
  new ResizeObserver(draw).observe($('plot'));
  seek.oninput = () => jump(Number(seek.value));
  $('back').onclick = () => jump(index - 1);
  $('forward').onclick = () => jump(index + 1);
  $('play').onclick = () => play(!playing);
  document.addEventListener('keydown', e => {
    if (e.target.tagName === 'SELECT' || e.altKey || e.metaKey || e.ctrlKey) return;
    if (e.code === 'Space') play(!playing);
    else if (e.code === 'ArrowLeft') jump(index - 1);
    else if (e.code === 'ArrowRight') jump(index + 1);
    else return;
    e.preventDefault();
  });
  $('download').onclick = () => {
    const rows = ['frame,time_s,phase,finger,human_mm,human_deg,human_s,human_t,human_bend_deg,A_beta,A_gap_mm,A_deg,A_t,A_accepted,A_bend_deg,A_thumb_reach_mm,B_beta,B_gap_mm,B_deg,B_t,B_accepted,B_bend_deg,B_thumb_reach_mm'];
    const i = finger;
    frames.forEach((f, k) => rows.push([k + 1, f.time, f.phase, ['index','middle','ring','pinky'][i],
      f.distance[i],f.angle[i],f.s[i],f.t[i],f.bend,
      ...[f.a,f.b].flatMap(p => [p.beta[i],p.gap[i],p.angle[i],p.t[i],p.accepted,p.bend,p.reach])].join(',')));
    const link = document.createElement('a');
    link.href = URL.createObjectURL(new Blob([rows.join('\n')], {type:'text/csv'}));
    link.download = data.side + '_' + fingers[i].textContent + '.csv';
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 1000);
  };
  // Start on an actual free-motion difference, not a neutral calibration frame.
  let focus = {k:0, i:0, score:0};
  frames.forEach((f, k) => {
    if (f.phase !== 'free') return;
    f.b.engage.forEach((engage, i) => {
      if (Math.max(f.a.engage[i], engage) < .5 || Math.min(f.a.gap[i], f.b.gap[i]) > 1) return;
      const score = Math.max(Math.abs(f.a.gap[i] - f.b.gap[i]), 20 * Math.abs(f.b.t[i] - f.a.t[i]));
      if (score > focus.score) focus = {k, i, score};
    });
  });
  choose(focus.i);
  display(focus.k);
}
if (replay) timeline(); else live();
