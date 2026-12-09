import { Viewer } from './viewer.js';

// ---- what the left column offers ---------------------------------------------------------
const MODES = [
  { id: 'drag', prog: 'fr5_ft_drag', t: '핸드가이딩', s: '손으로 끌어서 6자유도 이동', moves: true, fixed: {} },
  { id: 'teleop', prog: 'fr5_ft_drag', t: '텔레옵', s: '리더를 손으로 끌면 팔로워가 같은 관절 각도로 따라감', moves: true, fixed: { '--follower': '192.168.58.3' } },
  { id: 'dry', prog: 'fr5_ft_drag', t: '센서만 확인', s: '로봇 명령 없이 힘·방향 확인 (--dry)', fixed: { '--dry': true } },
  { id: 'calib', prog: 'fr5_ft_drag', t: '센서 축 보정', s: '로봇이 X·Y로 3 cm 움직인 뒤, 같은 방향으로 손잡이를 밀기', moves: true, fixed: { '--calib-axes': true } },
  { id: 'ident', prog: 'fr5_ft_drag', t: '툴 질량 식별', s: 'J5·J6를 돌려 손잡이 무게·무게중심 학습 (손 떼기)', moves: true, fixed: { '--ident': true } },
  { id: 'check', prog: 'fr5_check', t: '간단 버전', s: '고정 튜닝 핸드가이딩 (fr5_check)', moves: true, fixed: {} },
  { id: 'latency', prog: 'fr5_latency', t: '지연 측정', s: 'J1을 몇 도씩 흔들어 ServoJ 지연 측정', moves: true, fixed: {} },
  { id: 'sensor', prog: 'alrobot_ft', t: '센서 읽기', s: 'F/T 센서 단독 (alrobot_ft)', fixed: {} },
];
// options that are modes (set by the mode list, not shown)
const MODE_FLAGS = ['--dry', '--calib-axes', '--ident'];
// options only for the teleop mode
const TELEOP_OPTS = ['--follower', '--follow-align', '--follow-speed'];
// fr5_ft_drag options that also change while it runs (sent as {"cmd": "opt"})
const LIVE_OPTS = ['--no-trans', '--no-rot', '--rot-axes', '--gain', '--rot-gain', '--z-gain', '--no-antiwobble', '--radius'];
// options shown in calib / ident (the rest do not apply)
const ONLY = { calib: ['--ip', '--port', '--rt'], ident: ['--ip', '--port', '--rt'] };
const LABELS = {
  '--ip': '로봇 IP', '--port': '센서 포트', '--no-trans': '이동 끄기 (회전만)', '--no-rot': '회전 끄기 (이동만)',
  '--rot-axes': '회전 허용 축', '--radius': '작업 반경 [mm]', '--gain': '이동 감도 배율', '--rot-gain': '회전 감도 배율',
  '--z-gain': 'J6 감도 배율', '--no-antiwobble': '흔들림 억제 끄기', '--rt': '실시간 우선순위', '--cpu': 'CPU 코어 고정',
  '--log': 'CSV 로그 파일', '--configs': 'cmdT:gain 목록', '--joint': '흔들 관절', '--amp': '진폭 [deg]',
  '--tm': '한 번 이동 시간 [s]', '--reps': '반복 횟수', '--out': '결과 파일', '--analyse': '저장된 파일만 분석',
  '--list': '시리얼 포트 목록', '--id': '센서 ID', '--rate': '읽기 속도 [Hz]', '--info': '모델/펌웨어 정보',
  '--follower': '팔로워 IP', '--follow-align': '시작 시 자동 정렬 한도 [deg]', '--follow-speed': '정렬 속도 [deg/s]',
  '--scan': '센서 ID 검색', '--raw': '응답 1개 hex 출력', '--stats': '노이즈 측정 [s]', '--selftest': '오프라인 자가검사',
};
const COMMON = ['--gain', '--rot-gain', '--z-gain', '--no-rot', '--no-trans', '--rot-axes', '--radius', '--log',
  '--joint', '--amp', '--reps', '--configs', '--analyse', '--raw', '--info', '--stats', '--rate', '--list', '--scan'];

const TUNE_LABEL = {
  trans_damp: '이동 댐핑', trans_deadband: '이동 시작 힘', trans_mass: '이동 가상질량', trans_knee: '가속 시작 힘',
  trans_boost: '가속 배율', trans_j1_gain: 'J1 방향 가볍게', v_max: '이동 속도 상한', a_max: '가속도 상한',
  j6_damp: 'J6 댐핑', j6_deadband: 'J6 시작 토크', j6_inertia: 'J6 관성', w_max_j6: 'J6 속도 상한',
  tilt_damp: '기울기 댐핑', tilt_deadband: '기울기 시작 토크', tilt_inertia: '기울기 관성', w_max_tilt: '기울기 속도 상한',
  joint_speed_max: '관절 속도 상한', radius: '작업 반경',
};
const TUNE_GROUPS = [
  ['이동', ['trans_damp', 'trans_deadband', 'trans_mass', 'v_max', 'a_max', 'trans_knee', 'trans_boost', 'trans_j1_gain']],
  ['J6 회전 (툴 z)', ['j6_damp', 'j6_deadband', 'j6_inertia', 'w_max_j6']],
  ['기울기 (툴 x·y)', ['tilt_damp', 'tilt_deadband', 'tilt_inertia', 'w_max_tilt']],
  ['공통', ['joint_speed_max', 'radius']],
];
// controller soft limits read from the lab robot [deg]
const QLIM = [[-175, 175], [-265, 85], [-160, 160], [-265, 85], [-175, 175], [-175, 175]];

// ---- state -------------------------------------------------------------------------------
const $ = (id) => document.getElementById(id);
const S = {
  ws: null, programs: {}, schema: [], mode: localStorage.getItem('mode') || 'drag',
  values: JSON.parse(localStorage.getItem('optvals') || '{}'),
  proc: { running: false }, procT0: 0, P: null, Pstart: null, wobble: true,
  q: null, qT: 0, qSrc: '', robot: null, linkOk: false, stopT: 0,
};
const viewer = new Viewer($('scene'));

// ---- WebSocket ---------------------------------------------------------------------------
function connect() {
  const ws = new WebSocket(`ws://${location.host}/ws`);
  S.ws = ws;
  ws.onopen = () => { S.linkOk = true; pills(); };
  ws.onclose = () => { S.linkOk = false; pills(); setTimeout(connect, 1000); };
  ws.onmessage = (ev) => {
    let m;
    try { m = JSON.parse(ev.data); } catch { return; }
    (HANDLERS[m.type] || (() => {}))(m);
  };
}
function send(obj) { if (S.ws && S.ws.readyState === 1) S.ws.send(JSON.stringify(obj)); }

const HANDLERS = {
  hello(m) {
    S.programs = Object.fromEntries(m.programs.map((p) => [p.prog, p]));
    S.schema = m.schema;
    S.sim = m.sim;
    if (S.sim && !['drag', 'teleop', 'dry', 'check'].includes(S.mode)) S.mode = 'drag';
    $('fairino-link').href = `http://${m.ip}/`;
    viewer.loadModel(m.model).then((kind) => { S.modelKind = kind; poseLabel(); });
    logReset(m.log);
    renderModes();
    renderOptions();
    renderTune();
  },
  proc(m) {
    const was = S.proc.running;
    S.proc = m;
    if (m.running && !was) { S.procT0 = Date.now(); S.P = null; S.Pstart = null; S.drag = null; viewer.clearTrail(); }
    if (m.running !== was) { S.fq = null; viewer.setGhostQ(null); renderJoints(); }
    if (!m.running) { S.stopT = 0; $('btn-kill').hidden = true; S.drag = null; viewer.setForce(null); }
    if (m.running !== was) { S.live = null; renderOptions(); }
    pills(); renderModes(); renderRun(); renderTune(); renderLive();
  },
  log(m) { logAppend(m.text); },
  q(m) {
    if (m.src === 'follower') {
      S.fq = m.q; S.fqT = Date.now();
      viewer.setGhostQ(m.q);
      renderJoints();
      return;
    }
    S.q = m.q; S.qT = Date.now(); S.qSrc = m.src || 'program';
    viewer.setQ(m.q);
    renderJoints();
  },
  robot(m) { S.robot = m; pills(); },
  drag_info(m) { viewer.setGrip(m.grip_mm); S.dry = m.dry; if (m.schema) S.schema = m.schema; },
  drag(m) { S.drag = m; S.wobble = m.wobble; viewer.setForce(m.F); renderLive(); },
  params(m) { S.P = m.P; S.Pstart = m.start; renderTune(); },
  opts(m) { S.live = m.values; showLiveOpts(); },
  error(m) { toast(m.text, true); },
};

// ---- top pills ---------------------------------------------------------------------------
function pill(id, cls, text) {
  const el = $(id);
  el.className = 'pill ' + cls;
  el.querySelector('span').textContent = text;
}
function pills() {
  pill('pill-link', S.linkOk ? 'ok' : 'bad', S.linkOk ? '서버 연결됨' : '서버 끊김 · 재연결 중');
  const fresh = Date.now() - S.qT < 1000;
  if (S.sim) {
    pill('pill-robot', 'warn', '시뮬레이션 · 가짜 로봇과 센서');
  } else if (S.proc.running && S.proc.robot) {
    pill('pill-robot', fresh ? 'ok' : 'warn', fresh ? '로봇 · 프로그램이 제어 중' : '로봇 · 상태 수신 대기');
  } else if (!S.robot) {
    pill('pill-robot', '', '로봇 확인 중');
  } else if (!S.robot.online) {
    pill('pill-robot', 'bad', '로봇 오프라인 (전원·케이블)');
  } else if (S.robot.estop) {
    pill('pill-robot', 'bad', '비상정지 눌림');
  } else if (S.robot.safety) {
    pill('pill-robot', 'bad', '안전 정지 신호');
  } else if (S.robot.err[0]) {
    pill('pill-robot', 'warn', `로봇 오류 ${S.robot.err[0]}/${S.robot.err[1]}`);
  } else {
    pill('pill-robot', 'ok', `로봇 연결 · ${S.robot.enabled ? '활성' : '비활성'} · ${S.robot.mode ? '수동' : '자동'} 모드`);
  }
  if (S.proc.running) {
    const sec = Math.floor((Date.now() - S.procT0) / 1000);
    const mm = String(Math.floor(sec / 60)).padStart(2, '0'), ss = String(sec % 60).padStart(2, '0');
    pill('pill-proc', 'run', `실행 중 · ${modeTitle()} · ${mm}:${ss}`);
  } else if (S.proc.prog) {
    pill('pill-proc', S.proc.code === 0 ? '' : 'warn', `대기 · 마지막 종료 코드 ${S.proc.code}`);
  } else {
    pill('pill-proc', '', '대기');
  }
}
function modeTitle() {
  const m = MODES.find((x) => x.id === S.runMode) ||
    ((S.proc.cmd || '').includes('--follower') ? MODES.find((x) => x.id === 'teleop') : MODES.find((x) => x.prog === S.proc.prog));
  return m ? m.t : S.proc.prog;
}
setInterval(() => { pills(); poseLabel(); }, 500);

// ---- modes + options ---------------------------------------------------------------------
function renderModes() {
  const box = $('modes');
  box.innerHTML = '';
  box.classList.toggle('locked', !!S.proc.running);
  for (const m of MODES) {
    if (!S.programs[m.prog]) continue;
    if (S.sim && !['drag', 'teleop', 'dry', 'check'].includes(m.id)) continue;
    const b = document.createElement('button');
    b.className = 'mode' + (m.id === S.mode ? ' on' : '') + (m.moves ? ' moves' : '');
    b.disabled = !!S.proc.running;
    b.innerHTML = `<span class="t"></span><span class="p">${m.prog}</span><span class="s"></span>`;
    b.querySelector('.t').textContent = m.t;
    b.querySelector('.s').textContent = m.s;
    b.onclick = () => { S.mode = m.id; localStorage.setItem('mode', m.id); renderModes(); renderOptions(); };
    box.appendChild(b);
  }
}

function curMode() { return MODES.find((m) => m.id === S.mode) || MODES[0]; }

function renderOptions() {
  const mode = curMode();
  const prog = S.programs[mode.prog];
  const box = $('options');
  box.innerHTML = '';
  $('opt-prog').textContent = mode.prog;
  if (!prog) return;
  const vals = (S.values[mode.prog] ||= {});
  let opts = prog.options.filter((o) => !MODE_FLAGS.includes(o.name) && (mode.id === 'teleop' || !TELEOP_OPTS.includes(o.name)));
  if (ONLY[mode.id]) opts = opts.filter((o) => ONLY[mode.id].includes(o.name));
  const common = opts.filter((o) => COMMON.includes(o.name) || ONLY[mode.id] || (mode.id === 'teleop' && TELEOP_OPTS.includes(o.name)));
  const adv = opts.filter((o) => !common.includes(o));
  const row = (o) => {
    const d = document.createElement('div');
    d.className = 'opt';
    d.dataset.name = o.name;
    const live = mode.prog === 'fr5_ft_drag' && LIVE_OPTS.includes(o.name);
    if (live) d.classList.add('live');
    const lab = document.createElement('label');
    lab.textContent = LABELS[o.name] || o.name;
    lab.title = o.name;
    d.appendChild(lab);
    if (o.flag) {
      const sw = document.createElement('span');
      sw.className = 'switch';
      sw.innerHTML = '<input type="checkbox"><span></span>';
      const cb = sw.querySelector('input');
      cb.checked = !!vals[o.name];
      cb.onchange = () => {
        vals[o.name] = cb.checked; saveVals(); renderRun();
        if (liveNow()) send({ type: 'cmd', cmd: 'opt', name: o.name, value: cb.checked });
      };
      d.appendChild(sw);
    } else {
      const inp = document.createElement('input');
      inp.type = 'text';
      inp.placeholder = (mode.fixed[o.name] ?? o.default) || '—';
      inp.value = vals[o.name] ?? '';
      inp.classList.toggle('set', inp.value !== '');
      inp.oninput = () => { vals[o.name] = inp.value.trim(); inp.classList.toggle('set', inp.value !== ''); saveVals(); renderRun(); };
      // running: applied on Enter / leaving the field (not per keystroke: "1" of "150" would apply first)
      inp.onchange = () => {
        if (!liveNow()) return;
        const v = inp.value.trim() || o.default;
        if (v !== '') send({ type: 'cmd', cmd: 'opt', name: o.name, value: v });
      };
      inp.onkeydown = (e) => { if (e.key === 'Enter') inp.blur(); };
      d.appendChild(inp);
    }
    const sm = document.createElement('small');
    const code = document.createElement('code');
    code.textContent = o.name;
    sm.append(code, ` ${o.help}`);
    if (live) {
      const b = document.createElement('em');
      b.className = 'livebadge';
      b.textContent = '실행 중 바로 적용';
      sm.append(' ', b);
    }
    d.appendChild(sm);
    return d;
  };
  common.forEach((o) => box.appendChild(row(o)));
  if (adv.length) {
    const det = document.createElement('details');
    det.className = 'adv';
    det.innerHTML = `<summary>고급 옵션 ${adv.length}개</summary>`;
    adv.forEach((o) => det.appendChild(row(o)));
    box.appendChild(det);
  }
  const ln = liveNow();
  box.classList.toggle('running', !!S.proc.running);
  box.querySelectorAll('.opt').forEach((r) => {
    const can = !S.proc.running || (ln && r.classList.contains('live'));
    r.querySelectorAll('input').forEach((i) => (i.disabled = !can));
  });
  showLiveOpts();
  renderRun();
}
// the running program is the hand-guiding loop (not calib / ident) -> live options work
function liveNow() {
  const c = S.proc.cmd || '';
  return !!S.proc.running && S.proc.prog === 'fr5_ft_drag' && curMode().prog === 'fr5_ft_drag' &&
    !c.includes('--calib-axes') && !c.includes('--ident');
}
// show what the program reports it is using now
function showLiveOpts() {
  if (!S.live || !liveNow()) return;
  for (const [name, v] of Object.entries(S.live)) {
    const r = document.querySelector(`#options .opt[data-name="${name}"]`);
    if (!r) continue;
    const i = r.querySelector('input');
    if (document.activeElement === i) continue;
    if (i.type === 'checkbox') i.checked = !!v;
    else {
      const o = S.programs.fr5_ft_drag.options.find((x) => x.name === name);
      const def = o && (String(o.default) === String(v) || (o.default === '' ? Number(v) === 0 : Number(o.default) === Number(v)));
      i.value = def ? '' : v;
      i.classList.toggle('set', i.value !== '');
    }
  }
}
function saveVals() { localStorage.setItem('optvals', JSON.stringify(S.values)); }

function buildArgs() {
  const mode = curMode();
  const prog = S.programs[mode.prog];
  const vals = S.values[mode.prog] || {};
  const args = { ...mode.fixed };
  if (!prog) return args;
  for (const o of prog.options) {
    if (MODE_FLAGS.includes(o.name)) continue;
    if (mode.id !== 'teleop' && TELEOP_OPTS.includes(o.name)) continue;
    if (ONLY[mode.id] && !ONLY[mode.id].includes(o.name)) continue;
    const v = vals[o.name];
    if (o.flag ? v === true : v !== undefined && v !== '') args[o.name] = v;
  }
  return args;
}

function renderRun() {
  const mode = curMode();
  const args = buildArgs();
  const parts = Object.entries(args).map(([k, v]) => (v === true ? k : `${k} ${v}`));
  $('cmdline').textContent = S.proc.running ? `$ ${S.proc.cmd}` : `$ cpp/build/${mode.prog} ${parts.join(' ')}`;
  $('btn-start').disabled = !!S.proc.running || !S.linkOk;
  $('btn-stop').disabled = !S.proc.running;
}

$('btn-start').onclick = () => {
  const mode = curMode();
  S.runMode = mode.id;
  send({ type: 'start', prog: mode.prog, args: buildArgs() });
};
$('btn-stop').onclick = () => {
  send({ type: 'stop' });
  S.stopT = Date.now();
  setTimeout(() => { if (S.proc.running && S.stopT && Date.now() - S.stopT >= 4900) $('btn-kill').hidden = false; }, 5000);
};
$('btn-kill').onclick = () => send({ type: 'kill' });
// Esc anywhere (outside the key box) = stop
document.addEventListener('keydown', (e) => {
  if (e.key === 'Escape' && document.activeElement !== $('keybox') && S.proc.running) $('btn-stop').click();
});

// ---- 3D overlays ---------------------------------------------------------------------------
function renderJoints() {
  const t = $('joints');
  if (!t.rows.length) {
    for (let i = 0; i < 6; ++i) {
      const r = t.insertRow();
      r.innerHTML = `<td>J${i + 1}</td><td></td><td class="fq"></td><td class="bar"><div class="rng"><b></b></div></td>`;
    }
  }
  for (let i = 0; i < 6; ++i) {
    const q = S.q ? S.q[i] : NaN;
    const r = t.rows[i];
    r.cells[1].textContent = Number.isFinite(q) ? `${q.toFixed(2)}°` : '—';
    const fq = S.fq ? S.fq[i] : NaN;   // teleop follower
    r.cells[2].textContent = Number.isFinite(fq) ? `${fq.toFixed(2)}°` : '';
    r.cells[2].title = '팔로워';
    const [lo, hi] = QLIM[i];
    const rng = r.querySelector('.rng');
    rng.querySelector('b').style.left = `calc(${Math.min(Math.max((q - lo) / (hi - lo), 0), 1) * 100}% - 1px)`;
    rng.classList.toggle('near', q - lo < 10 || hi - q < 10);
  }
  const { p, z } = viewer.flangePose();
  $('tcp').innerHTML = `플랜지 <b>${(p.x * 1000).toFixed(1)}</b> <b>${(p.y * 1000).toFixed(1)}</b> <b>${(p.z * 1000).toFixed(1)}</b> mm`
    + ` · 툴 z (${z.x.toFixed(2)}, ${z.y.toFixed(2)}, ${z.z.toFixed(2)})`;
}
renderJoints();

function poseLabel() {
  const age = Date.now() - S.qT;
  let s;
  if (!S.q) s = '자세 정보 없음 · 로봇 연결을 기다리는 중';
  else if (age > 1000) s = `마지막으로 받은 자세 (${Math.round(age / 1000)}초 전)`;
  else if (S.sim) s = '시뮬레이션 자세 · 가짜 로봇 (실제 로봇 아님)';
  else s = S.qSrc === 'monitor' ? '실시간 자세 · 서버가 20004 포트로 수신' : '실시간 자세 · 실행 중인 프로그램이 전달';
  if (S.modelKind === 'simple') s += ' · 단순 모델 (web/fetch_model.sh로 실제 모델 받기)';
  $('pose-src').textContent = s;
}

document.querySelectorAll('.view-buttons [data-view]').forEach((b) => {
  b.onclick = () => {
    document.querySelectorAll('.view-buttons [data-view]').forEach((x) => x.classList.remove('on'));
    b.classList.add('on');
    viewer.setView(b.dataset.view);
  };
});
$('btn-trail').onclick = (e) => e.currentTarget.classList.toggle('on', viewer.toggleTrail());

// ---- live values -----------------------------------------------------------------------------
function renderLive() {
  const d = S.drag;
  $('live-state').textContent = d ? (S.dry ? '센서만 (--dry)' : '25 Hz') : '핸드가이딩 실행 시 표시';
  const ft = $('ft');
  if (!ft.children.length) {
    const rows = [['Fx', 'N'], ['Fy', 'N'], ['Fz', 'N'], null, ['Tx', 'N·m'], ['Ty', 'N·m'], ['Tz', 'N·m']];
    for (const r of rows) {
      if (!r) { ft.insertAdjacentHTML('beforeend', '<div class="sep"></div>'); continue; }
      ft.insertAdjacentHTML('beforeend',
        `<span class="k">${r[0]}</span><div class="track"><div class="fill${r[0][0] === 'T' ? ' t' : ''}"></div></div><span class="v">—</span>`);
    }
  }
  const fills = ft.querySelectorAll('.fill'), vals = ft.querySelectorAll('.v');
  for (let i = 0; i < 6; ++i) {
    const x = d ? (i < 3 ? d.F[i] : d.T[i - 3]) : 0;
    const full = i < 3 ? 30 : 3;
    const f = Math.max(-1, Math.min(1, x / full)) * 50;
    fills[i].style.left = `${f < 0 ? 50 + f : 50}%`;
    fills[i].style.width = `${Math.abs(f)}%`;
    vals[i].textContent = d ? (i < 3 ? x.toFixed(1) : x.toFixed(2)) : '—';
  }
  const st = (k, v, u) => `<div class="stat"><span>${k}</span><b>${v}<small>${u}</small></b></div>`;
  const f = (x, n = 1) => (d ? x.toFixed(n) : '—');
  $('stats').innerHTML = [
    st('이동 속도', f(d?.v ?? 0), 'mm/s'), st('회전 속도', f(d?.w ?? 0), '°/s'),
    st('이동 거리', f(d?.moved ?? 0), 'mm'), st('회전량', f(d?.rot ?? 0), '°'),
    st('추종 오차', f(d?.lag ?? 0, 2), '°'), st('지연', f(d?.delay ?? 0, 0), 'ms'),
    st('주기 계산', f(d?.ms ?? 0, 2), 'ms'), st('댐핑 배율', d ? `×${d.damp.toFixed(1)}` : '—', d && d.spd < 0.99 ? ` 속도 ×${d.spd.toFixed(2)}` : ''),
    ...(d?.fol ? [st('팔로워 오차', f(d.fol.lag, 2), '°'), st('팔로워 지연', f(d.fol.delay, 0), 'ms')] : []),
  ].join('');
  const chips = $('limits');
  const lim = d?.limits || [];
  chips.innerHTML = lim.length ? '' : `<span class="chip none">${d ? '걸린 제한 없음' : ''}</span>`;
  for (const l of lim) {
    const c = document.createElement('span');
    c.className = 'chip';
    c.textContent = l;
    chips.appendChild(c);
  }
  $('t-wobble').classList.toggle('on', !!(d && S.wobble));
}
renderLive();

// ---- tuning ------------------------------------------------------------------------------------
function tuneLive() { return S.proc.running && S.proc.prog === 'fr5_ft_drag' && S.P; }

function renderTune() {
  const box = $('tune');
  const live = tuneLive();
  $('tune-state').textContent = live ? '실행 중 바로 적용' : '핸드가이딩 실행 중에만 변경 가능';
  box.classList.toggle('off', !live);
  ['t-save', 't-revert', 't-bias', 't-wobble'].forEach((id) => ($(id).disabled = !live));
  if (!S.schema.length) return;
  const byName = Object.fromEntries(S.schema.map((x) => [x.name, x]));
  if (!box.children.length) {
    for (const [g, names] of TUNE_GROUPS) {
      box.insertAdjacentHTML('beforeend', `<div class="tune-group">${g}</div>`);
      for (const n of names) {
        const it = byName[n];
        if (!it) continue;
        const r = document.createElement('div');
        r.className = 'trow';
        r.dataset.name = n;
        r.innerHTML = `<span class="name"></span><button data-d="-1">−</button><input type="text"><button data-d="1">+</button>` +
          `<input type="range" min="0" max="1000" step="1"><span class="unit"></span>`;
        r.querySelector('.name').innerHTML = `${TUNE_LABEL[n] || n}<small>${n}${it.key ? ' · 키 ' + it.key : ''}</small>`;
        r.querySelector('.unit').textContent = `${it.unit} · ${it.meaning}`;
        r.querySelectorAll('button').forEach((b) => (b.onclick = () => stepParam(it, +b.dataset.d)));
        const inp = r.querySelector('input[type=text]');
        inp.onkeydown = (e) => {
          if (e.key === 'Enter') inp.blur();
          if (e.key === 'Escape') { inp.dataset.esc = '1'; inp.blur(); }
        };
        inp.onchange = () => { if (!inp.dataset.esc) setParam(n, parseFloat(inp.value)); };
        inp.onblur = () => { delete inp.dataset.esc; setTimeout(renderTune, 0); };
        const sl = r.querySelector('input[type=range]');
        // sent while dragging (at most every 60 ms), last value always sent
        sl.oninput = () => throttledSet(n, sliderToVal(it, +sl.value));
        sl.onchange = () => throttledSet(n, sliderToVal(it, +sl.value), true);
        box.appendChild(r);
      }
    }
  }
  box.querySelectorAll('.trow').forEach((r) => {
    const n = r.dataset.name;
    const inp = r.querySelector('input[type=text]');
    const sl = r.querySelector('input[type=range]');
    const it = byName[n];
    const v = S.P ? S.P[n] : undefined;
    if (document.activeElement !== inp) inp.value = v === undefined ? '' : fmtNum(v);
    if (document.activeElement !== sl && v !== undefined) sl.value = valToSlider(it, v);
    r.classList.toggle('changed', !!(S.P && S.Pstart && Math.abs(S.P[n] - S.Pstart[n]) > 1e-9 * Math.max(1, Math.abs(S.Pstart[n]))));
    r.querySelectorAll('input, button').forEach((x) => (x.disabled = !live));
  });
}
function fmtNum(v) {
  if (v === 0) return '0';
  const a = Math.abs(v);
  return a >= 100 ? v.toFixed(0) : a >= 10 ? v.toFixed(1) : a >= 1 ? v.toFixed(2) : v.toPrecision(3);
}
// slider range: start value / 5 .. x5 on a log scale (radius: 0..1500 mm, linear)
function sliderRange(it) {
  if (!it.mul) return [it.lo, Math.min(it.hi, 1500)];
  const ref = S.Pstart?.[it.name] || S.P?.[it.name] || 1;
  return [Math.max(it.lo, ref / 5), Math.min(it.hi, ref * 5)];
}
function sliderToVal(it, s) {
  const [a, b] = sliderRange(it), t = s / 1000;
  const v = it.mul ? a * Math.pow(b / a, t) : a + (b - a) * t;
  return +v.toPrecision(3);
}
function valToSlider(it, v) {
  const [a, b] = sliderRange(it);
  const t = it.mul ? Math.log(Math.max(v, 1e-12) / a) / Math.log(b / a) : (v - a) / (b - a);
  return Math.round(1000 * Math.min(1, Math.max(0, t)));
}
const pendingSet = {};
function throttledSet(name, value, force) {
  const p = (pendingSet[name] ||= { t: 0, timer: 0, v: 0 });
  p.v = value;
  const r = S.P && document.querySelector(`#tune .trow[data-name="${name}"] input[type=text]`);
  if (r) r.value = fmtNum(value);
  const go = () => { p.t = Date.now(); p.timer = 0; setParam(name, p.v); };
  clearTimeout(p.timer);
  if (force || Date.now() - p.t >= 60) go();
  else p.timer = setTimeout(go, 60 - (Date.now() - p.t));
}
function setParam(name, value) {
  if (!Number.isFinite(value)) return renderTune();
  send({ type: 'cmd', cmd: 'set', name, value });
}
function stepParam(it, dir) {
  const v = S.P?.[it.name];
  if (v === undefined) return;
  setParam(it.name, it.mul ? (dir > 0 ? v * it.step : v / it.step) : Math.max(0, v + dir * it.step));
}
$('t-save').onclick = () => { send({ type: 'cmd', cmd: 'save' }); toast('ft_tune.json에 저장 · 다음 실행부터 자동 적용'); };
$('t-revert').onclick = () => send({ type: 'cmd', cmd: 'revert' });
$('t-bias').onclick = () => { send({ type: 'cmd', cmd: 'bias' }); toast('센서 영점 · 손을 떼세요'); };
$('t-wobble').onclick = () => send({ type: 'cmd', cmd: 'wobble' });

// ---- console -----------------------------------------------------------------------------------
const logEl = $('log');
let partial = '', partialEl = null;
function lineClass(l) {
  if (l.startsWith('$ ')) return 'cmd';
  if (/^\[.*\]$/.test(l)) return 'sys';
  if (/(error|cannot|-> stop|timed out|FAIL|WARNING|stopped by)/i.test(l)) return 'err';
  return '';
}
function addLine(l) {
  const last = partialEl ? partialEl.previousElementSibling : logEl.lastElementChild;
  // status lines at 5 Hz: keep only the newest one at the bottom
  if (l.startsWith('F[N]') && last && last.textContent.startsWith('F[N]')) {
    last.textContent = l;
    return;
  }
  const d = document.createElement('div');
  d.textContent = l;
  const c = lineClass(l);
  if (c) d.className = c;
  logEl.insertBefore(d, partialEl);
}
function logAppend(text) {
  const stick = logEl.scrollHeight - logEl.scrollTop - logEl.clientHeight < 30;
  const lines = (partial + text).split('\n');
  partial = lines.pop();
  for (const l of lines) addLine(l);
  if (!partialEl) { partialEl = document.createElement('div'); logEl.appendChild(partialEl); }
  partialEl.textContent = partial;
  while (logEl.childElementCount > 3000) logEl.removeChild(logEl.firstElementChild);
  if (stick) logEl.scrollTop = logEl.scrollHeight;
}
function logReset(text) { logEl.innerHTML = ''; partial = ''; partialEl = null; logAppend(text || ''); }
$('btn-clear').onclick = () => { send({ type: 'clear_log' }); logReset(''); };

const KEYMAP = { ArrowUp: '\x1b[A', ArrowDown: '\x1b[B', ArrowRight: '\x1b[C', ArrowLeft: '\x1b[D', Escape: '\x1b', Enter: '\n', Backspace: '\x7f' };
$('keybox').addEventListener('keydown', (e) => {
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  const data = KEYMAP[e.key] ?? (e.key.length === 1 ? e.key : null);
  if (data === null) return;
  e.preventDefault();
  if (!S.proc.running) return toast('실행 중인 프로그램이 없습니다', true);
  send({ type: 'key', data });
  $('keybox').placeholder = `보냄: ${e.key}`;
});

// ---- toast -------------------------------------------------------------------------------------
let toastT = 0;
function toast(text, bad = false) {
  const t = $('toast');
  t.textContent = text;
  t.className = 'toast' + (bad ? ' bad' : '');
  t.hidden = false;
  clearTimeout(toastT);
  toastT = setTimeout(() => (t.hidden = true), 2600);
}

connect();
