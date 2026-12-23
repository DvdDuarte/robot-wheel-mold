/*!
 * Roda + Molde - núcleo (geometria, contas e exportação)
 * https://github.com/DvdDuarte/robot-wheel-mold  ·  Licença MIT
 *
 * Uso:  <script src="https://dvdduarte.github.io/robot-wheel-mold/web/rwm-core.js"></script>
 *       RobotWheelMold.build({tireD: 64, width: 18}).then(r => console.log(r.summary));
 * Documentação: https://dvdduarte.github.io/robot-wheel-mold/web/integracao.html
 */
(function (global) {
"use strict";
const VERSION = '1.1.0';
const JSCAD_URL = 'https://cdn.jsdelivr.net/npm/@jscad/modeling@2.12.0/dist/jscad-modeling.min.js';

/* =====================================================================================
   GEOMETRIA E CÁLCULOS (mm). Corre na página e, copiada como texto, num worker:
   não pode usar nada de fora dela além do argumento J (jscadModeling).
   ===================================================================================== */
function GEOM(J) {
  const BORE = ['Redondo', 'Hexagonal', 'D (com plano)'];
  const SPOKES = ['Raios retos', 'Raios inclinados'];
  const TREAD_AROUND = ['Ranhuras axiais', 'Diagonais', 'Em V (chevron)', 'Blocos'];
  const TREAD_CIRC = ['Circunferenciais', 'Blocos'];
  const TREAD_ANGLED = ['Diagonais', 'Em V (chevron)'];
  const BOLTS = {
    'M2.5': {d: 2.5, hole: 2.9, pitch: .45, nutS: 5, nutH: 2, washD: 5, washT: .5, headD: 4.5},
    'M3': {d: 3, hole: 3.4, pitch: .5, nutS: 5.5, nutH: 2.4, washD: 7, washT: .5, headD: 5.5},
    'M4': {d: 4, hole: 4.5, pitch: .7, nutS: 7, nutH: 3.2, washD: 9, washT: .8, headD: 7},
    'M5': {d: 5, hole: 5.5, pitch: .8, nutS: 8, nutH: 4, washD: 10, washT: 1, headD: 8.5},
    'M6': {d: 6, hole: 6.6, pitch: 1, nutS: 10, nutH: 5, washD: 12, washT: 1.6, headD: 10},
  };
  const LENGTHS = [6, 8, 10, 12, 16, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 80, 90, 100, 110, 120];
  const SET = {'M2': 1.6, 'M2.5': 2.05, 'M3': 2.5, 'M4': 3.3};
  const rad = a => a * Math.PI / 180;

  function boreCircR(p) { return p.boreType === BORE[1] ? p.boreS / 2 / Math.cos(rad(30)) : p.boreS / 2; }

  function derived(p) {
    const d = {};
    d.Rt = p.tireD / 2; d.Rr = p.rimD / 2; d.gap = d.Rt - d.Rr; d.hubR = p.hubD / 2;
    d.flange = p.rimStyle === 'Flange para motor';
    d.spokes = SPOKES.includes(p.rimStyle);
    d.lights = p.rimStyle === 'Disco com furos de alívio' && p.lightN > 0;
    const hubW = d.flange ? p.webT : p.hubW;
    d.hz0 = (p.width - hubW) / 2; d.hz1 = (p.width + hubW) / 2; d.prot = Math.max(0, -d.hz0);
    d.tread = p.treadType !== 'Liso' && p.treadDp > 0;
    d.treadDp = d.tread ? p.treadDp : 0;
    d.moto = p.profile === 'Arredondado (mota)' && p.crownDrop > 0;
    d.Re = d.moto ? d.Rt - p.crownDrop : d.Rt;
    d.free = d.Re - p.edgeChamfer - d.Rr - d.treadDp;
    d.Rm = d.Rt + p.wall;
    d.webOut = d.Rr - p.rimT; d.lightR = (d.hubR + d.webOut) / 2;
    // Furos da tampa (vazamento e respiros). Ficam na face de cima do pneu, entre a jante (Rr) e o bordo
    // do pneu já chanfrado (topR). As ranhuras do piso não contam: os furos são postos nos espaços entre elas.
    d.topR = d.Re - p.edgeChamfer;
    d.pourR = d.Rr + (d.topR - d.Rr) / 2;
    const metric = s => { const m = /^M(\d+(?:\.\d+)?)$/.exec(s || ''); return m ? parseFloat(m[1]) : null; };
    d.pourD = metric(p.pourSize) || p.pourD;     // Ø escolhido à mão ou pela medida (M3 = Ø3 mm, …); nunca é limitado em silêncio
    d.ventD = metric(p.ventSize) || p.ventD;
    d.holeMax = d.topR - d.Rr - .4;              // com 0.2 mm de margem de cada lado
    d.ribsAtTop = d.tread && TREAD_AROUND.includes(p.treadType);
    d.keyReach = p.keyN > 0 ? p.keyDepth + p.keyBulb / 2 : 0;
    d.radDp = p.radN > 0 ? p.radDp : 0;
    d.reach = Math.max(d.keyReach, d.radDp);
    return d;
  }

  /**
   * Posições (ângulos) dos furos da tampa. Sem ranhuras que cheguem à face de cima: vazamentos e respiros
   * repartidos à volta. Com ranhuras: cada furo fica a meio de um espaço entre duas ranhuras.
   * Devolve {pour: [...], vent: [...], gapMm (largura do espaço entre ranhuras, no raio dos furos), slots}.
   */
  function lidHoles(p, d) {
    const two = 2 * Math.PI, out = {pour: [], vent: [], gapMm: Infinity, slots: Infinity};
    if (!d.ribsAtTop) {
      for (let i = 0; i < p.pourN; i++) out.pour.push(two * i / p.pourN);
      for (let j = 0; j < p.ventN; j++) out.vent.push(two * (j + .5) / p.ventN);
      return out;
    }
    const N = p.treadN, t = rad(p.treadAngle || 0), W = p.width;
    const rc = ((d.Re - d.treadDp - .3) + (d.Rt + .6)) / 2;           // raio a que as faixas do piso são construídas
    let topOff = 0;                                                  // desvio (mm) da ranhura na face de cima (z = W)
    if (p.treadType === 'Diagonais') topOff = (W / 2) * Math.tan(t);
    else if (p.treadType === 'Em V (chevron)') topOff = -(W / 2) * Math.tan(t);
    const ribW = TREAD_ANGLED.includes(p.treadType) ? p.treadW / Math.cos(t) : p.treadW;
    out.gapMm = two * d.pourR / N - ribW * (d.pourR / rc) - .2;
    out.slots = N;
    const gap = k => topOff / rc + two * (k + .5) / N;
    const used = new Set();
    for (let i = 0; i < p.pourN; i++) { const k = Math.floor(i * N / p.pourN) % N; used.add(k); out.pour.push(gap(k)); }
    const freeK = [...Array(N).keys()].filter(k => !used.has(k));
    for (let j = 0; j < p.ventN; j++) {
      const k = freeK.length ? freeK[Math.floor((j + .5) * freeK.length / p.ventN) % freeK.length] : Math.floor((j + .5) * N / p.ventN) % N;
      out.vent.push(gap(k));
    }
    return out;
  }

  /** Ângulos dos parafusos do molde (desfasados 90/n para nunca caírem no plano de corte do anel, y = 0). */
  function boltAngles(p, d) {
    const n = boltPlan(p, d).n, out = [];
    for (let i = 0; i < n; i++) out.push(rad(90 / n + 360 * i / n));
    return out;
  }

  /**
   * Molde duplo: portas laterais do anel de baixo (vazamento com funil e respiros), por onde enche a roda de baixo.
   * Ficam a meio caminho entre parafusos (os respiros também nos quartos) e longe do plano de corte das metades.
   */
  function sidePorts(p, d) {
    const two = 2 * Math.PI, ba = boltAngles(p, d), n = ba.length;
    const okSplit = a => Math.abs(Math.sin(a)) > Math.sin(rad(8));
    let mids, quarters;
    if (n) { mids = ba.map(b => b + Math.PI / n); quarters = ba.flatMap(b => [b + Math.PI / (2 * n), b + 3 * Math.PI / (2 * n)]); }
    else { mids = [...Array(8).keys()].map(i => Math.PI / 2 + two * i / 8); quarters = mids.map(a => a + two / 16); }
    mids = mids.filter(okSplit); quarters = quarters.filter(okSplit);
    const pour = [], used = new Set();
    for (let i = 0; i < Math.min(p.pourN, mids.length); i++) { const k = Math.floor(i * mids.length / p.pourN); used.add(k); pour.push(mids[k]); }
    const free = mids.filter((_, k) => !used.has(k)).concat(quarters);
    const vent = [];
    for (let j = 0; j < Math.min(p.ventN, free.length); j++) vent.push(free[Math.floor(j * free.length / p.ventN)]);
    return {pour, vent, bolts: ba, slotsPour: mids.length, slotsVent: free.length};
  }

  function profileR(p, d, z) {
    if (!d.moto) return d.Rt;
    const c = p.width / 2, s = p.crownDrop, R = (c * c + s * s) / (2 * s), dz = z - c;
    return d.Rt - R + Math.sqrt(Math.max(0, R * R - dz * dz));
  }
  function outerR(p, d, z) {
    let r = profileR(p, d, z);
    const ch = p.edgeChamfer;
    if (ch > 0) r = Math.min(r, d.Re - ch + z, d.Re - ch + (p.width - z));
    return r;
  }

  function boltPlan(p, d) {
    const b = BOLTS[p.boltSize];
    let n = p.boltN;
    if (p.boltAuto) { const rb = (d.Rt + d.Rm) / 2; n = Math.max(4, Math.ceil(2 * Math.PI * rb / 40)); n += n % 2; }
    // altura do molde fechado; no molde duplo: base + 2 anéis + separador + tampa
    const grip = p.stack ? p.baseT + 2 * (p.width + 2 * p.lipH) + p.midT + p.lidT : p.baseT + p.width + 2 * p.lipH + p.lidT;
    const protr = Math.max(1.5, 2 * b.pitch);
    let lmin, lmax, length = null, pocket = 0, baseNeed = 0;
    if (p.nutTrap) {
      const stack = b.washT + grip;
      lmin = stack - (p.baseT - 1.2) + b.nutH + protr; lmax = stack;
      const fits = LENGTHS.filter(L => L >= lmin - 1e-6 && L <= lmax + 1e-6);
      length = fits.length ? fits[fits.length - 1] : ([...LENGTHS].reverse().find(L => L <= lmax) || null);
      if (length) { pocket = (stack - length) + b.nutH + protr + .3; baseNeed = pocket + 1.2; }
    } else {
      lmin = 2 * b.washT + grip + b.nutH + protr; lmax = lmin + 10;
      length = LENGTHS.find(L => L >= lmin - 1e-6) || null;
    }
    return Object.assign({size: p.boltSize, n, grip, lmin, lmax, length, pocket, baseNeed, nuts: n,
      washers: p.nutTrap ? n : 2 * n}, b);
  }

  const keyAngle = (p, i) => 2 * Math.PI * i / p.keyN;
  function distPS(px, py, ax, ay, bx, by) {
    const vx = bx - ax, vy = by - ay;
    const t = Math.max(0, Math.min(1, ((px - ax) * vx + (py - ay) * vy) / (vx * vx + vy * vy)));
    return Math.hypot(px - (ax + t * vx), py - (ay + t * vy));
  }
  function distSS(a0, a1, b0, b1) {
    return Math.min(distPS(a0[0], a0[1], b0[0], b0[1], b1[0], b1[1]), distPS(a1[0], a1[1], b0[0], b0[1], b1[0], b1[1]),
      distPS(b0[0], b0[1], a0[0], a0[1], a1[0], a1[1]), distPS(b1[0], b1[1], a0[0], a0[1], a1[0], a1[1]));
  }
  function radLayout(p, delta) {
    const out = [];
    if (p.radN <= 0) return out;
    const off = p.keyN > 0 ? Math.PI / p.keyN : 0, step = 2 * Math.PI / p.radN, rows = Math.max(1, p.radRows);
    for (let k = 0; k < rows; k++) {
      const z = p.width * (k + 1) / (rows + 1);
      const o = off + (rows > 1 ? (k % 2 ? delta : -delta) : 0);
      for (let i = 0; i < p.radN; i++) out.push([step * i + o, z]);
    }
    return out;
  }
  function holesClash(p, d, holes) {
    if (p.keyN === 0 || p.radN === 0) return false;
    const hr = p.radD / 2, rb = d.Rr - p.keyDepth, r0 = d.Rr - p.radDp;
    for (const [ha] of holes) {
      const h0 = [r0 * Math.cos(ha), r0 * Math.sin(ha)], h1 = [d.Rr * Math.cos(ha), d.Rr * Math.sin(ha)];
      for (let k = 0; k < p.keyN; k++) {
        const ka = keyAngle(p, k), c = Math.cos(ka), s = Math.sin(ka);
        if (distPS(rb * c, rb * s, h0[0], h0[1], h1[0], h1[1]) < hr + p.keyBulb / 2 + .6) return true;
        if (distSS(h0, h1, [rb * c, rb * s], [d.Rr * c, d.Rr * s]) < hr + p.keyNeck / 2 + .6) return true;
      }
    }
    return false;
  }
  function staggerDelta(p) {
    if (!p.radStagger || p.radN <= 0 || p.radRows < 2) return 0;
    const step = 2 * Math.PI / p.radN;
    if (p.keyN === 0) return step / 4;
    const d = derived(p);
    for (let k = 40; k > 0; k--) { const dl = step / 4 * k / 40; if (!holesClash(p, d, radLayout(p, dl))) return dl; }
    return 0;
  }
  const radHoles = p => radLayout(p, staggerDelta(p));

  /**
   * Validação detalhada: [{message, fields: [ids dos parâmetros envolvidos], hint: 'valores que resolvem'}].
   * check(p) devolve só o texto (mensagem + sugestão).
   */
  function checkDetailed(p) {
    const e = [], d = derived(p);
    const E = (message, fields, hint) => e.push({message, fields: fields || [], hint: hint || ''});
    const f1 = v => (Math.round(v * 10) / 10).toFixed(1).replace(/\.0$/, '');
    const down = v => Math.floor(v * 2) / 2, up = v => Math.ceil(v * 2) / 2;     // arredonda a 0.5 mm
    const LBL = {tireD: 'Ø do pneu', width: 'largura', rimD: 'Ø da jante', rimT: 'espessura do aro', webT: 'espessura do disco',
      hubD: 'Ø do cubo', hubW: 'largura do cubo', boreS: 'Ø do eixo', wall: 'parede do anel', baseT: 'base', lidT: 'tampa',
      lipH: 'ressalto'};
    for (const k of Object.keys(LBL)) if (!(p[k] > 0)) E(`"${LBL[k]}" tem de ser maior que zero.`, [k]);
    if (e.length) return e;

    if (d.gap < 1) E('A jante tem de ter pelo menos 2 mm de diâmetro a menos que o pneu.', ['rimD', 'tireD'], `Ø da jante ≤ ${f1(down(p.tireD - 2))} mm.`);
    if (p.profile === 'Arredondado (mota)') {
      if (p.crownDrop <= 0) E('Perfil de mota: a redução nas bordas tem de ser > 0.', ['crownDrop']);
      else if (p.crownDrop > p.width / 2) E(`Perfil de mota: a redução nas bordas não pode passar de ${f1(p.width / 2)} mm.`, ['crownDrop', 'width']);
      else if (d.Re - d.Rr < 1.5) E(`Perfil de mota: nas bordas ficam só ${f1(d.Re - d.Rr)} mm de silicone.`, ['crownDrop', 'rimD', 'tireD'],
        `Redução nas bordas ≤ ${f1(Math.max(0, down(d.gap - 1.5)))} mm, ou Ø da jante ≤ ${f1(down(2 * (d.Re - 1.5)))} mm.`);
      if (!p.split) E('Com perfil de mota o anel do molde tem de ser em 2 metades.', ['split']);
    }
    const chMax = Math.min(p.width / 4, 3);
    if (p.edgeChamfer < 0) E('O chanfro das bordas não pode ser negativo.', ['edgeChamfer']);
    else if (p.edgeChamfer > chMax) E(`Chanfro das bordas demasiado grande: máx. ${f1(chMax)} mm.`, ['edgeChamfer']);
    if (p.keyN > 0) {
      if (p.keyNeck <= 0 || p.keyBulb <= 0 || p.keyDepth <= 0) E('Rasgos: pescoço, Ø do fundo e profundidade têm de ser > 0.', ['keyNeck', 'keyBulb', 'keyDepth']);
      else if (p.keyBulb < p.keyNeck + .4) E('Rasgos: o fundo redondo tem de ser mais largo que o pescoço.', ['keyBulb', 'keyNeck'], `Ø do fundo ≥ ${f1(p.keyNeck + .5)} mm.`);
      if (d.keyReach > p.rimT - 1) E(`Rasgos demasiado fundos para ${f1(p.rimT)} mm de aro.`, ['keyDepth', 'keyBulb', 'rimT'],
        `Profundidade ≤ ${f1(down(p.rimT - 1 - p.keyBulb / 2))} mm, ou espessura do aro ≥ ${f1(up(d.keyReach + 1))} mm.`);
      if (2 * Math.PI * (d.Rr - p.keyDepth) / p.keyN < p.keyBulb + 1.5) E('Demasiados rasgos para este diâmetro.', ['keyN', 'keyBulb'],
        `N.º de rasgos ≤ ${Math.floor(2 * Math.PI * (d.Rr - p.keyDepth) / (p.keyBulb + 1.5))}.`);
    }
    if (p.radN > 0) {
      const rows = Math.max(1, p.radRows);
      if (p.radD <= 0 || p.radDp <= 0) E('Furos radiais: Ø e profundidade têm de ser > 0.', ['radD', 'radDp']);
      else if (p.radDp > p.rimT - 1) E('Furos radiais demasiado fundos.', ['radDp', 'rimT'], `Profundidade ≤ ${f1(p.rimT - 1)} mm.`);
      else if (p.width / (rows + 1) < p.radD / 2 + .8) E('Furos radiais: demasiadas filas ou Ø grande demais para a largura.', ['radRows', 'radD'],
        `N.º de filas ≤ ${Math.max(1, Math.floor(p.width / (p.radD / 2 + .8)) - 1)}.`);
      else if (holesClash(p, d, radHoles(p))) E('Os furos radiais tocam nos rasgos.', ['radN', 'keyN', 'radD', 'radStagger'],
        p.keyN > 0 ? `Usa o mesmo n.º de furos e de rasgos (${p.keyN}) ou um divisor dele, ou desliga "Desencontrar as filas".` : '');
    }
    if (p.treadType !== 'Liso') {
      if (p.treadW <= 0 || p.treadDp <= 0) E('Piso: largura e profundidade das ranhuras têm de ser > 0.', ['treadW', 'treadDp']);
      if (TREAD_AROUND.includes(p.treadType)) {
        const w = TREAD_ANGLED.includes(p.treadType) ? p.treadW / Math.cos(rad(p.treadAngle)) : p.treadW;
        if (p.treadN * w > .7 * Math.PI * p.tireD) E('Piso: demasiadas ranhuras para o perímetro do pneu.', ['treadN', 'treadW', 'treadAngle'],
          `N.º de ranhuras ≤ ${Math.floor(.7 * Math.PI * p.tireD / w)}.`);
      }
      if (TREAD_CIRC.includes(p.treadType) && p.treadCircN * (p.treadW + 1.5) > p.width - 1) E('Piso: as ranhuras circunferenciais não cabem na largura.', ['treadCircN', 'treadW']);
      if (p.treadType !== 'Ranhuras axiais' && !p.split) E('Com este piso o anel do molde tem de ser em 2 metades.', ['split']);
    }
    if (p.webT > p.width) E('O disco central não pode ser mais largo que a roda.', ['webT'], `Espessura do disco ≤ ${f1(p.width)} mm.`);
    if (d.webOut - d.hubR < .5) E('O cubo é demasiado grande para o interior do aro.', ['hubD', 'rimT', 'rimD'],
      `Ø do cubo ≤ ${f1(down(2 * (d.webOut - .5)))} mm, ou espessura do aro ≤ ${f1(down(d.Rr - d.hubR - .5))} mm.`);
    const rb = boreCircR(p) + p.boreClr;
    if (rb > d.hubR - 1) E('O furo do eixo deixa menos de 1 mm de parede no cubo.', ['hubD', 'boreS'], `Ø do cubo ≥ ${f1(up(2 * (rb + 1)))} mm.`);
    if (p.boreType === BORE[2] && p.flatD >= p.boreS / 2) E('O plano do furo em D tem de ser menor que o raio.', ['flatD'],
      'Profundidade do plano = Ø do eixo − medida do plano ao lado redondo.');
    if (d.prot > 0 && (d.prot > p.lipH + p.baseT - 1 || d.prot > p.lipH + p.lidT - 1))
      E(`O cubo sai ${f1(d.prot)} mm para cada lado e não cabe no molde.`, ['baseT', 'lidT', 'hubW'],
        `Base e tampa ≥ ${f1(up(d.prot + 1 - p.lipH))} mm, ou largura do cubo ≤ ${f1(down(p.width + 2 * (p.lipH + Math.min(p.baseT, p.lidT) - 1)))} mm.`);
    if (d.spokes) {
      if (p.spokeW <= 0) E('Raios: a largura tem de ser > 0.', ['spokeW']);
      else if (p.spokeN * (p.spokeW + .8) > 2 * Math.PI * d.hubR) E('Raios demasiado largos (ou demasiados) para o cubo.', ['spokeN', 'spokeW', 'hubD'],
        `Largura dos raios ≤ ${f1(down(2 * Math.PI * d.hubR / p.spokeN - .8))} mm, ou Ø do cubo ≥ ${f1(up(p.spokeN * (p.spokeW + .8) / Math.PI))} mm.`);
    }
    if (d.flange && p.hubBoltN < 3) E('A "Flange para motor" precisa de pelo menos 3 furos de fixação.', ['hubBoltN']);
    if (p.setScrew && !d.flange) {
      const need = SET[p.setScrewSize] + 2;
      if (d.prot < need) E(`O parafuso de aperto ${p.setScrewSize} precisa de cubo saliente para a chave lá chegar.`, ['hubW', 'setScrew'],
        `Largura do cubo ≥ ${f1(up(p.width + 2 * need))} mm.`);
      if (d.hubR - rb < 2) E('O cubo é demasiado fino para o parafuso de aperto.', ['hubD'], `Ø do cubo ≥ ${f1(up(2 * (rb + 2)))} mm.`);
    }
    if (d.lights) {
      const span = d.webOut - d.hubR;
      if (p.lightD <= 0 || p.lightD > span - 1) E('Furos de alívio com Ø inválido.', ['lightD', 'lightN'], span > 1.5 ? `Ø entre 1 e ${f1(span - 1)} mm.` : 'Não há espaço: põe 0 furos ou escolhe "Disco cheio".');
      else if (p.lightN > 1 && 2 * Math.PI * d.lightR / p.lightN < p.lightD + 1) E('Demasiados furos de alívio para o Ø escolhido.', ['lightN', 'lightD'],
        `N.º de furos ≤ ${Math.floor(2 * Math.PI * d.lightR / (p.lightD + 1))}.`);
    }
    if (p.hubBoltN > 0) {
      const rc = p.hubBoltC / 2, hr = p.hubBoltD / 2;
      if (p.hubBoltD <= 0 || rc - hr < rb + .8 || rc + hr > d.webOut - .5) E('Furos de fixação: o círculo tem de ficar entre o furo do eixo e o aro.', ['hubBoltC', 'hubBoltD'],
        `Ø do círculo entre ${f1(up(2 * (rb + .8 + hr)))} e ${f1(down(2 * (d.webOut - .5 - hr)))} mm.`);
      if (d.lights && Math.abs(rc - d.lightR) < hr + p.lightD / 2 + .5) E('Furos de fixação e de alívio sobrepõem-se.', ['hubBoltC', 'lightD', 'lightN']);
      if (d.spokes && rc + hr > d.hubR - .5) E('Com raios, os furos de fixação têm de ficar dentro do cubo.', ['hubBoltC', 'hubD'],
        `Ø do cubo ≥ ${f1(up(2 * (rc + hr + .5)))} mm.`);
    }
    if (p.clr > p.lipH) E('Folga de encaixe exagerada.', ['clr']);
    const bp = boltPlan(p, d);
    if (bp.n > 0) {
      const need = Math.max(bp.hole + 3, bp.washD + 1);
      if (p.wall < need) E(`Com parafusos ${bp.size} a parede do anel é fina demais para a anilha.`, ['wall', 'boltSize'],
        `Parede ≥ ${f1(need)} mm, ou parafusos mais pequenos.`);
      if (!bp.length) E(`Não há parafuso ${bp.size} comercial com o comprimento necessário.`, ['boltSize']);
      else if (p.nutTrap && p.baseT < bp.baseNeed - 1e-6) E('A base é fina demais para embutir a porca.', ['baseT', 'nutTrap'],
        `Base ≥ ${f1(up(bp.baseNeed))} mm, ou desliga "Porca embutida".`);
    }
    if (d.free < 1.9 - 1e-6) {
      // espaço radial nas bordas = raio nas bordas − chanfro − ranhuras − raio da jante; precisa de ≥ 1.9 mm
      const deficit = Math.round((1.9 - d.free) * 1000) / 1000, opts = [];
      if (d.tread && d.treadDp - deficit >= .5) opts.push(`profundidade das ranhuras ≤ ${f1(down(d.treadDp - deficit))} mm`);
      if (d.moto && p.crownDrop - deficit >= .5) opts.push(`redução nas bordas ≤ ${f1(down(p.crownDrop - deficit))} mm`);
      else if (d.moto && p.crownDrop >= deficit) opts.push('perfil plano');
      if (p.edgeChamfer >= deficit) opts.push(`chanfro ≤ ${f1(down(p.edgeChamfer - deficit))} mm`);
      opts.push(`Ø da jante ≤ ${f1(down(p.rimD - 2 * deficit))} mm`);
      opts.push(`Ø do pneu ≥ ${f1(up(p.tireD + 2 * deficit))} mm`);
      E(`Não sobra silicone suficiente nas bordas do pneu (${f1(d.free)} mm; mínimo 1.9 mm): `
        + `${f1(d.Re)} (raio nas bordas) − ${f1(p.edgeChamfer)} (chanfro) − ${f1(d.treadDp)} (ranhuras) − ${f1(d.Rr)} (jante).`,
        ['rimD', 'tireD', 'crownDrop', 'treadDp', 'edgeChamfer'].filter(k => k !== 'crownDrop' || d.moto).filter(k => k !== 'treadDp' || d.tread),
        'Basta uma destas: ' + opts.join(' · ') + '.');
    }
    // furos de vazamento e respiros (só se o resto do pneu deixar espaço; senão o erro acima já explica)
    if (d.free >= 1.9 - 1e-6) {
      const pdF = p.pourSize && p.pourSize !== 'Manual (mm)' ? ['pourSize'] : ['pourD', 'pourSize'];
      const vdF = p.ventSize && p.ventSize !== 'Manual (mm)' ? ['ventSize'] : ['ventD', 'ventSize'];
      const roomTxt = `na face de cima do pneu há ${f1(d.topR - d.Rr)} mm de silicone entre a jante (Ø${f1(2 * d.Rr)}) e o bordo do pneu (Ø${f1(2 * d.topR)})`;
      // o que é preciso mudar para caber um furo de Ø x
      const fitHint = x => {
        const lack = x + .4 - (d.topR - d.Rr), o = [`Ø ≤ ${f1(down(d.holeMax))} mm${d.holeMax >= 3 ? ` (medida M${Math.floor(d.holeMax)})` : ''}`];
        if (d.moto && p.crownDrop - lack >= 0) o.push(`redução nas bordas ≤ ${f1(down(p.crownDrop - lack))} mm`);
        if (p.edgeChamfer - lack >= 0) o.push(`chanfro ≤ ${f1(down(p.edgeChamfer - lack))} mm`);
        o.push(`Ø da jante ≤ ${f1(down(p.rimD - 2 * lack))} mm`);
        return 'Basta uma destas: ' + o.join(' · ') + '.';
      };
      const sizeFields = ['rimD', 'edgeChamfer'].concat(d.moto ? ['crownDrop'] : []);
      if (!(d.pourD >= 1.5)) E('O furo de vazamento tem de ter pelo menos 1.5 mm.', pdF);
      else if (d.pourD > d.holeMax + 1e-6) E(`Furo de vazamento de Ø${f1(d.pourD)} mm não cabe: ${roomTxt}. Mais largo, abria por cima da jante e o silicone espalhava-se pela face dela.`,
        pdF.concat(sizeFields), fitHint(d.pourD));
      if (p.ventN > 0) {
        if (!(d.ventD >= .8)) E('Os respiros têm de ter pelo menos 0.8 mm.', vdF);
        else if (d.ventD > d.holeMax + 1e-6) E(`Respiros de Ø${f1(d.ventD)} mm não cabem: ${roomTxt}.`, vdF.concat(sizeFields), fitHint(d.ventD));
      }
      const lh = lidHoles(p, d);
      if (d.ribsAtTop) {
        // os furos ficam entre as ranhuras do piso: têm de caber no espaço entre duas ranhuras
        if (d.pourD <= d.holeMax && d.pourD > lh.gapMm) E(`Furo de vazamento de Ø${f1(d.pourD)} mm não cabe entre as ranhuras do piso (espaço de ${f1(Math.max(0, lh.gapMm))} mm).`,
          pdF.concat(['treadN', 'treadW']), `Ø ≤ ${f1(down(lh.gapMm))} mm, ou menos ranhuras (n.º ≤ ${Math.max(1, Math.floor(2 * Math.PI * d.pourR / (d.pourD + p.treadW + .4)))}).`);
        if (p.ventN > 0 && d.ventD <= d.holeMax && d.ventD > lh.gapMm) E(`Respiros de Ø${f1(d.ventD)} mm não cabem entre as ranhuras do piso.`, vdF.concat(['treadN']), `Ø dos respiros ≤ ${f1(down(lh.gapMm))} mm.`);
        if (p.pourN + p.ventN > lh.slots) E(`Há ${p.pourN + p.ventN} furos na tampa mas só ${lh.slots} espaços entre as ranhuras do piso.`,
          ['pourN', 'ventN', 'treadN'], `Furos de vazamento + respiros ≤ ${lh.slots}.`);
      } else {
        // furos à mesma distância do eixo: não se podem tocar (vazamentos e respiros alternados)
        const circ = 2 * Math.PI * d.pourR, total = p.pourN + p.ventN;
        const need = p.pourN * (d.pourD * 2) + p.ventN * d.ventD + total * 1.0;      // o funil do vazamento tem o dobro do Ø
        if (d.pourD <= d.holeMax && need > circ) E(`Furos a mais na tampa: ${p.pourN} de vazamento (funil Ø${f1(d.pourD * 2)}) e ${p.ventN} respiros não cabem à volta (perímetro ${f1(circ)} mm).`,
          ['pourN', 'ventN', 'pourD', 'pourSize'], `Reduz o n.º de furos ou o Ø. Por exemplo, ${Math.max(1, Math.floor((circ - p.ventN * (d.ventD + 1)) / (d.pourD * 2 + 1)))} de vazamento.`);
      }
    }
    // ---- molde duplo
    if (p.stack) {
      const kv = Math.min(d.ventD, p.keyBulb / 2 * .8) / 2;
      const minMid = Math.max(3, 2 * kv + 2);
      if (!(p.midT >= minMid)) E(`O separador do molde duplo tem de ter pelo menos ${f1(minMid)} mm.`, ['midT'], `Espessura do separador ≥ ${f1(up(minMid))} mm.`);
      if (d.prot > 0 && d.prot > p.lipH + p.midT / 2 - .5) E(`O cubo sai ${f1(d.prot)} mm de cada lado e as caixas das duas rodas no separador tocavam-se.`,
        ['midT', 'hubW'], `Espessura do separador ≥ ${f1(up(2 * (d.prot + .5 - p.lipH)))} mm.`);
      const sp = sidePorts(p, d), bp = boltPlan(p, d), bR = bp.hole / 2, rb = (d.Rt + d.Rm) / 2;
      if (p.pourN > sp.slotsPour) E(`No molde duplo há ${sp.slotsPour} sítios para portas de vazamento no anel de baixo (entre parafusos), e pediste ${p.pourN}.`,
        ['pourN', 'boltN', 'boltAuto'], `N.º de furos de vazamento ≤ ${sp.slotsPour}, ou mais parafusos.`);
      const clash = (angs, r) => angs.some(a => sp.bolts.some(b => rb * Math.abs(Math.sin(a - b)) < bR + r + .8));
      if (clash(sp.pour, d.pourD / 2)) E(`As portas laterais de vazamento (Ø${f1(d.pourD)}) ficam demasiado perto dos parafusos do molde.`,
        ['pourD', 'pourSize', 'boltN', 'boltAuto'], 'Usa menos parafusos (os espaços entre eles ficam maiores) ou um vazamento mais pequeno.');
      else if (clash(sp.vent, d.ventD / 2)) E('Os respiros laterais do molde duplo ficam demasiado perto dos parafusos.', ['ventN', 'ventD', 'boltN'], 'Usa menos respiros ou menos parafusos.');
    }
    return e;
  }
  function check(p) { return checkDetailed(p).map(x => x.hint ? x.message + ' ' + x.hint : x.message); }

  /* ---------------------------------------------------------------- construção 3D */
  function build(p, hq) {
    const {primitives: pr, booleans: bo, transforms: tr, extrusions: ex, geometries: ge, measurements: me} = J;
    const d = derived(p), W = p.width;
    const SEG = hq ? 112 : 56, SEGS = hq ? 32 : 16;
    const cyl = (r, z0, z1, x = 0, y = 0, seg = SEGS) => pr.cylinder({radius: r, height: z1 - z0, center: [x, y, (z0 + z1) / 2], segments: seg});
    const cone = (r0, z0, r1, z1, x = 0, y = 0, seg = SEGS) => pr.cylinderElliptic({height: z1 - z0, startRadius: [r0, r0], endRadius: [r1, r1], center: [x, y, (z0 + z1) / 2], segments: seg});
    const box = (cx, cy, cz, ang, L, w, H) => tr.translate([cx, cy, cz], tr.rotateZ(ang, pr.cuboid({size: [L, w, H]})));
    const rbox = (r0, r1, ang, w, z0, z1) => { const rc = (r0 + r1) / 2; return box(rc * Math.cos(ang), rc * Math.sin(ang), (z0 + z1) / 2, ang, r1 - r0, w, z1 - z0); };
    function revolve(pts) {
      // pts: [[r, z], ...] contorno fechado; garante sentido anti-horário
      const clean = pts.filter((q, i) => i === 0 || Math.abs(q[0] - pts[i - 1][0]) > 1e-6 || Math.abs(q[1] - pts[i - 1][1]) > 1e-6);
      let a = 0; for (let i = 0; i < clean.length; i++) { const [x1, y1] = clean[i], [x2, y2] = clean[(i + 1) % clean.length]; a += x1 * y2 - x2 * y1; }
      if (a < 0) clean.reverse();
      return ex.extrudeRotate({segments: SEG}, pr.polygon({points: clean}));
    }
    function prism(kind, s, flat, z0, z1, grow) {
      const r = s / 2 + grow;
      if (kind === BORE[1]) return tr.rotateZ(Math.PI / 6, pr.cylinder({radius: r / Math.cos(rad(30)), height: z1 - z0, center: [0, 0, (z0 + z1) / 2], segments: 6}));
      const c = cyl(r, z0, z1, 0, 0, SEGS * 2);
      if (kind === BORE[2] && flat > 0) {
        const xf = r - flat, big = 2 * r + 2;
        return bo.intersect(c, pr.cuboid({size: [xf + big, 2 * big, z1 - z0 + 1], center: [(xf - big) / 2, 0, (z0 + z1) / 2]}));
      }
      return c;
    }
    const U = list => list.length ? (list.length === 1 ? list[0] : bo.union(list)) : null;

    /* ---- jante */
    const Rr = d.Rr, rimT = p.rimT, hubR = d.hubR, webT = p.webT, wz0 = W / 2 - webT / 2, wz1 = W / 2 + webT / 2;
    const hz0 = Math.min(d.hz0, wz0), hz1 = Math.max(d.hz1, wz1);
    const ri = Math.max(.2, (p.boreType === BORE[2] ? p.boreS / 2 - p.flatD : p.boreS / 2) - .4);
    const rO = Rr - rimT;
    let rim;
    if (d.spokes) {
      const hub = revolve([[ri, hz0], [hubR, hz0], [hubR, hz1], [ri, hz1]]);
      const ringR = revolve([[rO, 0], [Rr, 0], [Rr, W], [rO, W]]);
      const r_in = hubR - .3, r_out = rO + .3, sw = p.spokeW, sp = [];
      for (let i = 0; i < p.spokeN; i++) {
        const a0 = 2 * Math.PI * i / p.spokeN;
        if (p.rimStyle === 'Raios retos') sp.push(rbox(r_in, r_out, a0, sw, wz0, wz1));
        else {
          const a1 = a0 + rad(p.spokeSweep);
          const x0 = r_in * Math.cos(a0), y0 = r_in * Math.sin(a0), x1 = r_out * Math.cos(a1), y1 = r_out * Math.sin(a1);
          sp.push(box((x0 + x1) / 2, (y0 + y1) / 2, W / 2, Math.atan2(y1 - y0, x1 - x0), Math.hypot(x1 - x0, y1 - y0), sw, webT));
        }
      }
      rim = bo.union(hub, ringR, ...sp);
    } else {
      rim = revolve([[ri, hz0], [hubR, hz0], [hubR, wz0], [rO, wz0], [rO, 0], [Rr, 0], [Rr, W], [rO, W], [rO, wz1], [hubR, wz1], [hubR, hz1], [ri, hz1]]);
    }
    const out = Rr + .1, zlo = Math.min(0, hz0), zhi = Math.max(W, hz1);
    const cuts = [];
    if (p.keyN > 0) {
      const rb = Rr - p.keyDepth;
      for (let i = 0; i < p.keyN; i++) {
        const a = keyAngle(p, i);
        cuts.push(rbox(rb, out + .5, a, p.keyNeck, -.1, W + .1));
        cuts.push(cyl(p.keyBulb / 2, -.1, W + .1, rb * Math.cos(a), rb * Math.sin(a)));
      }
    }
    if (p.radN > 0) {
      const hr = p.radD / 2, r0 = Rr - p.radDp, L = out + .5 - r0;
      for (const [a, z] of radHoles(p)) {
        const c = tr.rotateY(Math.PI / 2, pr.cylinder({radius: hr, height: L, segments: SEGS}));
        cuts.push(tr.translate([0, 0, z], tr.rotateZ(a, tr.translate([r0 + L / 2, 0, 0], c))));
      }
    }
    if (d.lights) for (let i = 0; i < p.lightN; i++) { const a = 2 * Math.PI * (i + .5) / p.lightN; cuts.push(cyl(p.lightD / 2, zlo - .1, zhi + .1, d.lightR * Math.cos(a), d.lightR * Math.sin(a))); }
    if (p.hubBoltN > 0) for (let i = 0; i < p.hubBoltN; i++) { const a = 2 * Math.PI * i / p.hubBoltN, rc = p.hubBoltC / 2; cuts.push(cyl(p.hubBoltD / 2, zlo - .1, zhi + .1, rc * Math.cos(a), rc * Math.sin(a))); }
    if (p.setScrew && !d.flange && d.prot > 0) {
      const sr = SET[p.setScrewSize] / 2, L = hubR + .2;
      cuts.push(tr.translate([L / 2, 0, d.hz0 / 2], tr.rotateY(Math.PI / 2, pr.cylinder({radius: sr, height: L, segments: SEGS}))));
    }
    cuts.push(prism(p.boreType, p.boreS, p.flatD, zlo - .2, zhi + .2, p.boreClr));
    rim = bo.subtract(rim, U(cuts));

    /* ---- peça de teste de encaixe: só o cubo (furo do eixo, aperto e, na flange, os furos de fixação) */
    if (p._only === 'hubTest') {
      let rT = hubR;
      if (p.hubBoltN > 0) rT = Math.max(rT, p.hubBoltC / 2 + p.hubBoltD / 2 + 2);
      rT = Math.min(rT, rO - .3);
      const g = bo.intersect(rim, cyl(rT, zlo - 1, zhi + 1, 0, 0, SEG));
      return [{key: 'hubTest', name: 'Teste de encaixe do cubo', polys: ge.geom3.toPolygons(g), volume: Math.abs(me.measureVolume(g)) / 1000}];
    }

    /* ---- forma do pneu e anel */
    const Re = d.Re, Rt = d.Rt, Rm = d.Rm, lip = p.lipH, clr = p.clr;
    const nz = d.moto ? (hq ? 48 : 24) : 1;
    const zs = new Set([0, W]);
    for (let i = 1; i < nz; i++) zs.add(W * i / nz);
    if (p.edgeChamfer > 0) { zs.add(Math.min(W / 2, p.edgeChamfer + (Rt - Re))); zs.add(Math.max(W / 2, W - p.edgeChamfer - (Rt - Re))); zs.add(p.edgeChamfer); zs.add(W - p.edgeChamfer); }
    const zl = [...zs].filter(z => z >= 0 && z <= W).sort((a, b) => a - b);
    const prof = zl.map(z => [outerR(p, d, z), z]);                 // perfil exterior com chanfro
    const tireIn = Rr - d.reach - .2;
    let tire = revolve([[tireIn, 0], ...prof, [tireIn, W]]);
    let ring = revolve([[Re, -lip], [Rm, -lip], [Rm, W + lip], [Re, W + lip], [Re, W], ...[...prof].reverse(), [Re, 0]]);

    let ribs = null;
    if (d.tread) {
      const tt = p.treadType, w = p.treadW, r0 = Re - p.treadDp - .3, r1 = Rt + .6, L = r1 - r0, rc = (r0 + r1) / 2, t = rad(p.treadAngle), parts = [];
      const strip = (a, zc, toff, ang, len) => tr.translate([0, 0, zc], tr.rotateZ(a + toff / rc, tr.translate([rc, 0, 0], tr.rotateX(-ang, pr.cuboid({size: [L, w, len]})))));
      if (TREAD_AROUND.includes(tt)) {
        const lo = [], hi = [];
        for (let j = 0; j < p.treadN; j++) {
          const a = 2 * Math.PI * j / p.treadN;
          if (tt === 'Ranhuras axiais' || tt === 'Blocos') parts.push(rbox(r0, r1, a, w, -.1, W + .1));
          else if (tt === 'Diagonais') parts.push(strip(a, W / 2, 0, t, W / Math.cos(t) + 2 * w));
          else { const off = -(W / 4) * Math.tan(t); lo.push(strip(a, W / 4, off, t, (W / 2) / Math.cos(t) + w)); hi.push(strip(a, 3 * W / 4, off, -t, (W / 2) / Math.cos(t) + w)); }
        }
        if (lo.length) { parts.push(bo.intersect(U(lo), cyl(r1 + .1, -.1, W / 2, 0, 0, SEG))); parts.push(bo.intersect(U(hi), cyl(r1 + .1, W / 2, W + .1, 0, 0, SEG))); }
      }
      if (TREAD_CIRC.includes(tt)) for (let k = 0; k < p.treadCircN; k++) { const z = W * (k + 1) / (p.treadCircN + 1); parts.push(revolve([[r0, z - w / 2], [r1, z - w / 2], [r1, z + w / 2], [r0, z + w / 2]])); }
      if (parts.length) {
        const inset = revolve([[.5, 0], ...zl.map(z => [profileR(p, d, z) - p.treadDp, z]), [.5, W]]);
        ribs = bo.subtract(bo.intersect(U(parts), cyl(Rt + .6, 0, W, 0, 0, SEG)), inset);
        ring = bo.union(ring, ribs);
      }
    }
    tire = bo.subtract(tire, rim);
    if (ribs) tire = bo.subtract(tire, ribs);

    /* ---- parafusos do molde */
    const bp = boltPlan(p, d), bolts = [];
    if (bp.n > 0) { const rbolt = (Rt + Rm) / 2; for (const a of boltAngles(p, d)) bolts.push([rbolt * Math.cos(a), rbolt * Math.sin(a), a]); }
    const stack = !!p.stack, midT = p.midT;
    const Z2 = stack ? W + 2 * lip + midT : 0;              // desvio em z da segunda roda (molde duplo)
    const boltR = bp.hole / 2, zB0 = -lip - p.baseT, zL1 = W + lip + p.lidT, prot = d.prot;
    const zTop = zL1 + Z2;                                   // face de cima da tampa (da pilha toda)
    const zMidPin = W + lip + midT / 2;                      // molde duplo: o pino de baixo acaba a meio do separador
    // segmento cilíndrico (ou cónico, com r1) entre dois pontos, para as portas laterais e os canais de ar
    function seg(x0, y0, z0, x1, y1, z1, r0, r1) {
      const dx = x1 - x0, dy = y1 - y0, dz = z1 - z0, L = Math.hypot(dx, dy, dz);
      let g = r1 == null ? pr.cylinder({radius: r0, height: L, segments: SEGS})
                         : pr.cylinderElliptic({height: L, startRadius: [r0, r0], endRadius: [r1, r1], segments: SEGS});
      g = tr.rotateY(Math.PI / 2 - Math.atan2(dz, Math.hypot(dx, dy)), g);
      g = tr.rotateZ(Math.atan2(dy, dx), g);
      return tr.translate([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], g);
    }

    /* ---- base */
    const ax = .01;
    let base = revolve(prot > 0
      ? [[ax, zB0], [Rm, zB0], [Rm, -lip], [Re - clr, -lip], [Re - clr, 0], [hubR + clr, 0], [hubR + clr, -prot], [ax, -prot]]
      : [[ax, zB0], [Rm, zB0], [Rm, -lip], [Re - clr, -lip], [Re - clr, 0], [ax, 0]]);
    base = bo.union(base, prism(p.boreType, p.boreS, p.flatD, -prot - .01, stack ? zMidPin - .4 : zL1, -clr));
    const bc = [];
    for (const [x, y, a] of bolts) {
      bc.push(cyl(boltR, zB0 - .1, .1, x, y));
      if (p.nutTrap) bc.push(tr.translate([x, y, 0], tr.rotateZ(a, pr.cylinder({radius: (bp.nutS / 2 + clr) / Math.cos(rad(30)), height: bp.pocket + .1, center: [0, 0, zB0 - .1 + (bp.pocket + .1) / 2], segments: 6}))));
    }
    if (bc.length) base = bo.subtract(base, U(bc));

    /* ---- anel (furos + metades) */
    if (bolts.length) ring = bo.subtract(ring, U(bolts.map(([x, y]) => cyl(boltR, -lip - .1, W + lip + .1, x, y))));
    const splitRing = (g, keyA, keyB, label, z0) => {
      if (!p.split) return [[keyA, label, g]];
      const big = Rm + 2, h = W + 2 * lip + 2, zc = z0 + W / 2;
      return [[keyA, label + ' A', bo.intersect(g, pr.cuboid({size: [2 * big, big, h], center: [0, big / 2, zc]}))],
              [keyB, label + ' B', bo.intersect(g, pr.cuboid({size: [2 * big, big, h], center: [0, -big / 2, zc]}))]];
    };
    let rings, mid = null, ring2 = null;
    if (!stack) rings = splitRing(ring, 'ringA', 'ringB', 'Anel', 0);
    else {
      // anel de cima: igual, subido; anel de baixo: com portas laterais de vazamento (com funil) e respiros
      ring2 = tr.translate([0, 0, Z2], ring);
      const sp = sidePorts(p, d), pc = [];
      const port = (a, dia, funnel) => {
        const zin = W - dia / 2 - .3, rin = outerR(p, d, Math.max(0, zin)) - .6, rout = Rm + 1;
        const zout = Math.min(W + lip - dia / 2 - .6, zin + (rout - rin) * Math.tan(rad(20)));
        const c = Math.cos(a), s = Math.sin(a);
        pc.push(seg(rin * c, rin * s, zin, rout * c, rout * s, zout, dia / 2));
        if (funnel) {
          // funil no lado de fora: cone ao longo da porta, sem passar o topo do anel
          const fl = Math.min(p.wall * .45, dia * 1.2), k = fl / (rout - rin), rf = Math.min(dia, (W + lip - .4) - zout);
          const fx0 = rout - fl, fz0 = zout - (zout - zin) * k;
          pc.push(seg(fx0 * c, fx0 * s, fz0, rout * c, rout * s, zout, dia / 2, Math.max(dia / 2 + .2, rf)));
        }
      };
      for (const a of sp.pour) port(a, d.pourD, true);
      for (const a of sp.vent) port(a, d.ventD, false);
      if (pc.length) ring = bo.subtract(ring, U(pc));
      rings = splitRing(ring, 'ringA', 'ringB', 'Anel inferior', 0).concat(splitRing(ring2, 'ring2A', 'ring2B', 'Anel superior', Z2));

      /* ---- separador: tampa da roda de baixo e base da de cima (ressaltos nas duas faces, pino da roda de cima) */
      const q0 = W, q1 = W + lip, q2 = W + lip + midT, q3 = Z2;
      mid = revolve(prot > 0
        ? [[ax, q0 + prot], [hubR + clr, q0 + prot], [hubR + clr, q0], [Re - clr, q0], [Re - clr, q1], [Rm, q1], [Rm, q2], [Re - clr, q2], [Re - clr, q3], [hubR + clr, q3], [hubR + clr, q3 - prot], [ax, q3 - prot]]
        : [[ax, q0], [Re - clr, q0], [Re - clr, q1], [Rm, q1], [Rm, q2], [Re - clr, q2], [Re - clr, q3], [ax, q3]]);
      mid = bo.union(mid, prism(p.boreType, p.boreS, p.flatD, zMidPin + .01, zTop, -clr));   // pino da roda de cima
      const mc = [cyl(boreCircR(p) + clr, q0 - .2, zMidPin, 0, 0)];                         // encaixe do pino de baixo
      for (const [x, y] of bolts) mc.push(cyl(boltR, q0 - .2, q3 + .2, x, y));
      if (p.keyVents && p.keyN > 0) {
        // ar dos rasgos da roda de baixo: furo para cima até meio do separador e canal radial para fora
        const rk = Rr - p.keyDepth, kv = Math.min(d.ventD, p.keyBulb / 2 * .8) / 2;
        for (let i = 0; i < p.keyN; i++) {
          const a = keyAngle(p, i), c = Math.cos(a), s = Math.sin(a);
          mc.push(cyl(kv, q0 - .2, zMidPin + kv, rk * c, rk * s));
          mc.push(seg(rk * c, rk * s, zMidPin, (Rm + 1) * c, (Rm + 1) * s, zMidPin, kv));
        }
      }
      mid = bo.subtract(mid, U(mc));
    }

    /* ---- tampa */
    const rh = boreCircR(p) + clr;
    let lid = revolve(prot > 0
      ? [[hubR + clr, W], [Re - clr, W], [Re - clr, W + lip], [Rm, W + lip], [Rm, zL1], [rh, zL1], [rh, W + prot], [hubR + clr, W + prot]]
      : [[rh, W], [Re - clr, W], [Re - clr, W + lip], [Rm, W + lip], [Rm, zL1], [rh, zL1]]);
    const lc = [];
    for (const [x, y] of bolts) lc.push(cyl(boltR, W + lip - .1, zL1 + .1, x, y));
    const pd = d.pourD, pr2 = pd / 2, fdep = Math.min(.7 * p.lidT, pr2 * 1.5), rp = d.pourR;
    const lh = lidHoles(p, d);                      // ângulos: entre as ranhuras do piso, se as houver
    for (const a of lh.pour) { const x = rp * Math.cos(a), y = rp * Math.sin(a); lc.push(cyl(pr2, W - .1, zL1 + .1, x, y)); lc.push(cone(pr2, zL1 - fdep, pr2 * 2, zL1 + .01, x, y)); }
    const vr = d.ventD / 2;
    for (const a of lh.vent) lc.push(cyl(vr, W - .1, zL1 + .1, rp * Math.cos(a), rp * Math.sin(a)));
    if (p.keyVents && p.keyN > 0) { const rb = Rr - p.keyDepth, kv = Math.min(vr, p.keyBulb / 2 * .8); for (let i = 0; i < p.keyN; i++) { const a = keyAngle(p, i); lc.push(cyl(kv, W - .1, zL1 + .1, rb * Math.cos(a), rb * Math.sin(a))); } }
    if (lc.length) lid = bo.subtract(lid, U(lc));
    if (stack) lid = tr.translate([0, 0, Z2], lid);              // molde duplo: a tampa fecha a roda de cima

    /* ---- fixação (só para ver; sem booleanas) */
    const hwTop = [], hwBot = [];
    if (bp.n > 0 && bp.length) {
      const zh = zTop + bp.washT;
      for (const [x, y, a] of bolts) {
        hwTop.push(cyl(bp.headD / 2, zh, zh + bp.d, x, y), cyl(bp.d / 2, zh - bp.length, zh, x, y), revolveAt(x, y, bp.d / 2 + .1, bp.washD / 2, zTop, zTop + bp.washT));
        const nz1 = p.nutTrap ? zB0 + bp.pocket : zB0 - bp.washT;
        if (!p.nutTrap) hwBot.push(revolveAt(x, y, bp.d / 2 + .1, bp.washD / 2, zB0 - bp.washT, zB0));
        hwBot.push(tr.translate([x, y, 0], tr.rotateZ(a, pr.cylinder({radius: bp.nutS / 2 / Math.cos(rad(30)), height: bp.nutH, center: [0, 0, nz1 - bp.nutH / 2], segments: 6}))));
      }
    }
    function revolveAt(x, y, r0, r1, z0, z1) { return tr.translate([x, y, 0], ex.extrudeRotate({segments: SEGS}, pr.polygon({points: [[r0, z0], [r1, z0], [r1, z1], [r0, z1]]}))); }

    const parts = [['rim', 'Jante', rim], ['tire', 'Pneu (silicone)', tire], ['base', 'Base', base], ...rings, ['lid', 'Tampa', lid]];
    if (stack) parts.push(['mid', 'Separador', mid], ['rim2', 'Jante (de cima)', tr.translate([0, 0, Z2], rim)], ['tire2', 'Pneu (de cima)', tr.translate([0, 0, Z2], tire)]);
    const res = parts.map(([key, name, g]) => ({key, name, polys: ge.geom3.toPolygons(g), volume: Math.abs(me.measureVolume(g)) / 1000}));
    for (const [key, list] of [['hwTop', hwTop], ['hwBot', hwBot]]) {
      if (!list.length) continue;
      const polys = []; for (const g of list) for (const q of ge.geom3.toPolygons(g)) polys.push(q);
      res.push({key, name: key === 'hwTop' ? 'Parafusos e anilhas' : 'Porcas', polys, volume: 0});
    }
    return res;
  }

  function toTriangles(polys) {
    let n = 0; for (const q of polys) n += q.vertices.length - 2;
    const pos = new Float32Array(n * 9); let o = 0;
    for (const q of polys) {
      const v = q.vertices;
      for (let i = 1; i < v.length - 1; i++) for (const w of [v[0], v[i], v[i + 1]]) { pos[o++] = w[0]; pos[o++] = w[1]; pos[o++] = w[2]; }
    }
    return pos;
  }

  return {BORE, SPOKES, TREAD_AROUND, TREAD_CIRC, TREAD_ANGLED, BOLTS, SET, derived, boltPlan, check, checkDetailed, build, toTriangles, staggerDelta, profileR, lidHoles, sidePorts, boltAngles};
}

/* =====================================================================================
   PARÂMETROS (mesmas chaves do add-in do Fusion)
   ===================================================================================== */
const L = (id, label, v, tip, step = .1) => ({id, label, kind: 'len', v, tip, step});
const I = (id, label, v, lo, hi, tip) => ({id, label, kind: 'int', v, lo, hi, tip});
const B = (id, label, v, tip) => ({id, label, kind: 'bool', v, tip});
const S = (id, label, opts, v, tip) => ({id, label, kind: 'list', opts, v, tip});
const TREADS = ['Liso', 'Ranhuras axiais', 'Diagonais', 'Em V (chevron)', 'Circunferenciais', 'Blocos'];
const RIM_STYLES = ['Disco com furos de alívio', 'Disco cheio', 'Raios retos', 'Raios inclinados', 'Flange para motor'];
const RIM_MATS = {'Alumínio 6061': 2.70, 'Alumínio 7075': 2.81, 'Aço': 7.85, 'Aço inox': 8.0, 'Titânio': 4.43, 'PLA': 1.24, 'PETG': 1.27, 'ABS': 1.04, 'Nylon (PA)': 1.14, 'TPU': 1.21};
const PRINT_MATS = ['PLA', 'PETG', 'ABS', 'Nylon (PA)', 'TPU'];
const METALS = ['Alumínio 6061', 'Alumínio 7075', 'Aço', 'Aço inox', 'Titânio'];

const TABS = [
  ['Roda', [
    ['Dimensões', [L('tireD', 'Ø exterior do pneu', 64, 'Diâmetro final da roda.', .5), L('width', 'Largura', 18, '', .5), L('rimD', 'Ø exterior da jante', 48, 'Silicone = (pneu − jante) / 2.', .5)]],
    ['Perfil do pneu', [S('profile', 'Perfil', ['Plano', 'Arredondado (mota)'], 'Plano'), L('crownDrop', 'Redução do raio nas bordas', 3, 'Perfil em arco: maior no meio.'), L('edgeChamfer', 'Chanfro nas bordas', .8, 'Evita rasgar ao desmoldar e desfiar nas curvas. 0 = aresta viva.')]],
    ['Piso', [S('treadType', 'Padrão do piso', TREADS, 'Liso'), I('treadN', 'N.º de ranhuras à volta', 16, 1, 120), I('treadCircN', 'N.º de ranhuras circunferenciais', 2, 1, 10), I('treadAngle', 'Ângulo (graus)', 30, 5, 70), L('treadW', 'Largura das ranhuras', 3), L('treadDp', 'Profundidade das ranhuras', 1.5)]],
  ]],
  ['Jante', [
    ['Tipo', [S('rimStyle', 'Tipo de jante', RIM_STYLES, RIM_STYLES[0]), I('spokeN', 'N.º de raios', 5, 3, 12), L('spokeW', 'Largura dos raios', 3.5), I('spokeSweep', 'Inclinação dos raios (graus)', 25, 5, 60)]],
    ['Aro e disco', [L('rimT', 'Espessura do aro', 8), L('webT', 'Espessura do disco/raios', 4), I('lightN', 'Furos de alívio', 5, 0, 24), L('lightD', 'Ø dos furos de alívio', 7)]],
    ['Cubo e eixo', [L('hubD', 'Ø do cubo', 12), L('hubW', 'Largura do cubo', 18, 'Maior que a roda = cubo saliente.'), S('boreType', 'Furo do eixo', ['Redondo', 'Hexagonal', 'D (com plano)'], 'D (com plano)'), L('boreS', 'Ø do eixo / entre faces', 4), L('flatD', 'Profundidade do plano (D)', .5, '', .05), L('boreClr', 'Folga no furo', .1, '', .05), B('setScrew', 'Parafuso de aperto', false), S('setScrewSize', 'Medida do aperto', ['M2', 'M2.5', 'M3', 'M4'], 'M3')]],
    ['Furos de fixação no cubo', [I('hubBoltN', 'N.º de furos', 0, 0, 12), L('hubBoltD', 'Ø dos furos', 3.2), L('hubBoltC', 'Ø do círculo de furação', 14)]],
    ['Material', [S('rimMat', 'Material da jante', Object.keys(RIM_MATS), 'Alumínio 6061')]],
  ]],
  ['Fixação', [
    ['Rasgos em fechadura', [I('keyN', 'N.º de rasgos', 10, 0, 60, 'O silicone enche-os e o pneu não roda.'), L('keyNeck', 'Largura do pescoço', 2), L('keyBulb', 'Ø do fundo redondo', 3.5), L('keyDepth', 'Profundidade (ao centro do fundo)', 4)]],
    ['Furos radiais no aro', [I('radN', 'N.º de furos por fila', 10, 0, 60), I('radRows', 'N.º de filas', 2, 1, 6), L('radD', 'Ø dos furos', 2.5), L('radDp', 'Profundidade', 3), B('radStagger', 'Desencontrar as filas', false)]],
  ]],
  ['Molde', [
    ['Paredes e encaixes', [L('wall', 'Parede do anel', 10), L('baseT', 'Espessura da base', 4), L('lidT', 'Espessura da tampa', 4), L('lipH', 'Ressalto de centragem', 3), L('clr', 'Folga de encaixe', .2, '', .05), B('split', 'Anel em 2 metades', true)]],
    ['Parafusos', [S('boltSize', 'Medida', ['M2.5', 'M3', 'M4', 'M5', 'M6'], 'M3'), B('boltAuto', 'N.º automático', true), I('boltN', 'N.º de parafusos', 4, 0, 16), B('nutTrap', 'Porca embutida na base', false)]],
    ['Vazamento', [I('pourN', 'N.º de furos de vazamento', 2, 1, 12), S('pourSize', 'Medida do vazamento', ['Manual (mm)', 'M3', 'M4', 'M5', 'M6'], 'Manual (mm)', 'M3 = furo de Ø3 mm, M4 = Ø4 mm, … Útil para tapar o furo com um parafuso depois de vazar.'), L('pourD', 'Ø do vazamento', 5, 'Tem de caber no espaço do silicone por baixo da tampa; se não couber, aparece um erro com o máximo.'), I('ventN', 'N.º de respiros', 4, 0, 24), S('ventSize', 'Medida dos respiros', ['Manual (mm)', 'M2', 'M2.5', 'M3'], 'Manual (mm)'), L('ventD', 'Ø dos respiros', 1.5), B('keyVents', 'Respiro sobre cada rasgo', true)]],
    ['Molde duplo', [B('stack', 'Molde duplo: 2 rodas empilhadas', false,
        'Base, anel, separador, anel e tampa, com os mesmos parafusos a atravessar tudo. A roda de baixo enche-se por portas laterais no anel de baixo; a de cima pela tampa. As duas vazam na mesma sessão.'),
      L('midT', 'Espessura do separador', 5, 'A placa entre as duas rodas: tampa da de baixo e base da de cima.')]],
    ['Material', [S('moldMat', 'Material do molde', PRINT_MATS, 'PLA')]],
  ]],
];
const PARAMS = {}; for (const [, groups] of TABS) for (const [, items] of groups) for (const it of items) PARAMS[it.id] = it;
const DEFAULTS = Object.fromEntries(Object.values(PARAMS).map(it => [it.id, it.v]));

const PRESETS = {
  'Beetle 1.5 kg — Ø64 × 18': {},
  'Antweight 150 g — Ø35 × 10': {tireD: 35, width: 10, rimD: 25, rimT: 5, webT: 3, lightN: 0, hubD: 8, hubW: 10, boreS: 3, keyN: 8, keyNeck: 1.4, keyBulb: 2.2, keyDepth: 2.4, radN: 8, radRows: 1, radD: 1.6, radDp: 2, wall: 8, baseT: 3, lidT: 3, lipH: 2, pourD: 3.5, ventD: 1.2, edgeChamfer: .5},
  'Hobby 1.36 kg — Ø76 × 25': {tireD: 76, width: 25, rimD: 56, rimT: 9, webT: 5, lightN: 6, lightD: 8, hubD: 16, hubW: 25, boreType: 'Redondo', boreS: 8, keyN: 12, keyNeck: 2.5, keyBulb: 4.5, keyDepth: 5, radN: 12, radD: 3, radDp: 4, wall: 12, baseT: 5, lidT: 5, boltSize: 'M4', pourD: 6, edgeChamfer: 1},
};
const TREAD_PRESETS = {'Liso': {}, 'Ranhuras axiais': {treadN: 16, treadW: 2.5, treadDp: 1.5}, 'Diagonais': {treadN: 14, treadW: 2.5, treadDp: 1.5, treadAngle: 30}, 'Em V (chevron)': {treadN: 12, treadW: 2.5, treadDp: 1.8, treadAngle: 35}, 'Circunferenciais': {treadCircN: 2, treadW: 2, treadDp: 1.2}, 'Blocos': {treadN: 14, treadCircN: 1, treadW: 2.5, treadDp: 1.8}};

/* =====================================================================================
   API PÚBLICA
   ===================================================================================== */
const CALC = GEOM(null);                       // contas sem geometria (validação, parafusos, …)
const PRESET_IDS = {beetle: 'Beetle 1.5 kg — Ø64 × 18', antweight: 'Antweight 150 g — Ø35 × 10', hobby: 'Hobby 1.36 kg — Ø76 × 25'};
const MOLD_DENS = {PLA: 1.24, PETG: 1.27, ABS: 1.04, 'Nylon (PA)': 1.14, TPU: 1.21};
const SILICONE_DENSITY = 1.1;

/** Junta os valores por defeito, aplica a predefinição pedida e converte tipos (texto de URL/atributos → número/bool). */
function normalize(params, base) {
  const src = Object.assign({}, params || {});
  let p = Object.assign({}, base || DEFAULTS);
  const preset = src.preset;
  if (preset) {
    const name = PRESET_IDS[preset] || preset;
    if (PRESETS[name]) p = Object.assign({}, DEFAULTS, PRESETS[name]);
  }
  for (const k of Object.keys(src)) {
    const it = PARAMS[k];
    if (!it) continue;
    let v = src[k];
    if (it.kind === 'len') { v = typeof v === 'number' ? v : parseFloat(String(v).replace(',', '.')); if (!isFinite(v)) continue; }
    else if (it.kind === 'int') { v = Math.round(typeof v === 'number' ? v : parseFloat(v)); if (!isFinite(v)) continue; v = Math.max(it.lo, Math.min(it.hi, v)); }
    else if (it.kind === 'bool') { v = v === true || v === 1 || /^(1|true|sim|yes|on)$/i.test(String(v)); }
    else if (it.kind === 'list') { v = String(v); if (!it.opts.includes(v)) { const hit = it.opts.find(o => o.toLowerCase() === v.toLowerCase() || o.toLowerCase().startsWith(v.toLowerCase())); if (!hit) continue; v = hit; } }
    p[k] = v;
  }
  return p;
}

function validate(params) { return CALC.check(normalize(params)); }
/** Validação com os campos envolvidos e a sugestão de valores: [{message, fields, hint}]. */
function validateDetailed(params) { return CALC.checkDetailed(normalize(params)); }

/** Resumo e lista de material. Com `parts` (resultado de build) inclui volumes e massas medidos. */
function summary(params, parts) {
  const p = normalize(params), d = CALC.derived(p), bp = CALC.boltPlan(p, d);
  const get = k => parts ? (parts.find(x => x.key === k) || {}).volume : null;
  const wheels = p.stack ? 2 : 1;                        // molde duplo: 2 rodas de cada vez
  const vol1 = get('tire'), vol = vol1 && vol1 * wheels, rimV = get('rim');
  const moldV = parts ? parts.filter(x => ['base', 'ringA', 'ringB', 'lid', 'mid', 'ring2A', 'ring2B'].includes(x.key)).reduce((a, x) => a + x.volume, 0) : null;
  const r1 = v => v == null ? null : Math.round(v * 10) / 10;
  const out = {
    errors: CALC.check(p),
    wheels,
    siliconeThicknessMm: r1(d.gap),
    siliconePerWheelMl: r1(vol1),
    siliconeVolumeMl: r1(vol), siliconeMassG: r1(vol && vol * SILICONE_DENSITY), siliconePrepareMl: r1(vol && vol * 1.2),
    profile: d.moto ? {type: 'mota', centerDiameterMm: r1(2 * d.Rt), edgeDiameterMm: r1(2 * d.Re)} : {type: 'plano', diameterMm: r1(2 * d.Rt)},
    rim: {style: p.rimStyle, material: p.rimMat, massG: r1(rimV && rimV * RIM_MATS[p.rimMat]), machined: METALS.includes(p.rimMat)},
    wheelMassG: r1(rimV && vol1 && rimV * RIM_MATS[p.rimMat] + vol1 * SILICONE_DENSITY),
    mold: {diameterMm: r1(2 * d.Rm), heightMm: r1(bp.grip), split: p.split, material: p.moldMat, stacked: !!p.stack,
           filamentG: r1(moldV && moldV * MOLD_DENS[p.moldMat] * .45)},
    bolts: bp.n > 0 && bp.length ? {count: bp.n, size: bp.size, lengthMm: bp.length, nuts: bp.nuts, washers: bp.washers, nutTrap: !!p.nutTrap} : null,
    staggerDeg: p.radStagger && p.radRows > 1 && p.radN > 0 ? r1(2 * CALC.staggerDelta(p) * 180 / Math.PI) : null,
    lidHoles: {pourCount: p.pourN, pourDiameterMm: r1(d.pourD), ventCount: p.ventN, ventDiameterMm: r1(d.ventD), maxDiameterMm: r1(Math.max(0, d.holeMax))},
  };
  const bom = [];
  bom.push(`${wheels > 1 ? '2 jantes' : 'Jante'} em ${p.rimMat}${out.rim.machined ? ' (maquinada)' : ' (impressa)'}`);
  bom.push(`Silicone de moldagem Shore 20–30A: ${vol ? '~' + Math.round(vol * 1.2 * SILICONE_DENSITY) + ' g' : '…'}${wheels > 1 ? ' (para as 2 rodas)' : ''}`);
  bom.push(p.stack
    ? `Molde duplo impresso em ${p.moldMat}: base, ${p.split ? '2 + 2 metades de anel' : '2 anéis'}, separador, tampa`
    : `Molde impresso em ${p.moldMat}: base, ${p.split ? '2 metades do anel' : 'anel'}, tampa`);
  if (out.bolts) {
    bom.push(`${bp.n} × parafuso ${bp.size} × ${bp.length} mm (DIN 912)`);
    bom.push(`${bp.nuts} × porca ${bp.size} (DIN 934)${p.nutTrap ? ' — embutidas na base' : ''}`);
    bom.push(`${bp.washers} × anilha ${bp.size} (DIN 125)`);
  }
  if (p.setScrew && p.rimStyle !== 'Flange para motor') bom.push(`1 × parafuso de aperto ${p.setScrewSize} (grub screw)`);
  if (p.hubBoltN > 0) bom.push(`${p.hubBoltN} × parafuso para fixar a jante (furos Ø${p.hubBoltD} mm)`);
  bom.push('Desmoldante (vaselina ou spray) para o molde');
  out.bom = bom;
  return out;
}

/* ---- motor de geometria: worker (não bloqueia a página) com recurso à thread principal */
let worker = null, jobSeq = 0;
function makeWorker() {
  try {
    const src = `importScripts(${JSON.stringify(JSCAD_URL)});
const G = (${GEOM.toString()})(self.jscadModeling);
onmessage = e => {
  const {id, p, hq} = e.data;
  try {
    const t0 = Date.now();
    const parts = G.build(p, hq).map(x => ({key: x.key, name: x.name, volume: x.volume, pos: G.toTriangles(x.polys)}));
    postMessage({id, parts, ms: Date.now() - t0}, parts.map(x => x.pos.buffer));
  } catch (err) { postMessage({id, error: String(err && err.stack || err)}); }
};`;
    return new Worker(URL.createObjectURL(new Blob([src], {type: 'text/javascript'})));
  } catch (e) { return null; }
}
let jscadPromise = null;
function loadJscad() {
  if (global.jscadModeling) return Promise.resolve(global.jscadModeling);
  if (!jscadPromise) jscadPromise = new Promise((res, rej) => {
    const s = document.createElement('script'); s.src = JSCAD_URL; s.onload = () => res(global.jscadModeling); s.onerror = () => rej(new Error('Não foi possível carregar a JSCAD.'));
    document.head.appendChild(s);
  });
  return jscadPromise;
}
function runLocal(p, hq) {
  return loadJscad().then(J => {
    const G = GEOM(J), t0 = Date.now();
    const parts = G.build(p, hq).map(x => ({key: x.key, name: x.name, volume: x.volume, pos: G.toTriangles(x.polys)}));
    return {parts, ms: Date.now() - t0};
  });
}
/**
 * Gera a geometria. Devolve {parts: [{key, name, volume (cm³), pos (Float32Array de triângulos, mm)}], ms, params, summary}.
 * opts.quality: 'preview' (rápida) ou 'high' (para exportar).
 */
function build(params, opts) {
  const p = normalize(params), hq = !!(opts && opts.quality === 'high');
  if (opts && opts.only === 'hubTest') p._only = 'hubTest';      // só a peça de teste do cubo
  const errs = CALC.check(p);
  if (errs.length) { const e = new Error(errs.join(' ')); e.errors = errs; return Promise.reject(e); }
  const id = ++jobSeq;
  const done = res => Object.assign(res, {params: p, summary: p._only ? null : summary(p, res.parts)});
  if (worker === null) worker = makeWorker() || false;
  if (!worker) return runLocal(p, hq).then(done);
  return new Promise((resolve, reject) => {
    let settled = false;
    const onMsg = e => {
      if (e.data.id !== id) return;
      settled = true; worker.removeEventListener('message', onMsg);
      e.data.error ? reject(new Error(e.data.error)) : resolve(done(e.data));
    };
    worker.addEventListener('message', onMsg);
    worker.addEventListener('error', () => { if (settled) return; settled = true; worker = false; runLocal(p, hq).then(done).then(resolve, reject); }, {once: true});
    worker.postMessage({id, p, hq});
  });
}

/* ---- ficheiros: STL binário, ZIP sem compressão, JSON do add-in, LEIA-ME */
function stlBinary(name, pos) {
  const n = pos.length / 9, buf = new ArrayBuffer(84 + n * 50), dv = new DataView(buf);
  const head = ('Roda+Molde ' + name).slice(0, 79);
  for (let i = 0; i < head.length; i++) dv.setUint8(i, head.charCodeAt(i) & 0x7f);
  dv.setUint32(80, n, true);
  let o = 84;
  for (let t = 0; t < n; t++) {
    const i = t * 9;
    const ax = pos[i + 3] - pos[i], ay = pos[i + 4] - pos[i + 1], az = pos[i + 5] - pos[i + 2];
    const bx = pos[i + 6] - pos[i], by = pos[i + 7] - pos[i + 1], bz = pos[i + 8] - pos[i + 2];
    let nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx; const l = Math.hypot(nx, ny, nz) || 1;
    dv.setFloat32(o, nx / l, true); dv.setFloat32(o + 4, ny / l, true); dv.setFloat32(o + 8, nz / l, true); o += 12;
    for (let k = 0; k < 9; k++) { dv.setFloat32(o, pos[i + k], true); o += 4; }
    dv.setUint16(o, 0, true); o += 2;
  }
  return new Uint8Array(buf);
}
const CRC = (() => { const t = new Uint32Array(256); for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1; t[n] = c >>> 0; } return t; })();
function crc32(u8) { let c = 0xffffffff; for (let i = 0; i < u8.length; i++) c = CRC[(c ^ u8[i]) & 0xff] ^ (c >>> 8); return (c ^ 0xffffffff) >>> 0; }
function zip(files) {
  const enc = new TextEncoder(), chunks = [], central = []; let offset = 0;
  for (const f of files) {
    const name = enc.encode(f.name), data = typeof f.data === 'string' ? enc.encode(f.data) : f.data, crc = crc32(data);
    const h = new DataView(new ArrayBuffer(30));
    h.setUint32(0, 0x04034b50, true); h.setUint16(4, 20, true); h.setUint16(6, 0x0800, true);
    h.setUint32(14, crc, true); h.setUint32(18, data.length, true); h.setUint32(22, data.length, true); h.setUint16(26, name.length, true);
    chunks.push(new Uint8Array(h.buffer), name, data);
    const c = new DataView(new ArrayBuffer(46));
    c.setUint32(0, 0x02014b50, true); c.setUint16(4, 20, true); c.setUint16(6, 20, true); c.setUint16(8, 0x0800, true);
    c.setUint32(16, crc, true); c.setUint32(20, data.length, true); c.setUint32(24, data.length, true); c.setUint16(28, name.length, true); c.setUint32(42, offset, true);
    central.push(new Uint8Array(c.buffer), name);
    offset += 30 + name.length + data.length;
  }
  const cdSize = central.reduce((a, x) => a + x.length, 0);
  const e = new DataView(new ArrayBuffer(22));
  e.setUint32(0, 0x06054b50, true); e.setUint16(8, files.length, true); e.setUint16(10, files.length, true); e.setUint32(12, cdSize, true); e.setUint32(16, offset, true);
  return new Blob([...chunks, ...central, new Uint8Array(e.buffer)], {type: 'application/zip'});
}
function addinJson(params) { return JSON.stringify(normalize(params), null, 2); }
function readme(p, s, withHub) {
  return [
    `Roda Ø${p.tireD} × ${p.width} mm, jante Ø${p.rimD} (${p.rimStyle}, ${p.rimMat})`, '',
    'Ficheiros (mm, eixo Z = eixo da roda):',
    '  Jante.stl            - jante' + (s.rim.machined ? ' (para maquinar ou imprimir protótipo)' : '') + (p.stack ? ' - faz 2' : ''),
    '  Molde_Base.stl       - base com ressalto e pino central',
    ...(p.stack ? [
      (p.split ? '  Molde_Anel_inferior_A/B.stl' : '  Molde_Anel_inferior.stl') + ' - anel de baixo, com as portas laterais (funil) e os respiros da roda de baixo',
      '  Molde_Separador.stl  - tampa da roda de baixo e base da de cima (ressalto nas 2 faces, pino da roda de cima)',
      (p.split ? '  Molde_Anel_superior_A/B.stl' : '  Molde_Anel_superior.stl') + ' - anel de cima',
    ] : [p.split ? '  Molde_Anel_A/B.stl   - as duas metades do anel' : '  Molde_Anel.stl       - anel']),
    '  Molde_Tampa.stl      - tampa com funis de vazamento e respiros (imprime virada ao contrário)',
    '  Pneu_referencia.stl  - forma do silicone (não é para imprimir)',
    ...(withHub ? ['  Teste_encaixe_cubo.stl - só o cubo com o furo do eixo: imprime primeiro e experimenta no motor'] : []),
    '  parametros_addin.json - copia para AddIns/RobotWheelMold/last_settings.json para abrir o add-in com estes valores', '',
    `Silicone: ${s.siliconeVolumeMl} mL${p.stack ? ` para as 2 rodas (${s.siliconePerWheelMl} mL cada)` : ''} (~${Math.round(s.siliconeMassG)} g). Prepara ~${Math.round(s.siliconePrepareMl)} mL.`,
    s.bolts ? `Parafusos: ${s.bolts.count} x ${s.bolts.size} x ${s.bolts.lengthMm} mm (DIN 912) + ${s.bolts.nuts} porcas + ${s.bolts.washers} anilhas.` : 'Sem parafusos de fecho.',
    '', ...(p.stack ? [
      'Montagem (molde duplo): base -> jante 1 no pino -> anel de baixo -> separador -> jante 2 no pino do separador',
      '  -> anel de cima -> tampa -> parafusos. Desmoldante no molde, nunca nas jantes.',
      'Vazamento: primeiro a roda de baixo, pelo funil lateral do anel de baixo, devagar, até o silicone sair pelos',
      '  respiros laterais (o ar dos rasgos sai pelos canais do separador). Depois a de cima, pelo funil da tampa.',
    ] : [
      'Montagem: base -> jante no pino -> anel -> tampa -> parafusos. Desmoldante no molde, nunca na jante.',
      'Vaza devagar por um funil até o silicone sair pelos respiros.']), '',
    'Gerado por Roda + Molde - https://github.com/DvdDuarte/robot-wheel-mold',
  ].join('\r\n');
}
const STL_NAMES = {rim: 'Jante', base: 'Molde_Base', ringA: 'Molde_Anel_A', ringB: 'Molde_Anel_B', lid: 'Molde_Tampa', tire: 'Pneu_referencia',
  mid: 'Molde_Separador', ring2A: 'Molde_Anel_superior_A', ring2B: 'Molde_Anel_superior_B'};
/** STL de uma peça (Uint8Array). */
function toSTL(part) { return stlBinary(STL_NAMES[part.key] || part.key, part.pos); }
/** Gera em alta qualidade e devolve {blob, filename, summary, params} com o .zip de todas as peças,
 *  incluindo a peça de teste de encaixe do cubo (opts.hubTest = false para a deixar de fora). */
function exportZip(params, opts) {
  const withHub = !(opts && opts.hubTest === false);
  return build(params, {quality: 'high'}).then(res => {
    const p = res.params, files = [];
    for (const x of res.parts) {
      if (!STL_NAMES[x.key]) continue;
      let nm = STL_NAMES[x.key];
      if (p.stack && (x.key === 'ringA' || x.key === 'ringB')) nm = nm.replace('Molde_Anel', 'Molde_Anel_inferior');
      if (!p.split) nm = nm.replace(/_A$/, '');
      files.push({name: nm + '.stl', data: stlBinary(nm, x.pos)});
    }
    const finish = () => {
      files.push({name: 'parametros_addin.json', data: addinJson(p)});
      files.push({name: 'LEIA-ME.txt', data: readme(p, res.summary, withHub)});
      return {blob: zip(files), filename: `roda-molde-${p.tireD}x${p.width}.zip`, summary: res.summary, params: p};
    };
    if (!withHub) return finish();
    return exportHubTest(p).then(h => { files.push({name: 'Teste_encaixe_cubo.stl', data: h.data}); return finish(); });
  });
}

/** Peça de teste de encaixe (só o cubo com o furo do eixo). Devolve {blob, filename, data} com o STL. */
function exportHubTest(params) {
  return build(params, {quality: 'high', only: 'hubTest'}).then(res => {
    const p = res.params, part = res.parts[0];
    const data = stlBinary('Teste encaixe cubo', part.pos);
    return {data, blob: new Blob([data], {type: 'model/stl'}), part,
            filename: `teste-cubo-${p.boreType === 'D (com plano)' ? 'D' : p.boreType === 'Hexagonal' ? 'hex' : 'redondo'}${p.boreS}mm.stl`};
  });
}

/** Lista simples dos parâmetros (para gerar formulários ou documentação). */
function schema() {
  const out = [];
  for (const [tab, groups] of TABS) for (const [group, items] of groups) for (const it of items)
    out.push({id: it.id, label: it.label, tab, group, type: it.kind === 'len' ? 'mm' : it.kind === 'int' ? 'integer' : it.kind === 'bool' ? 'boolean' : 'option',
              default: it.v, min: it.kind === 'int' ? it.lo : (it.kind === 'len' ? 0 : undefined), max: it.kind === 'int' ? it.hi : undefined,
              options: it.opts, help: it.tip || undefined});
  return out;
}

global.RobotWheelMold = Object.assign(global.RobotWheelMold || {}, {
  version: VERSION,
  defaults: () => Object.assign({}, DEFAULTS),
  presets: () => Object.assign({}, PRESET_IDS),
  schema, normalize, validate, validateDetailed, summary, build, exportZip, exportHubTest, toSTL, addinJson,
  _internal: {GEOM, CALC, TABS, PARAMS, DEFAULTS, PRESETS, TREAD_PRESETS, RIM_STYLES, RIM_MATS, METALS, PRINT_MATS, zip},
});
})(typeof window !== 'undefined' ? window : self);
