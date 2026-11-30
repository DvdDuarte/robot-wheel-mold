/*!
 * Roda + Molde - componente para incorporar noutros sites
 * https://github.com/DvdDuarte/robot-wheel-mold  ·  Licença MIT
 *
 *   <script src="https://dvdduarte.github.io/robot-wheel-mold/web/embed.js"></script>
 *   <robot-wheel-mold preset="beetle" tire-d="64" width="18" ui="full" height="720"></robot-wheel-mold>
 *
 * Atributos: qualquer parâmetro em kebab-case (tire-d, rim-d, bore-type, …) ou params='{"tireD":64}',
 *            preset (beetle | antweight | hobby), ui (full | compact | viewer), height (px).
 * Métodos:   el.setParams({...}, replace?) · el.getState() → Promise · el.setView({explode, cut, …})
 *            el.download('zip' | 'hubTest' | 'json') · el.resetView()
 * Eventos:   rwm-ready · rwm-change · rwm-built · rwm-error · rwm-exported   (detail = {params, errors, summary, …})
 * Documentação: https://dvdduarte.github.io/robot-wheel-mold/web/integracao.html
 */
(function () {
  "use strict";
  if (window.customElements && customElements.get('robot-wheel-mold')) return;
  const script = document.currentScript;
  const BASE = script ? new URL('.', script.src).href : 'https://dvdduarte.github.io/robot-wheel-mold/web/';
  const APP = BASE + 'index.html';
  const APP_ORIGIN = new URL(APP).origin;
  const RESERVED = ['params', 'preset', 'ui', 'height', 'src', 'title', 'class', 'style', 'id'];
  const camel = s => s.replace(/-([a-z])/g, (_, c) => c.toUpperCase());

  class RobotWheelMoldElement extends HTMLElement {
    constructor() {
      super();
      this._seq = 0; this._wait = {}; this._ready = false; this._queue = [];
      this._onMessage = this._onMessage.bind(this);
    }
    connectedCallback() {
      if (this._frame) return;
      const qs = new URLSearchParams();
      let extra = {};
      try { extra = JSON.parse(this.getAttribute('params') || '{}'); } catch (e) { console.warn('robot-wheel-mold: atributo params não é JSON válido'); }
      for (const a of Array.from(this.attributes)) {
        if (RESERVED.includes(a.name) || a.name.startsWith('data-') || a.name.startsWith('aria-')) continue;
        qs.set(camel(a.name), a.value);
      }
      for (const k in extra) qs.set(k, extra[k]);
      if (this.hasAttribute('preset')) qs.set('preset', this.getAttribute('preset'));
      qs.set('ui', this.getAttribute('ui') || 'full');
      const f = document.createElement('iframe');
      f.src = APP + '?' + qs.toString();
      f.title = this.getAttribute('title') || 'Roda + Molde: gerador de rodas com pneu em silicone';
      f.loading = 'lazy';
      f.allow = 'fullscreen';
      f.style.cssText = 'width:100%;border:0;display:block;border-radius:10px;height:' + (parseInt(this.getAttribute('height'), 10) || 720) + 'px';
      if (!this.style.display) this.style.display = 'block';
      this.appendChild(f);
      this._frame = f;
      window.addEventListener('message', this._onMessage);
    }
    disconnectedCallback() { window.removeEventListener('message', this._onMessage); }
    _onMessage(ev) {
      if (!this._frame || ev.source !== this._frame.contentWindow || ev.origin !== APP_ORIGIN) return;
      const m = ev.data; if (!m || typeof m.rwm !== 'string') return;
      if (m.rwm === 'ready') { this._ready = true; const q = this._queue; this._queue = []; q.forEach(x => this._post(x)); }
      if (m.id != null && this._wait[m.id]) { this._wait[m.id](m); delete this._wait[m.id]; }
      this.dispatchEvent(new CustomEvent('rwm-' + m.rwm, {detail: m, bubbles: true}));
    }
    _post(msg) {
      if (!this._ready) { this._queue.push(msg); return; }
      this._frame.contentWindow.postMessage(msg, APP_ORIGIN);
    }
    _ask(msg) {
      const id = ++this._seq;
      return new Promise(res => { this._wait[id] = res; this._post(Object.assign({id}, msg)); });
    }
    /** Altera parâmetros (só os indicados; replace = true parte dos valores por defeito). */
    setParams(params, replace) { return this._ask({rwm: 'setParams', params, replace: !!replace}); }
    /** Devolve {params, errors, summary, view}. */
    getState() { return this._ask({rwm: 'getState'}); }
    /** Visibilidade: {rim, tire, mold, hw, explode, cut}. */
    setView(view) { return this._ask({rwm: 'setView', view}); }
    resetView() { return this._ask({rwm: 'resetView'}); }
    /** Descarga: 'zip' (todas as peças), 'hubTest' (teste de encaixe do cubo) ou 'json' (parâmetros do add-in). */
    download(what) { return this._ask({rwm: 'download', what: what || 'zip'}); }
  }
  customElements.define('robot-wheel-mold', RobotWheelMoldElement);

  /** Atalho: RobotWheelMold.embed('#sitio', {preset: 'beetle', ui: 'compact', height: 640, params: {...}}) */
  window.RobotWheelMold = window.RobotWheelMold || {};
  window.RobotWheelMold.embed = function (target, opts) {
    const host = typeof target === 'string' ? document.querySelector(target) : target;
    if (!host) throw new Error('RobotWheelMold.embed: elemento não encontrado');
    const o = opts || {}, el = document.createElement('robot-wheel-mold');
    if (o.preset) el.setAttribute('preset', o.preset);
    if (o.ui) el.setAttribute('ui', o.ui);
    if (o.height) el.setAttribute('height', String(o.height));
    if (o.params) el.setAttribute('params', JSON.stringify(o.params));
    host.appendChild(el);
    return el;
  };
})();
