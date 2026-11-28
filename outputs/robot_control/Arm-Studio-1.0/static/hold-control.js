// One physical press owns one lease. A response can only update that same press.
export class HoldControl {
  constructor({buttons, canStart, enabled, request, changed, invalidate, settled}) {
    Object.assign(this, {buttons, canStart, enabled, request, changed, invalidate, settled});
    this.press = null;
    this.revision = 0;
    this.notice = '';
    this.noticeKind = '';
    this.suppressedClicks = new WeakSet();
    for (const button of buttons) this.bind(button);
    window.addEventListener('pointerup', event => this.pointerEnd(event, 'released'), true);
    window.addEventListener('pointercancel', event => this.pointerEnd(event, 'pointer_cancel'), true);
    window.addEventListener('keyup', event => {
      if (this.press?.source.kind === 'key' && event.code === this.press.source.code) {
        event.preventDefault();
        this.stop('released');
      }
    }, true);
    window.addEventListener('blur', () => this.stop('window_blur'));
    document.addEventListener('visibilitychange', () => {
      if (document.hidden) this.stop('page_hidden');
    });
    window.addEventListener('pagehide', () => this.stop('page_hidden'));
  }

  get busy() { return this.press !== null; }

  bind(button) {
    button.addEventListener('pointerdown', event => {
      if (!this.enabled()) { this.suppressedClicks.delete(button); return; }
      if (event.button !== 0 || !event.isPrimary) return;
      this.suppressedClicks.add(button);
      event.preventDefault();
      button.focus({preventScroll: true});
      if (this.start(button, {kind: 'pointer', id: event.pointerId})) {
        try { button.setPointerCapture(event.pointerId); }
        catch { this.stop('capture_lost'); }
      }
    });
    button.addEventListener('pointermove', event => {
      const p = this.press;
      if (p?.source.kind !== 'pointer' || p.source.id !== event.pointerId) return;
      const rect = button.getBoundingClientRect();
      // Captured pointers do not emit pointerleave when crossing the button edge.
      if (event.clientX < rect.left || event.clientX >= rect.right ||
          event.clientY < rect.top || event.clientY >= rect.bottom || !(event.buttons & 1)) {
        this.stop('pointer_left');
      }
    });
    button.addEventListener('pointerleave', event => this.pointerEnd(event, 'pointer_left'));
    button.addEventListener('lostpointercapture', event => this.pointerEnd(event, 'capture_lost'));
    button.addEventListener('blur', () => {
      if (this.press?.button === button) this.stop('focus_left');
    });
    button.addEventListener('keydown', event => {
      if (event.key !== ' ' && event.key !== 'Enter') return;
      if (event.repeat) { event.preventDefault(); return; }
      if (!this.enabled()) { this.suppressedClicks.delete(button); return; }
      this.suppressedClicks.add(button);
      event.preventDefault();
      this.start(button, {kind: 'key', code: event.code});
    });
    button.addEventListener('click', event => {
      if (this.enabled() || this.suppressedClicks.has(button)) {
        event.preventDefault();
        event.stopImmediatePropagation();
        this.suppressedClicks.delete(button);
      }
    });
    button.addEventListener('contextmenu', event => {
      if (this.enabled()) { event.preventDefault(); this.stop('context_menu'); }
    });
  }

  pointerEnd(event, reason) {
    if (this.press?.source.kind === 'pointer' && this.press.source.id === event.pointerId) this.stop(reason);
  }

  start(button, source) {
    if (this.busy || !this.canStart() || document.hidden) return false;
    const p = {
      button, source, phase: 'starting', identity: crypto.randomUUID(),
      session: this.canStart().session_id, axis: button.dataset.axis,
      direction: Number(button.dataset.sign), startedAt: performance.now(),
      startSettled: false, stopSettled: false, renewing: false,
    };
    this.press = p;
    this.revision++;
    this.notice = '';
    this.noticeKind = '';
    this.invalidate();
    this.changed();
    p.timer = setInterval(() => this.renew(p), 100);
    this.request('jog_start', this.payload(p, {
      axis: p.axis, direction: p.direction,
      speed_deg_s: Number(document.getElementById('speed').value),
    })).then(() => {
      if (this.press !== p || p.phase !== 'starting') return;
      // The desktop lease may already have expired after an abnormally late reply.
      if (performance.now() - p.startedAt >= 300) return this.stop('start_delayed');
      p.phase = 'holding';
      this.renew(p);
    }).catch(() => {
      if (this.press === p && p.phase !== 'stopping') this.stop('start_failed');
    }).finally(() => {
      p.startSettled = true;
      if (this.press === p) { this.revision++; this.changed(); this.settled(); }
    });
    return true;
  }

  payload(p, extra = {}) { return {session_id: p.session, press_id: p.identity, ...extra}; }

  async renew(p) {
    if (this.press !== p || p.phase !== 'holding' || p.renewing) return;
    p.renewing = true;
    try { await this.request('jog_keepalive', this.payload(p)); }
    catch { if (this.press === p && p.phase === 'holding') this.stop('keepalive_failed'); }
    finally { p.renewing = false; }
  }

  stop(reason = 'released') {
    const p = this.press;
    if (!p) return Promise.resolve();
    if (p.phase === 'stopping') return p.stopPromise || Promise.resolve();
    clearInterval(p.timer);
    p.phase = 'stopping';
    this.revision++;
    this.noticeKind = 'stopping';
    this.notice = ({start_failed: '启动未确认；已取消本次按住，等待停止反馈。',
      start_delayed: '启动响应延迟；已取消本次按住，等待停止反馈。',
      keepalive_failed: '持续控制续期中断；已取消本次按住，等待停止反馈。'})[reason] || '已请求停止，等待停止与保持反馈。';
    if (p.source.kind === 'pointer' && p.button.hasPointerCapture(p.source.id)) p.button.releasePointerCapture(p.source.id);
    this.changed();
    // Send immediately, including before jog_start resolves. Do not abort or queue behind start.
    p.stopPromise = this.request('jog_stop', this.payload(p), true).catch(() => {
      if (this.press === p) {
        this.notice = '停止请求未获确认；续期已取消，正在等待状态。请核实现机。';
        this.noticeKind = 'unknown';
      }
    }).finally(() => {
      p.stopSettled = true;
      if (this.press === p) { this.revision++; this.changed(); this.settled(); }
    });
    return p.stopPromise;
  }

  observe(control, readRevision) {
    const p = this.press;
    // A GET begun before the last input/ack cannot confirm the current operation.
    if (!p || readRevision !== this.revision) return;
    const c = control.continuous || {};
    if (p.phase !== 'stopping') {
      if (control.session_id !== p.session || control.state === 'fault' ||
          control.continuous_supported !== true || c.stopping ||
          (p.phase === 'holding' && !c.active && !control.busy)) this.stop('controller_stopped');
    } else if (p.startSettled && p.stopSettled && !c.active && !c.stopping && !control.busy) {
      this.press = null;
      this.revision++;
      this.notice = '已收到停止反馈；本次按住已结束。';
      this.noticeKind = 'idle';
    }
  }
}
