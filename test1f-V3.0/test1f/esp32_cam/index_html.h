#ifndef INDEX_HTML_H
#define INDEX_HTML_H

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
  <title>ESP32S3 CAM 魔方调试</title>
  <style>
    :root {
      color-scheme: dark;
      --bg: #111827;
      --panel: #1f2937;
      --panel-soft: #243244;
      --line: #334155;
      --text: #e5e7eb;
      --muted: #94a3b8;
      --accent: #38bdf8;
      --ok: #22c55e;
      --warn: #f59e0b;
      --danger: #ef4444;
    }

    * { box-sizing: border-box; }

    body {
      margin: 0;
      font-family: "Segoe UI", Arial, sans-serif;
      background: var(--bg);
      color: var(--text);
    }

    .page {
      max-width: 1400px;
      margin: 0 auto;
      padding: 16px;
      display: grid;
      grid-template-columns: minmax(320px, 1.2fr) minmax(320px, 1fr);
      gap: 16px;
    }

    .panel {
      background: var(--panel);
      border: 1px solid var(--line);
      border-radius: 14px;
      overflow: hidden;
    }

    .panel-header {
      padding: 14px 16px;
      border-bottom: 1px solid var(--line);
      display: flex;
      justify-content: space-between;
      gap: 12px;
      align-items: center;
      flex-wrap: wrap;
    }

    .panel-title {
      font-size: 18px;
      font-weight: 700;
    }

    .panel-body {
      padding: 16px;
    }

    .badge-row, .btn-row, .coord-list, .stats {
      display: flex;
      flex-wrap: wrap;
      gap: 10px;
    }

    .badge {
      padding: 6px 10px;
      border-radius: 999px;
      background: var(--panel-soft);
      border: 1px solid var(--line);
      color: var(--muted);
      font-size: 13px;
    }

    .preview-wrap {
      position: relative;
      width: 100%;
      border-radius: 12px;
      overflow: hidden;
      background: #000;
      aspect-ratio: 4 / 3;
      border: 1px solid var(--line);
    }

    #preview {
      width: 100%;
      height: 100%;
      object-fit: contain;
      display: block;
      background: #000;
    }

    .overlay, .overlay-canvas {
      position: absolute;
      inset: 0;
      width: 100%;
      height: 100%;
    }

    .overlay {
      pointer-events: none;
    }

    .overlay-canvas {
      pointer-events: none;  /* 让鼠标穿透，不影响拖拽 marker */
    }

    .marker {
      position: absolute;
      width: 22px;
      height: 22px;
      margin-left: -11px;
      margin-top: -11px;
      border-radius: 50%;
      border: 2px solid #fff;
      background: rgba(56, 189, 248, 0.85);
      box-shadow: 0 0 0 2px rgba(15, 23, 42, 0.75);
      pointer-events: auto;
      touch-action: none;
      cursor: grab;
      display: flex;
      align-items: center;
      justify-content: center;
      font-size: 11px;
      font-weight: 700;
      user-select: none;
    }

    .marker.dragging {
      cursor: grabbing;
      background: rgba(245, 158, 11, 0.95);
    }

    button {
      border: 1px solid var(--line);
      background: var(--panel-soft);
      color: var(--text);
      border-radius: 10px;
      padding: 10px 14px;
      cursor: pointer;
      font-size: 14px;
      min-height: 42px;
    }

    button.primary { background: #0f4c66; border-color: #146c94; }
    button.success { background: #174b2d; border-color: #1f7a43; }
    button.warn { background: #5e4209; border-color: #8a610d; }
    button.danger { background: #5d1919; border-color: #893030; }

    .coord-item, .card {
      background: var(--panel-soft);
      border: 1px solid var(--line);
      border-radius: 10px;
      padding: 10px 12px;
      color: var(--muted);
      font-size: 13px;
    }

    .status {
      min-height: 48px;
      padding: 12px 14px;
      border-radius: 10px;
      background: #0f172a;
      border: 1px solid var(--line);
      color: var(--muted);
      white-space: pre-wrap;
      line-height: 1.5;
    }

    .sub-title {
      margin: 0 0 12px;
      font-size: 15px;
      color: var(--text);
    }

    .current-grid {
      display: grid;
      grid-template-columns: repeat(6, minmax(72px, 1fr));
      gap: 8px;
    }

    .current-cell {
      min-height: 66px;
      border-radius: 10px;
      border: 1px solid var(--line);
      display: flex;
      align-items: center;
      justify-content: center;
      text-align: center;
      font-size: 13px;
      font-weight: 700;
      padding: 8px;
      color: #111827;
    }

    .cube-grid {
      display: grid;
      grid-template-columns: repeat(12, minmax(38px, 1fr));
      gap: 6px;
      margin-top: 10px;
    }

    .cube-cell {
      min-height: 52px;
      border-radius: 10px;
      border: 1px solid var(--line);
      display: flex;
      align-items: center;
      justify-content: center;
      font-size: 12px;
      font-weight: 700;
      text-align: center;
      padding: 4px;
      color: #111827;
      background: #475569;
    }

    .cube-cell.empty {
      background: transparent;
      border-style: dashed;
      color: transparent;
    }

    .hint {
      color: var(--muted);
      font-size: 13px;
      line-height: 1.6;
      margin: 0;
    }

    .result-box {
      font-family: Consolas, "Courier New", monospace;
      word-break: break-all;
    }

    .param-grid {
      display: grid;
      grid-template-columns: auto 1fr;
      gap: 8px 12px;
      align-items: center;
      margin-top: 10px;
    }

    .param-grid label {
      color: var(--muted);
    }

    input[type="range"] {
      width: 100%;
    }

    @media (max-width: 960px) {
      .page { grid-template-columns: 1fr; }
    }

    @media (max-width: 600px) {
      .cube-grid { grid-template-columns: repeat(12, minmax(24px, 1fr)); }
      .cube-cell { min-height: 38px; font-size: 10px; }
      .current-grid { grid-template-columns: repeat(3, minmax(72px, 1fr)); }
    }
  </style>
</head>
<body>
  <div class="page">
    <!-- 左栏：预览与标定 -->
    <section class="panel">
      <div class="panel-header">
        <div class="panel-title">视觉标定与采集</div>
        <div class="badge-row">
          <div class="badge" id="connState">WS: 未连接</div>
          <div class="badge" id="wifiInfo">WiFi: --</div>
          <div class="badge" id="captureInfo">已采集: 0 / 3</div>
          <div class="badge" id="timingInfo">识别耗时: --</div>
        </div>
      </div>
      <div class="panel-body">
        <div class="preview-wrap" id="previewWrap">
          <img id="preview" alt="camera preview">
          <canvas id="gridCanvas" class="overlay-canvas"></canvas>
          <div class="overlay" id="overlay"></div>
        </div>

        <div style="height: 14px;"></div>

        <div class="btn-row">
          <button class="primary" id="btnSave">保存坐标</button>
          <button id="btnDetect">识别当前18块</button>
          <button class="primary" id="btnStartRestore">开始还原</button>
          <button class="warn" id="btnCalibrate">RGB565校准</button>
          <button class="success" data-group="UR">采集 UR</button>
          <button class="success" data-group="FD">采集 FD</button>
          <button class="success" data-group="LB">采集 LB</button>
          <button class="warn" id="btnReload">刷新状态</button>
          <button class="danger" id="btnReset">清空54块</button>
        </div>

        <div style="height: 14px;"></div>

        <h3 class="sub-title">标定点坐标</h3>
        <div class="coord-list" id="coordList"></div>

        <div style="height: 14px;"></div>

        <h3 class="sub-title">状态日志</h3>
        <div class="status" id="statusBox">等待连接设备...</div>
      </div>
    </section>

    <!-- 右栏：识别结果与参数 -->
    <section class="panel">
      <div class="panel-header">
        <div class="panel-title">颜色识别结果</div>
        <div class="badge-row">
          <div class="badge" id="frameInfo">Frame: --</div>
          <div class="badge" id="groupInfo">当前组: --</div>
        </div>
      </div>
      <div class="panel-body">
        <h3 class="sub-title">当前18块 (字母+色相)</h3>
        <div class="current-grid" id="currentGrid"></div>

        <div style="height: 18px;"></div>

        <h3 class="sub-title">54块展开图 (9 x 12)</h3>
        <p class="hint">U白 R红 F绿 D黄 L橙 B蓝。分三次采集 UR/FD/LB。</p>
        <div class="cube-grid" id="cubeGrid"></div>

        <div style="height: 18px;"></div>

        <h3 class="sub-title">最终结果字符串</h3>
        <div class="status result-box" id="finalResultBox">等待完成三组采集...</div>
        <p class="hint">按中心块颜色映射为 URFDLB 面字母，例如：DUUBULDBFRBFRRULLLBRDFFFBLURDBFDFDRFRULBLUFDURRBLBDUDL</p>

        <div style="height: 18px;"></div>

        <h3 class="sub-title">摄像头参数</h3>
        <div class="param-grid">
          <label>亮度 <span id="brightVal">0</span></label>
          <input type="range" id="brightness" min="-2" max="2" value="0" step="1">

          <label>对比度 <span id="contrastVal">0</span></label>
          <input type="range" id="contrast" min="-2" max="2" value="0" step="1">

          <label>饱和度 <span id="saturationVal">1</span></label>
          <input type="range" id="saturation" min="-2" max="2" value="1" step="1">

          <label>曝光值 <span id="exposureVal">300</span></label>
          <input type="range" id="exposure" min="0" max="1200" value="300" step="10">

          <label>增益 <span id="gainVal">0</span></label>
          <input type="range" id="gain" min="0" max="30" value="0">

          <label>自动白平衡</label>
          <input type="checkbox" id="awb">

          <label>自动曝光</label>
          <input type="checkbox" id="aec">
        </div>
        <button id="applyParams" class="primary" style="margin-top: 12px; width: 100%;">应用参数</button>
      </div>
    </section>
  </div>

  <script>
    const overlay = document.getElementById('overlay');
    const gridCanvas = document.getElementById('gridCanvas');
    const ctx = gridCanvas.getContext('2d');
    const coordList = document.getElementById('coordList');
    const statusBox = document.getElementById('statusBox');
    const currentGrid = document.getElementById('currentGrid');
    const cubeGrid = document.getElementById('cubeGrid');
    const finalResultBox = document.getElementById('finalResultBox');
    const connState = document.getElementById('connState');
    const wifiInfo = document.getElementById('wifiInfo');
    const captureInfo = document.getElementById('captureInfo');
    const timingInfo = document.getElementById('timingInfo');
    const frameInfo = document.getElementById('frameInfo');
    const groupInfo = document.getElementById('groupInfo');
    const preview = document.getElementById('preview');

    const COLOR_STYLE = {
      '?': { bg: '#475569', fg: '#e5e7eb' },
      W: { bg: '#f8fafc', fg: '#0f172a' },
      R: { bg: '#ef4444', fg: '#ffffff' },
      G: { bg: '#22c55e', fg: '#052e16' },
      Y: { bg: '#facc15', fg: '#422006' },
      O: { bg: '#fb923c', fg: '#431407' },
      B: { bg: '#3b82f6', fg: '#eff6ff' }
    };

    const NET_MAP = new Array(108).fill(-1);
    // 功能: fillFace。
    function fillFace(startRow, startCol, baseIndex) {
      for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 3; c++) {
          NET_MAP[(startRow + r) * 12 + startCol + c] = baseIndex + r * 3 + c;
        }
      }
    }
    fillFace(0, 3, 0);
    fillFace(3, 6, 9);
    fillFace(3, 3, 18);
    fillFace(6, 3, 27);
    fillFace(3, 0, 36);
    fillFace(3, 9, 45);

    let ws = null;
    let frameWidth = 320, frameHeight = 240;
    let points = [
      { x: 52, y: 184 }, { x: 143, y: 174 }, { x: 245, y: 164 },
      { x: 68, y: 82 },  { x: 155, y: 72 },  { x: 260, y: 62 }
    ];
    let cubeColors = '?'.repeat(54);
    let finalResult = '?'.repeat(54);
    let currentItems = [];
    let quadData = [];
    let lastFrameUrl = null;

    function setStatus(text) { statusBox.textContent = text; }
    function styleFor(l) { return COLOR_STYLE[l] || COLOR_STYLE['?']; }

    // 功能: updateBadges。
    function updateBadges(meta) {
      // 徽章区仅显示连接、采集进度与识别耗时。
      if (meta.apName || meta.wifiName || meta.ip) {
        wifiInfo.textContent = `WiFi: ${meta.wifiName||meta.apName||'--'}  IP: ${meta.ip||'--'}`;
      }
      if (typeof meta.captureMask === 'number') {
        const cnt = ((meta.captureMask>>0)&1) + ((meta.captureMask>>1)&1) + ((meta.captureMask>>2)&1);
        captureInfo.textContent = `已采集: ${cnt} / 3`;
      }
      if (typeof meta.detectElapsedMs === 'number' && meta.detectElapsedMs > 0) {
        timingInfo.textContent = `识别耗时: ${meta.detectElapsedMs} ms`;
      } else if (meta.detectTimingActive) {
        timingInfo.textContent = '识别耗时: 计时中...';
      } else {
        timingInfo.textContent = '识别耗时: --';
      }
      frameInfo.textContent = `Frame: ${frameWidth} x ${frameHeight}`;
      if (meta.lastGroup) groupInfo.textContent = `当前组: ${meta.lastGroup}`;
    }

    // 功能: drawGrid。
    function drawGrid() {
      const rect = preview.getBoundingClientRect();
      gridCanvas.width = rect.width;
      gridCanvas.height = rect.height;
      ctx.clearRect(0, 0, rect.width, rect.height);
      if (!quadData.length) return;

      const scaleX = rect.width / frameWidth;
      const scaleY = rect.height / frameHeight;
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 1.5;
      quadData.forEach(quad => {
        ctx.beginPath();
        ctx.moveTo(quad[0]*scaleX, quad[1]*scaleY);
        for (let i=1; i<4; i++) ctx.lineTo(quad[i*2]*scaleX, quad[i*2+1]*scaleY);
        ctx.closePath();
        ctx.stroke();
      });
    }

    // 功能: renderMarkers。
    function renderMarkers() {
      overlay.innerHTML = '';
      points.forEach((pt, idx) => {
        const m = document.createElement('div');
        m.className = 'marker';
        m.textContent = idx;
        m.dataset.index = idx;
        m.style.left = (pt.x / frameWidth * 100) + '%';
        m.style.top = (pt.y / frameHeight * 100) + '%';
        enableDrag(m, idx);
        overlay.appendChild(m);
      });
      renderCoordList();
    }

    // 功能: enableDrag。
    function enableDrag(m, idx) {
      const onMove = (e) => {
        const rect = overlay.getBoundingClientRect();
        const x = Math.max(0, Math.min(rect.width, e.clientX - rect.left));
        const y = Math.max(0, Math.min(rect.height, e.clientY - rect.top));
        points[idx] = {
          x: Math.round(x / rect.width * frameWidth),
          y: Math.round(y / rect.height * frameHeight)
        };
        renderMarkers();
      };
      const onUp = () => {
        m.classList.remove('dragging');
        window.removeEventListener('pointermove', onMove);
        window.removeEventListener('pointerup', onUp);
      };
      m.addEventListener('pointerdown', (e) => {
        m.classList.add('dragging');
        m.setPointerCapture(e.pointerId);
        onMove(e);
        window.addEventListener('pointermove', onMove);
        window.addEventListener('pointerup', onUp);
      });
    }

    // 功能: renderCoordList。
    function renderCoordList() {
      coordList.innerHTML = points.map((p,i) => `<div class="coord-item">P${i}: (${p.x}, ${p.y})</div>`).join('');
    }

    // 功能: renderCurrent。
    function renderCurrent(items) {
      currentGrid.innerHTML = '';
      if (!items.length) {
        for (let i=0; i<18; i++) {
          const e = document.createElement('div');
          e.className = 'current-cell';
          e.textContent = `${i}: ?`;
          e.style.background = '#64748b';
          e.style.color = '#e5e7eb';
          currentGrid.appendChild(e);
        }
        return;
      }
      items.forEach(it => {
        const cell = document.createElement('div');
        const style = styleFor(it.c);
        cell.className = 'current-cell';
        cell.style.background = style.bg;
        cell.style.color = style.fg;
        cell.textContent = `${it.c}(${it.h})`;
        cell.title = `slot=${it.slot}, H=${it.h}, S=${it.s}, V=${it.v}, 置信=${it.p}%`;
        currentGrid.appendChild(cell);
      });
    }

    // 功能: renderCube。
    function renderCube() {
      cubeGrid.innerHTML = '';
      for (let i=0; i<NET_MAP.length; i++) {
        const idx = NET_MAP[i];
        const cell = document.createElement('div');
        if (idx < 0) {
          cell.className = 'cube-cell empty';
          cell.textContent = '.';
        } else {
          const l = cubeColors[idx] || '?';
          const s = styleFor(l);
          cell.className = 'cube-cell';
          cell.style.background = s.bg;
          cell.style.color = s.fg;
          cell.textContent = `${idx}:${l}`;
        }
        cubeGrid.appendChild(cell);
      }
    }

    // 功能: renderFinalResult。
    function renderFinalResult() {
      if (!finalResult || /^\?+$/.test(finalResult)) {
        finalResultBox.textContent = '等待完成三组采集...';
        return;
      }
      finalResultBox.textContent = finalResult;
    }

    // 功能: send。
    function send(txt) {
      if (!ws || ws.readyState !== WebSocket.OPEN) {
        setStatus('WebSocket 未连接');
        return;
      }
      ws.send(txt);
    }

    // 功能: handleTextMessage。
    function handleTextMessage(data) {
      let msg;
      try { msg = JSON.parse(data); } catch(e) { setStatus('非JSON: '+data); return; }

      if (msg.points) { points = msg.points.map(p=>({x:p.x,y:p.y})); renderMarkers(); }
      if (msg.frameWidth) frameWidth = msg.frameWidth;
      if (msg.frameHeight) frameHeight = msg.frameHeight;
      if (msg.cubeColors) cubeColors = msg.cubeColors.slice(0,54);
      if (msg.finalResult) finalResult = msg.finalResult.slice(0,54);
      if (msg.items) currentItems = msg.items;
      if (msg.quads) { quadData = msg.quads; drawGrid(); }
      if (msg.cameraParams) updateCameraParamsUI(msg.cameraParams);

      updateBadges(msg);
      renderCurrent(currentItems);
      renderCube();
      renderFinalResult();
      if (msg.message) setStatus(msg.message);
    }

    // 功能: updateCameraParamsUI。
    function updateCameraParamsUI(p) {
      if (!p) return;
      document.getElementById('brightness').value = p.brightness;
      document.getElementById('brightVal').textContent = p.brightness;
      document.getElementById('contrast').value = p.contrast;
      document.getElementById('contrastVal').textContent = p.contrast;
      document.getElementById('saturation').value = p.saturation;
      document.getElementById('saturationVal').textContent = p.saturation;
      document.getElementById('exposure').value = p.exposure;
      document.getElementById('exposureVal').textContent = p.exposure;
      document.getElementById('gain').value = p.gain;
      document.getElementById('gainVal').textContent = p.gain;
      document.getElementById('awb').checked = p.awb;
      document.getElementById('aec').checked = p.aec;
    }

    // 功能: connect。
    function connect() {
      ws = new WebSocket(`ws://${location.hostname}:81/`);
      ws.binaryType = 'blob';
      ws.onopen = () => {
        connState.textContent = 'WS: 已连接';
        connState.style.color = '#22c55e';
        send('hello');
        send('load');
      };
      ws.onclose = () => { connState.textContent = 'WS: 断开'; connState.style.color = '#ef4444'; setTimeout(connect, 1500); };
      ws.onerror = () => setStatus('WebSocket 异常');
      ws.onmessage = (e) => {
        if (typeof e.data === 'string') return handleTextMessage(e.data);
        if (lastFrameUrl) URL.revokeObjectURL(lastFrameUrl);
        lastFrameUrl = URL.createObjectURL(e.data);
        preview.src = lastFrameUrl;
      };
    }

    // 事件绑定
    document.getElementById('btnSave').onclick = () => {
      send('save_points:' + points.map(p=>`${p.x},${p.y}`).join(';'));
    };
    document.getElementById('btnDetect').onclick = () => { send('detect'); setStatus('识别中...'); };
    document.getElementById('btnStartRestore').onclick = () => {
      send('start_restore');
      setStatus('开始还原流程执行中...');
    };
    document.getElementById('btnCalibrate').onclick = () => {
      send('calibrate_rgb565');
      setStatus('正在执行 RGB565 校准，请查看串口与页面返回...');
    };
    document.getElementById('btnReload').onclick = () => send('load');
    document.getElementById('btnReset').onclick = () => { send('reset_cube'); setStatus('已清空'); };
    document.querySelectorAll('[data-group]').forEach(b => {
      b.onclick = () => { send(`capture:${b.dataset.group}`); setStatus(`采集 ${b.dataset.group} ...`); };
    });

    // 参数滑块实时显示值
    ['brightness','contrast','saturation','exposure','gain'].forEach(id => {
      const el = document.getElementById(id);
      el.addEventListener('input', () => document.getElementById(id+'Val').textContent = el.value);
    });
    document.getElementById('applyParams').onclick = () => {
      const p = [];
      p.push(`brightness=${brightness.value}`);
      p.push(`contrast=${contrast.value}`);
      p.push(`saturation=${saturation.value}`);
      p.push(`exposure=${exposure.value}`);
      p.push(`gain=${gain.value}`);
      p.push(`awb=${awb.checked?1:0}`);
      p.push(`aec=${aec.checked?1:0}`);
      send('set_camera:' + p.join(','));
      setStatus('正在应用参数...');
    };

    renderMarkers();
    renderCurrent([]);
    renderCube();
    renderFinalResult();
    connect();
    window.addEventListener('resize', drawGrid);
    preview.addEventListener('load', drawGrid);
  </script>
</body>
</html>
)rawliteral";

#endif
