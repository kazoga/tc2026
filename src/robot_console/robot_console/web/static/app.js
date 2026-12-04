// robot_console HTML遠隔観測UI（閲覧専用）。
//
// /snapshot.json をポーリングして状態サマリ・GPS・センサ一覧・鮮度一覧・地図
// マーカーを更新し、/images/{panel_id} を別周期でポーリングして画像を更新する。
// 本ページは観測専用であり、書き込み系のfetch（POST/PUT/DELETE）は行わない。
// ページタイトル脇には常にsnapshot取得の最終更新時刻と経過秒数を端的に表示し、
// 古い値を現在値と誤認させないようにする（詳細メッセージや色分けによる強調はしない）。
// 地図はLeaflet + OpenStreetMapタイルを使うため、閲覧時にインターネット接続が
// 必要（robot_console_gui_screen_function_design.md 7.3節）。waypoint列は
// snapshot.route.waypoints（緯度経度を持つもののみ）から描画し、
// snapshot.route.current_index を境に走行済み/未走行を色分けする。

const SNAPSHOT_POLL_MS = 1000;
const IMAGE_POLL_MS = 1500;

// 鮮度表示の再評価周期。fetchが長時間ハングしても表示が更新されるよう、
// ポーリングの成否とは独立したタイマーで判定する。
const FRESHNESS_INDICATOR_CHECK_MS = 500;
// 1回のsnapshot取得に許す最大時間。上限が無いと、経路の切断（VPNのNATタイムアウト等）で
// fetchが解決も棄却もしないまま滞留し、次回ポーリングが再スケジュールされずに
// 画面が無言で固まる。
const SNAPSHOT_FETCH_TIMEOUT_MS = 5000;

const DEFAULT_LATITUDE = 36.083;
const DEFAULT_LONGITUDE = 140.113;
const DEFAULT_ZOOM = 18;

const FRESHNESS_COLORS = {
  OK: '#2e7d32',
  STALE: '#f9a825',
  LOST: '#c62828',
  UNKNOWN: '#757575',
};

let lastSnapshotSuccessAt = null;
let snapshotFailureCount = 0;
let lastSnapshotErrorText = '';

let knownPanelIds = [];
let leafletMap = null;
let currentPositionMarker = null;
let targetPositionMarker = null;
let hasCenteredMap = false;
let hasFitRouteBounds = false;
let routeWaypointMarkers = [];
let routeTraveledPolyline = null;
let routeUntraveledPolyline = null;
let knownRouteWaypointCount = -1;
let knownRouteGeometry = null;
let routeBounds = [];

const ROUTE_TRAVELED_COLOR = '#757575';
const ROUTE_UNTRAVELED_COLOR = '#66bb6a';

// EventBanner.severity の表示色（ui_qt/widgets/color_rules.py と同じ配色）。
const SEVERITY_COLORS = {
  error: '#c62828',
  warn: '#f9a825',
  notice: '#1565c0',
  info: '#2e7d32',
};

function severityColor(severity) {
  return SEVERITY_COLORS[severity] || FRESHNESS_COLORS.UNKNOWN;
}

function freshnessColor(level) {
  return FRESHNESS_COLORS[level] || FRESHNESS_COLORS.UNKNOWN;
}

// GPS未測位時などサーバ側の値がnullになり得るため、そのままtoFixed()を呼ばない。
// null相手にTypeErrorを投げると描画全体が中断し、画面が無言で固まる。
function formatNumber(value, digits, unit) {
  if (typeof value !== 'number' || !Number.isFinite(value)) {
    return '-';
  }
  return `${value.toFixed(digits)}${unit}`;
}

function initMap() {
  leafletMap = L.map('leaflet-map').setView([DEFAULT_LATITUDE, DEFAULT_LONGITUDE], DEFAULT_ZOOM);
  L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
    maxNativeZoom: 19,
    maxZoom: 22,
    attribution: '&copy; OpenStreetMap contributors',
  }).addTo(leafletMap);

  // グリッドレイアウト内では初期化時にコンテナの実寸がまだ確定していないことが
  // あり、その場合Leafletがタイルを1枚も要求しない。少し遅らせてサイズを
  // 再計算させることで確実にタイルを読み込ませる。
  setTimeout(() => leafletMap.invalidateSize(), 0);
  window.addEventListener('resize', () => leafletMap.invalidateSize());
}

function updateMapMarkers(snapshot) {
  if (leafletMap === null) {
    return;
  }

  const current = snapshot.localization;
  if (current.latitude !== null && current.longitude !== null) {
    const latlng = [current.latitude, current.longitude];
    if (currentPositionMarker === null) {
      currentPositionMarker = L.circleMarker(latlng, {
        radius: 5,
        color: '#4fc3f7',
        fillColor: '#4fc3f7',
        fillOpacity: 0.9,
      })
        .bindTooltip('現在位置')
        .addTo(leafletMap);
    } else {
      currentPositionMarker.setLatLng(latlng);
    }
    if (!hasCenteredMap && !hasFitRouteBounds) {
      leafletMap.setView(latlng, DEFAULT_ZOOM);
      hasCenteredMap = true;
    }
  }

  const target = snapshot.target;
  if (target.latitude !== null && target.longitude !== null) {
    const latlng = [target.latitude, target.longitude];
    if (targetPositionMarker === null) {
      targetPositionMarker = L.circleMarker(latlng, {
        radius: 4,
        color: '#f9a825',
        fillColor: '#f9a825',
        fillOpacity: 0.9,
      })
        .bindTooltip('目標waypoint')
        .addTo(leafletMap);
    } else {
      targetPositionMarker.setLatLng(latlng);
    }
  }
}

function fitRouteBounds() {
  if (leafletMap !== null && routeBounds.length > 0) {
    leafletMap.fitBounds(routeBounds, { padding: [24, 24], maxZoom: DEFAULT_ZOOM });
    hasFitRouteBounds = true;
  }
}

function updateRouteOverlay(snapshot) {
  if (leafletMap === null) {
    return;
  }

  const route = snapshot.route || {};
  // 走行済み点数はCore側が決める（完走時は current_index が最終waypointのindexで
  // 止まるため、indexだけで色分けすると最後の1点が未走行のまま残る）。
  const traveledCount =
    typeof route.traveled_waypoint_count === 'number'
      ? route.traveled_waypoint_count
      : route.current_index || 0;
  const validWaypoints = (route.waypoints || []).filter(
    (waypoint) => waypoint.latitude !== null && waypoint.longitude !== null,
  );

  const routeStatus = document.getElementById('route-map-status');
  if (routeStatus) {
    const total = (route.waypoints || []).length;
    routeStatus.textContent = total
      ? `配信ルート：${validWaypoints.length}/${total}点（緯度経度あり）`
      : 'ルート未受信：起動後の配信を待っています';
  }

  // waypoint数が変わった場合のみマーカーを作り直す。緯度経度・走行状態の
  // 更新は既存マーカーのsetLatLng/setStyleで行い、DOM再生成を避ける。
  if (validWaypoints.length !== knownRouteWaypointCount) {
    for (const marker of routeWaypointMarkers) {
      leafletMap.removeLayer(marker);
    }
    routeWaypointMarkers = validWaypoints.map((waypoint) =>
      L.circleMarker([waypoint.latitude, waypoint.longitude], {
        radius: 3,
        weight: 1,
        fillOpacity: 0.9,
      }).addTo(leafletMap),
    );
    knownRouteWaypointCount = validWaypoints.length;
  }

  routeBounds = validWaypoints.map((waypoint) => [waypoint.latitude, waypoint.longitude]);
  const geometry = JSON.stringify(routeBounds);
  if (geometry !== knownRouteGeometry) {
    knownRouteGeometry = geometry;
    fitRouteBounds();
  }

  for (let i = 0; i < validWaypoints.length; i += 1) {
    const waypoint = validWaypoints[i];
    const traveled = waypoint.index < traveledCount;
    const color = traveled ? ROUTE_TRAVELED_COLOR : ROUTE_UNTRAVELED_COLOR;
    routeWaypointMarkers[i].setLatLng([waypoint.latitude, waypoint.longitude]);
    routeWaypointMarkers[i].setStyle({ color, fillColor: color });
  }

  if (routeTraveledPolyline === null) {
    routeTraveledPolyline = L.polyline([], {
      color: ROUTE_TRAVELED_COLOR,
      weight: 3,
    }).addTo(leafletMap);
    routeUntraveledPolyline = L.polyline([], {
      color: ROUTE_UNTRAVELED_COLOR,
      weight: 3,
    }).addTo(leafletMap);
  }

  // 走行済み線と未走行線は現在追従中のwaypointで接続する（両方に含める）。
  // 完走時は traveledCount が総数になり、未走行線は空になる。
  const traveledLatLngs = validWaypoints
    .filter((waypoint) => waypoint.index <= traveledCount)
    .map((waypoint) => [waypoint.latitude, waypoint.longitude]);
  const untraveledLatLngs = validWaypoints
    .filter((waypoint) => waypoint.index >= traveledCount)
    .map((waypoint) => [waypoint.latitude, waypoint.longitude]);
  routeTraveledPolyline.setLatLngs(traveledLatLngs);
  routeUntraveledPolyline.setLatLngs(untraveledLatLngs);
}

function appendField(dl, label, value) {
  const dt = document.createElement('dt');
  dt.textContent = label;
  const dd = document.createElement('dd');
  dd.textContent = value;
  dl.appendChild(dt);
  dl.appendChild(dd);
}

// 判定チップを常設する認識種別。未受信でも枠を残し、認識ノードが未起動なのか
// 異常なのかを画面から区別できるようにする（PyQt5側のlocalization_sensor_tab.py
// と同じ扱い）。
const PERCEPTION_SOURCES = [
  ['traffic_signal', '信号'],
  ['road_blockage', '経路封鎖'],
];

// 判定チップを内包するカメラパネル（ConsoleCoreのCAMERA_PANEL_IDと同じ値）。
const CAMERA_PANEL_ID = 'front_camera';

function renderPerception(decisions) {
  // 検出枠はConsoleCoreがカメラ画像へ重畳済みのため、ここには判定結果だけを出す。
  // 表示位置はカメラカード内（`renderSensorGrid` が移動する）。
  const fields = document.getElementById('perception-fields');
  fields.innerHTML = '';
  const bySource = new Map((decisions || []).map((view) => [view.source, view]));

  for (const [source, defaultTitle] of PERCEPTION_SOURCES) {
    const view = bySource.get(source);
    if (!view) {
      appendField(fields, defaultTitle, '未受信');
      fields.lastElementChild.style.color = freshnessColor('UNKNOWN');
      continue;
    }

    let text = view.decision_text || '-';
    if (view.status_note) {
      text = `${text}（${view.status_note}）`;
    }
    if (view.detection_count) {
      text = `${text} / 検出${view.detection_count}`;
    }
    appendField(fields, view.title || defaultTitle, text);
    fields.lastElementChild.style.color = freshnessColor(view.freshness);
  }
}

function renderGnssDropout(state, connectionLost = false) {
  const alert = document.getElementById('gnss-dropout-alert');
  if (!alert) return;
  const stale = connectionLost || ['STALE', 'LOST'].includes(state?.freshness);
  alert.hidden = !stale && !state?.active;
  alert.textContent = stale ? 'GNSS途絶模擬：状態未確認（通知が途絶えています）' :
    'GNSS途絶模擬中 — R1を離すと解除 / 融合へのGNSS入力を遮断';
  alert.style.cssText = 'padding:12px;font-size:18px;font-weight:bold;border-radius:6px;' +
    (stale ? 'background:#fff3cd;color:#664d03;' : 'background:#b91c1c;color:white;');
}

function renderSummary(snapshot) {
  renderGptTestMode(snapshot.gpt_test_mode);
  renderDrivingStatus(snapshot.driving_status);
  const fields = document.getElementById('summary-fields');
  fields.innerHTML = '';
  appendField(fields, '運行フェーズ', snapshot.operation.phase);
  appendField(
    fields,
    '業務モード',
    `${snapshot.operation.environment} / ${snapshot.operation.drive_mode}`,
  );
  const routeProgress = snapshot.operation.route_progress;
  appendField(
    fields,
    '進捗',
    typeof routeProgress === 'number' ? formatNumber(routeProgress * 100, 1, '%') : '-',
  );
  appendField(
    fields,
    'WP',
    `${snapshot.operation.current_waypoint || '-'} -> ${snapshot.operation.next_waypoint || '-'}`,
  );
  appendField(fields, 'manual_start', String(snapshot.operation.manual_start));
  if (snapshot.operation.pause_reason) {
    appendField(fields, '停止理由', snapshot.operation.pause_reason);
  }
  appendField(fields, 'route_follower', snapshot.follower.state);
  const drive = snapshot.drive;
  appendField(fields, 'drive mode', `${drive.mode} / ${drive.output_source || '-'}`);
  appendField(
    fields,
    'cmd_vel',
    `${formatNumber(drive.cmd_vel_linear_mps, 2, ' m/s')} / ` +
      `${formatNumber(drive.cmd_vel_angular_dps, 1, ' deg/s')} (${drive.cmd_vel_freshness})`,
  );
  appendField(fields, 'localization source', snapshot.localization.source);
}

let lastGptTestMode = null;
function renderGptTestMode(mode, lost = false) {
  const banner = document.getElementById('gpt-test-alert');
  if (!banner) return;
  if (mode) lastGptTestMode = mode;
  const value = lastGptTestMode;
  const unknown = lost || !value?.known;
  banner.textContent = unknown ? (value?.active ?
    'GPTテストモード：最終確認は有効／現在は未確認' : '走行モード未確認') :
    `${value.title}　${value.detail}`;
  banner.dataset.tone = value?.active ? 'danger' : unknown ? 'warning' : value.tone;
}

function renderDrivingStatus(status, lost = false) {
  if (lost) renderGptTestMode(null, true);
  const card = document.getElementById('driving-status');
  if (!card) return;
  const value = lost ? {headline: '走行情報が途絶えています', recognition: '障害物の認識：現在の状態は未確認',
    timing: '', detail: '新しい走行状態の受信を待っています。', tone: 'danger'} : status;
  if (!value) return;
  card.dataset.tone = value.tone;
  for (const key of ['headline', 'recognition', 'timing', 'detail']) {
    const label = document.getElementById(`driving-${key}`);
    label.textContent = value[key] || '';
    label.hidden = !value[key];
  }
}

function renderEvents(events) {
  const list = document.getElementById('event-list');
  list.innerHTML = '';
  if (!events || events.length === 0) {
    const li = document.createElement('li');
    li.className = 'event-empty';
    li.textContent = 'イベントなし';
    list.appendChild(li);
    return;
  }
  // 並び順はサーバ側で優先度順に整列済みのため、ここでは変更しない。
  for (const event of events) {
    const li = document.createElement('li');
    const message = document.createElement('span');
    message.textContent = event.message;
    message.style.color = severityColor(event.severity);
    li.appendChild(message);
    if (event.source) {
      const source = document.createElement('span');
      source.className = 'event-source';
      source.textContent = event.source;
      li.appendChild(source);
    }
    list.appendChild(li);
  }
}

function renderGpsSummary(snapshot) {
  const fields = document.getElementById('gps-fields');
  const baseRows = snapshot.gnss_details?.base || [];
  const receiverRows = snapshot.gnss_details?.receiver || [];
  const base = new Map(baseRows);
  const receiver = new Map(receiverRows);
  const fresh = snapshot.gps.status_freshness === 'OK';
  fields.innerHTML = '';
  appendField(fields, '測位', fresh
    ? (receiver.get('測位状態') || snapshot.gps.rtk_state)
    : (receiver.get('GNSS情報の更新') || '未受信'));
  appendField(fields, '衛星数', fresh ? (receiver.get('受信衛星数') || '—') : '—');
  appendField(fields, '基地局', base.get('状態') || '未受信');

  // details要素自体を再作成せず、定期更新後もユーザーの開閉状態を保つ。
  for (const [id, rows] of [
    ['gnss-base-fields', baseRows],
    ['gnss-receiver-fields', receiverRows],
  ]) {
    const detailFields = document.getElementById(id);
    detailFields.innerHTML = '';
    for (const [key, value] of rows) {
      appendField(detailFields, key, value);
    }
  }
  appendField(document.getElementById('gnss-receiver-fields'),
    '自己位置の更新', snapshot.localization.freshness);
}

function renderSensorGrid(allPanels) {
  // route_mapは専用のLeaflet地図で表示するため、センサ・画像パネルの
  // グリッドには含めない（PyQt5側のlocalization_sensor_tab.pyと同様の扱い）。
  const panels = allPanels
    .filter((panel) => panel.panel_id !== 'route_map')
    // 判定チップを伴うカメラを先頭（最上段）に固定する。配信順に任せると、
    // どちらのtopicが先に届いたかで上下が入れ替わる。
    .sort((a, b) => (a.panel_id === CAMERA_PANEL_ID ? -1 : 0)
      - (b.panel_id === CAMERA_PANEL_ID ? -1 : 0));
  const grid = document.getElementById('sensor-grid');
  const panelIds = panels.map((panel) => panel.panel_id);
  const sameOrder =
    panelIds.length === knownPanelIds.length &&
    panelIds.every((id, index) => id === knownPanelIds[index]);

  if (!sameOrder) {
    // 判定チップはカメラカードの子要素にしているため、グリッドを作り直す前に
    // セクション直下へ退避する。退避しないとカードと一緒に破棄される。
    const perceptionFields = document.getElementById('perception-fields');
    document.getElementById('sensors').appendChild(perceptionFields);

    grid.innerHTML = '';
    for (const panel of panels) {
      const card = document.createElement('figure');
      card.className = 'sensor-card';

      // パネル名とtopic・鮮度は同じ見出し行へ左右振り分けで置く（PyQt5側の
      // ImagePanelと同じ扱い）。2行に分けるとその分だけ画像領域が狭くなる。
      const header = document.createElement('figcaption');
      header.className = 'sensor-card-header';
      const title = document.createElement('span');
      title.className = 'sensor-card-title';
      title.textContent = panel.title;
      const status = document.createElement('span');
      status.id = `panel-caption-${panel.panel_id}`;
      status.className = 'sensor-card-status';
      header.appendChild(title);
      header.appendChild(status);

      const img = document.createElement('img');
      img.id = `panel-image-${panel.panel_id}`;
      img.alt = panel.title;

      card.appendChild(header);
      card.appendChild(img);
      if (panel.panel_id === CAMERA_PANEL_ID) {
        card.appendChild(perceptionFields);
      }
      grid.appendChild(card);
    }
    knownPanelIds = panelIds;
  }

  for (const panel of panels) {
    const status = document.getElementById(`panel-caption-${panel.panel_id}`);
    if (status === null) {
      continue;
    }
    status.textContent = `${panel.topic || '-'} / ${panel.freshness}`;
    status.style.color = freshnessColor(panel.freshness);
  }
}

function renderHealthTable(profiles) {
  const tbody = document.querySelector('#health-table tbody');
  tbody.innerHTML = '';
  for (const item of profiles) {
    const row = document.createElement('tr');

    const profileCell = document.createElement('td');
    profileCell.textContent = item.profile_id;
    const categoryCell = document.createElement('td');
    categoryCell.textContent = item.category;
    const statusCell = document.createElement('td');
    statusCell.textContent = item.status;
    const healthCell = document.createElement('td');
    healthCell.textContent = item.health;
    healthCell.style.color = freshnessColor(item.health);

    row.appendChild(profileCell);
    row.appendChild(categoryCell);
    row.appendChild(statusCell);
    row.appendChild(healthCell);
    tbody.appendChild(row);
  }
}

function renderMapCaption(snapshot) {
  const caption = document.getElementById('map-caption');
  const source = snapshot.localization.source;
  const freshness = snapshot.localization.freshness;
  caption.textContent = `source: ${source} / freshness: ${freshness}`;
  caption.style.color = freshnessColor(freshness);
}

// yyyy/mm/dd HH:MM:SS 形式の日時文字列を返す。画面幅が狭い場合は年月日を省略し、
// HH:MM:SS のみを返す（ヘッダー右端の限られた幅に収めるため）。
function formatTimestamp(date) {
  const pad = (value) => String(value).padStart(2, '0');
  const timePart = `${pad(date.getHours())}:${pad(date.getMinutes())}:${pad(date.getSeconds())}`;
  if (!window.matchMedia('(min-width: 768px)').matches) {
    return timePart;
  }
  const datePart = `${date.getFullYear()}/${pad(date.getMonth() + 1)}/${pad(date.getDate())}`;
  return `${datePart} ${timePart}`;
}

// ページタイトル脇に、最終更新時刻と経過秒数だけを端的に表示する。
// 詳細な文章や色分けによる強調はせず、閲覧者が一目で「いつの値か」を確認できれば十分とする。
function renderFreshnessIndicator() {
  const indicator = document.getElementById('freshness-indicator');
  if (indicator === null) {
    return;
  }

  if (lastSnapshotSuccessAt === null) {
    indicator.textContent = '未受信';
    return;
  }

  const elapsedSec = (Date.now() - lastSnapshotSuccessAt) / 1000;
  if (elapsedSec > 3) renderDrivingStatus(null, true);
  indicator.textContent =
    `${formatTimestamp(new Date(lastSnapshotSuccessAt))} (応答${elapsedSec.toFixed(1)}s)`;
}

async function fetchSnapshot() {
  // fetchはタイムアウトを持たないため、AbortControllerで上限を設ける。
  const controller = new AbortController();
  const timeoutId = setTimeout(() => controller.abort(), SNAPSHOT_FETCH_TIMEOUT_MS);
  try {
    const response = await fetch('/snapshot.json', {
      cache: 'no-store',
      signal: controller.signal,
    });
    if (!response.ok) {
      throw new Error(`HTTP ${response.status}`);
    }
    return await response.json();
  } finally {
    clearTimeout(timeoutId);
  }
}

async function pollSnapshot() {
  try {
    const snapshot = await fetchSnapshot();
    // 描画までを1つの成功単位として扱う。描画途中の例外を握り潰すと、
    // 通信は成功しているのに画面だけが古いまま固まる状態を検知できない。
    renderGnssDropout(snapshot.gnss_dropout);
    renderSummary(snapshot);
    renderEvents(snapshot.events);
    renderGpsSummary(snapshot);
    renderMapCaption(snapshot);
    updateRouteOverlay(snapshot);
    updateMapMarkers(snapshot);
    renderPerception(snapshot.perception_decisions);
    renderSensorGrid(snapshot.sensor_panels);
    renderHealthTable(snapshot.health);
    lastSnapshotSuccessAt = Date.now();
    snapshotFailureCount = 0;
    lastSnapshotErrorText = '';
  } catch (error) {
    renderGnssDropout(null, true);
    renderDrivingStatus(null, true);
    snapshotFailureCount += 1;
    lastSnapshotErrorText = `${error.name}: ${error.message}`;
    console.error('snapshotの取得または描画に失敗しました', error);
  } finally {
    renderFreshnessIndicator();
    setTimeout(pollSnapshot, SNAPSHOT_POLL_MS);
  }
}

function pollFreshnessIndicator() {
  renderFreshnessIndicator();
  setTimeout(pollFreshnessIndicator, FRESHNESS_INDICATOR_CHECK_MS);
}

function pollImages() {
  const cacheBuster = Date.now();
  for (const panelId of knownPanelIds) {
    const img = document.getElementById(`panel-image-${panelId}`);
    if (img !== null) {
      img.src = `/images/${panelId}?t=${cacheBuster}`;
    }
  }
  setTimeout(pollImages, IMAGE_POLL_MS);
}

initMap();
pollSnapshot();
pollFreshnessIndicator();
pollImages();
