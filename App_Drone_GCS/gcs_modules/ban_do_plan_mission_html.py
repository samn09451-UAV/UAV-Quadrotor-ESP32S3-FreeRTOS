# -*- coding: utf-8 -*-
"""
ban_do_plan_mission_html.py — Bản đồ tương tác Leaflet chuyên dụng cho Tab Plan Mission
Hỗ trợ:
  - Bản đồ vệ tinh Google Maps Satellite Hybrid
  - Icon Drone thời gian thực xoay theo la bàn (kế thừa Tab 1)
  - Marker mốc HOME (chữ H màu đỏ cam rực rỡ, kéo thả được)
  - Marker các điểm Waypoint (đánh số 1, 2, 3... màu xanh neon, kéo thả được)
  - Vòng tròn bán kính chấp nhận (Acceptance Radius)
  - Đường bay dự kiến màu vàng nối liền mạch Home -> 1 -> 2 -> 3...
  - Menu chuột phải (Context Menu) chuẩn ArduPilot (Set Home Here, Takeoff, Waypoint, Land, RTL, Clear)
  - Hiển thị toạ độ chuột thời gian thực (Lat, Lon, Zoom)
"""

import os

ASSETS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")

PLAN_MAP_HTML = """<!DOCTYPE html>
<html>
<head>
    <meta charset="utf-8" />
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <!-- Nạp Leaflet cục bộ (hoạt động 100% offline tại bãi bay không cần CDN Internet) -->
    <link rel="stylesheet" href="leaflet.css" />
    <script src="leaflet.js"></script>
    <style>
        html, body, #map { width: 100%; height: 100%; margin: 0; padding: 0; background: #121418; overflow: hidden; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; }
        
        /* Icon Drone tàng hình công nghệ */
        .plane-marker-icon { background: none; border: none; }
        .plane-icon-inner {
            display: inline-block;
            width: 46px;
            height: 46px;
            transform-origin: 23px 23px;
            transition: transform 0.08s linear;
            filter: drop-shadow(0 0 6px rgba(0, 240, 255, 0.9));
        }

        /* Marker Home đỏ cam */
        .home-marker-icon {
            display: flex;
            align-items: center;
            justify-content: center;
            width: 34px;
            height: 34px;
            background: radial-gradient(circle, #ff4422 40%, #b31d00 100%);
            border: 2px solid #ffffff;
            border-radius: 50%;
            color: #ffffff;
            font-size: 15px;
            font-weight: 900;
            box-shadow: 0 0 10px rgba(255, 68, 34, 0.9), 0 2px 6px rgba(0,0,0,0.8);
            cursor: move;
            transition: transform 0.15s ease;
        }
        .home-marker-icon:hover {
            transform: scale(1.15);
        }

        /* Marker Waypoint tròn xanh neon đánh số */
        .wp-marker-icon {
            display: flex;
            align-items: center;
            justify-content: center;
            width: 28px;
            height: 28px;
            background: radial-gradient(circle, #00f0ff 40%, #0088aa 100%);
            border: 2px solid #ffffff;
            border-radius: 50%;
            color: #0b1016;
            font-size: 13px;
            font-weight: 800;
            box-shadow: 0 0 10px rgba(0, 240, 255, 0.9), 0 2px 5px rgba(0,0,0,0.8);
            cursor: move;
            transition: transform 0.15s ease;
        }
        .wp-marker-icon:hover {
            transform: scale(1.2);
            background: #ffe600;
            color: #000;
            box-shadow: 0 0 12px #ffe600;
        }

        /* Khung hiển thị thông tin toạ độ chuột thời gian thực */
        .coord-overlay {
            position: absolute;
            top: 10px;
            left: 55px;
            z-index: 1000;
            background: rgba(18, 20, 24, 0.88);
            border: 1px solid #00f0ff;
            border-radius: 4px;
            padding: 4px 10px;
            color: #e2e8f0;
            font-size: 11px;
            font-weight: 600;
            box-shadow: 0 2px 8px rgba(0,0,0,0.6);
            pointer-events: none;
            letter-spacing: 0.3px;
        }
        .coord-overlay span {
            color: #00ffcc;
            font-weight: bold;
        }

        /* Context Menu chuột phải */
        .custom-context-menu {
            position: absolute;
            z-index: 2000;
            background: #1a1d24;
            border: 1px solid #00f0ff;
            border-radius: 6px;
            box-shadow: 0 4px 16px rgba(0,0,0,0.8);
            padding: 4px 0;
            min-width: 190px;
            display: none;
        }
        .custom-context-menu .menu-item {
            padding: 7px 14px;
            font-size: 12px;
            font-weight: 600;
            color: #f1f5f9;
            cursor: pointer;
            display: flex;
            align-items: center;
            gap: 8px;
            transition: background 0.12s;
        }
        .custom-context-menu .menu-item:hover {
            background: #252b36;
            color: #00ffcc;
        }
        .custom-context-menu .menu-divider {
            height: 1px;
            background: #2d3340;
            margin: 4px 0;
        }
    </style>
</head>
<body>
    <div id="map"></div>

    <!-- Khung thông tin toạ độ chuột thời gian thực -->
    <div id="coordOverlay" class="coord-overlay">
        GEO: <span id="txtGeo">10.7997418, 106.6543600</span> | Zoom: <span id="txtZoom">19.0</span><span id="offlineBadge" style="display:none; color:#fbbf24; margin-left:8px;">● OFFLINE GRID</span>
    </div>

    <!-- Menu chuột phải trên bản đồ trống (dùng biểu tượng Unicode cục bộ, không phụ thuộc CDN) -->
    <div id="contextMenu" class="custom-context-menu">
        <div class="menu-item" onclick="onContextAction('SET_HOME')"><span>🏠</span> Set Home Here</div>
        <div class="menu-divider"></div>
        <div class="menu-item" onclick="onContextAction('TAKEOFF')"><span>🛫</span> Thêm Cất Cánh (Takeoff)</div>
        <div class="menu-item" onclick="onContextAction('WAYPOINT')"><span>📍</span> Thêm Điểm Bay (Waypoint)</div>
        <div class="menu-item" onclick="onContextAction('LAND')"><span>🛬</span> Thêm Hạ Cánh (Land)</div>
        <div class="menu-item" onclick="onContextAction('RTL')"><span>↩️</span> Thêm Về Xuất Phát (RTL)</div>
        <div class="menu-divider"></div>
        <div class="menu-item" onclick="onContextAction('CLEAR_MISSION')" style="color: #ff6b6b;"><span>🗑️</span> Xóa Hết Nhiệm Vụ</div>
    </div>

    <!-- Menu chuột phải riêng khi nhấp vào Marker Waypoint -->
    <div id="wpContextMenu" class="custom-context-menu">
        <div class="menu-item" id="wpMenuTitle" style="color: #00f0ff; pointer-events: none; border-bottom: 1px solid #2d3340; font-size: 11px;">Điểm Bay</div>
        <div class="menu-item" onclick="onWpDeleteAction()" style="color: #ff6b6b;"><span>🗑️</span> Xóa Điểm Này (Delete WP)</div>
    </div>

    <script>
        var map;
        var droneMarker;
        var homeMarker = null;
        var wpMarkers = [];
        var wpCircles = [];
        var missionPolyline;
        var currentRotAngle = 0;
        var lastDroneLatLng = null;
        var contextClickLatLng = null;
        var selectedWpSeq = null;
        var hasCenteredFirstTime = false;

        // Chuỗi SVG máy bay tàng hình công nghệ
        var stealthDroneSvg = `
        <svg width="46" height="46" viewBox="0 0 100 100" style="overflow: visible;">
            <polygon points="50,33 87,79 76,69 50,85 24,69 13,79" fill="none" stroke="#00f0ff" stroke-width="6" stroke-opacity="0.3" stroke-linejoin="round" />
            <polygon points="50,33 87,79 76,69 50,85 24,69 13,79" fill="#09202c" stroke="#00f0ff" stroke-width="2.5" stroke-linejoin="round" />
            <line x1="50" y1="16" x2="50" y2="33" stroke="#00ffff" stroke-width="2.5" stroke-linecap="round" />
            <polygon points="50,6 55,16 50,13.5 45,16" fill="#00ffff" stroke="#00ffff" stroke-width="1" />
            <polygon points="50,39 53,43 52,47 50,49 48,47 47,43" fill="#00ffff" stroke="#00f0ff" stroke-width="1" />
            <line x1="50" y1="49" x2="50" y2="65" stroke="#00f0ff" stroke-width="1.2" stroke-opacity="0.7" />
            <circle cx="13" cy="79" r="2" fill="#00ffff" />
            <circle cx="87" cy="79" r="2" fill="#00ffff" />
        </svg>
        `;

        function initPlanMap(lat, lon) {
            map = L.map('map', {
                center: [lat, lon],
                zoom: 19,
                zoomControl: true,
                attributionControl: false
            });

            // Lớp nền lưới tọa độ chiến thuật OFFLINE (luôn nằm dưới để vẫn vẽ Waypoint bình thường khi mất mạng)
            var OfflineGridLayer = L.GridLayer.extend({
                createTile: function(coords) {
                    var tile = document.createElement('canvas');
                    var size = this.getTileSize();
                    tile.width = size.x;
                    tile.height = size.y;
                    var ctx = tile.getContext('2d');
                    ctx.fillStyle = '#121822';
                    ctx.fillRect(0, 0, size.x, size.y);
                    ctx.strokeStyle = 'rgba(56, 189, 248, 0.14)';
                    ctx.lineWidth = 1;
                    for (var i = 0; i <= size.x; i += 64) {
                        ctx.beginPath(); ctx.moveTo(i, 0); ctx.lineTo(i, size.y); ctx.stroke();
                        ctx.beginPath(); ctx.moveTo(0, i); ctx.lineTo(size.x, i); ctx.stroke();
                    }
                    ctx.strokeStyle = 'rgba(0, 240, 255, 0.28)';
                    ctx.strokeRect(0, 0, size.x, size.y);
                    ctx.fillStyle = 'rgba(148, 163, 184, 0.35)';
                    ctx.font = '10px Consolas, monospace';
                    ctx.fillText('OFFLINE Z' + coords.z + ' (' + coords.x + ',' + coords.y + ')', 8, 16);
                    return tile;
                }
            });
            new OfflineGridLayer({ zIndex: 1, maxZoom: 22 }).addTo(map);

            // Lớp bản đồ vệ tinh lai Google Maps Satellite Hybrid (khi có mạng tự phủ lên lưới offline)
            var satLayer = L.tileLayer('https://mt1.google.com/vt/lyrs=y&x={x}&y={y}&z={z}', {
                maxZoom: 22,
                zIndex: 2,
                errorTileUrl: 'data:image/gif;base64,R0lGODlhAQABAIAAAAAAAP///yH5BAEAAAAALAAAAAABAAEAAAIBRAA7'
            }).addTo(map);
            satLayer.on('tileerror', function() {
                var b = document.getElementById('offlineBadge');
                if (b) b.style.display = 'inline';
            });
            satLayer.on('tileload', function() {
                var b = document.getElementById('offlineBadge');
                if (b) b.style.display = 'none';
            });

            // Icon Drone
            var customIcon = L.divIcon({
                html: '<div class="plane-icon-inner">' + stealthDroneSvg + '</div>',
                iconSize: [46, 46],
                iconAnchor: [23, 23],
                className: 'plane-marker-icon'
            });
            droneMarker = L.marker([lat, lon], {icon: customIcon, zIndexOffset: 1000}).addTo(map);

            // Đường bay dự kiến màu vàng rực rỡ
            missionPolyline = L.polyline([], {
                color: '#ffe600',
                weight: 3.5,
                opacity: 0.9,
                lineJoin: 'round'
            }).addTo(map);

            // Sự kiện chuột di chuyển -> Cập nhật thông số toạ độ thời gian thực
            map.on('mousemove', function(e) {
                var latStr = e.latlng.lat.toFixed(7);
                var lonStr = e.latlng.lng.toFixed(7);
                document.getElementById('txtGeo').innerText = latStr + ', ' + lonStr;
                document.getElementById('txtZoom').innerText = map.getZoom().toFixed(1);
            });

            // Sự kiện Click trái lên bản đồ -> Thêm Waypoint tại vị trí click
            map.on('click', function(e) {
                closeContextMenu();
                console.log("PYQT_MAP_CLICKED:" + e.latlng.lat.toFixed(7) + "," + e.latlng.lng.toFixed(7));
            });

            // Sự kiện Click phải lên bản đồ -> Mở Context Menu
            map.on('contextmenu', function(e) {
                contextClickLatLng = e.latlng;
                var menu = document.getElementById('contextMenu');
                menu.style.left = e.containerPoint.x + 'px';
                menu.style.top = e.containerPoint.y + 'px';
                menu.style.display = 'block';
            });

            // Đóng context menu khi click chỗ khác
            document.addEventListener('click', function(e) {
                if (!e.target.closest('#contextMenu') && !e.target.closest('#wpContextMenu')) {
                    closeContextMenu();
                }
            });
        }

        function closeContextMenu() {
            var menu = document.getElementById('contextMenu');
            if (menu) menu.style.display = 'none';
            var wpMenu = document.getElementById('wpContextMenu');
            if (wpMenu) wpMenu.style.display = 'none';
        }

        function showWpContextMenu(seq, containerPoint) {
            closeContextMenu();
            selectedWpSeq = seq;
            var wpMenu = document.getElementById('wpContextMenu');
            var title = document.getElementById('wpMenuTitle');
            if (title) title.innerText = 'Điểm Bay #' + seq;
            if (wpMenu) {
                wpMenu.style.left = containerPoint.x + 'px';
                wpMenu.style.top = containerPoint.y + 'px';
                wpMenu.style.display = 'block';
            }
        }

        function onWpDeleteAction() {
            closeContextMenu();
            if (selectedWpSeq !== null) {
                console.log("PYQT_WP_DELETE:" + selectedWpSeq);
                selectedWpSeq = null;
            }
        }

        function onContextAction(action) {
            closeContextMenu();
            if (contextClickLatLng) {
                console.log("PYQT_CONTEXT_ACTION:" + action + "," + contextClickLatLng.lat.toFixed(7) + "," + contextClickLatLng.lng.toFixed(7));
            } else {
                console.log("PYQT_CONTEXT_ACTION:" + action + ",0,0");
            }
        }

        // Cập nhật vị trí Drone từ GPS
        function updateDronePosition(lat, lon, heading) {
            var newLatLng = new L.LatLng(lat, lon);
            lastDroneLatLng = newLatLng;
            if (droneMarker) {
                droneMarker.setLatLng(newLatLng);
            }
            if (heading !== undefined && heading !== null) {
                var inner = document.querySelector('.plane-icon-inner');
                if (inner) {
                    var normCurrent = ((currentRotAngle % 360) + 360) % 360;
                    var diff = heading - normCurrent;
                    if (diff > 180) diff -= 360;
                    if (diff < -180) diff += 360;
                    currentRotAngle += diff;
                    inner.style.transform = 'rotate(' + currentRotAngle + 'deg)';
                }
            }

            // Tự động căn giữa bản đồ vào vị trí drone 1 lần duy nhất khi nhận GPS hợp lệ đầu tiên
            if (!hasCenteredFirstTime && (lat !== 0 || lon !== 0)) {
                if (map) {
                    map.setView(newLatLng, map.getZoom() || 19);
                }
                hasCenteredFirstTime = true;
            }
        }

        // Vẽ lại toàn bộ nhiệm vụ (Home + Waypoints + Đường nối) từ dữ liệu JSON do Python gửi xuống
        function renderMission(dataJsonStr) {
            try {
                var data = JSON.parse(dataJsonStr);

                // 1. Dọn dẹp các marker cũ
                if (homeMarker) {
                    map.removeLayer(homeMarker);
                    homeMarker = null;
                }
                wpMarkers.forEach(function(m) { map.removeLayer(m); });
                wpMarkers = [];
                wpCircles.forEach(function(c) { map.removeLayer(c); });
                wpCircles = [];

                var polyCoords = [];

                // 2. Vẽ Marker Home (nếu có)
                if (data.home && (data.home.lat !== 0 || data.home.lon !== 0)) {
                    var homeLatLng = [data.home.lat, data.home.lon];
                    polyCoords.push(homeLatLng);

                    var homeIcon = L.divIcon({
                        html: '<div class="home-marker-icon">H</div>',
                        iconSize: [34, 34],
                        iconAnchor: [17, 17],
                        className: ''
                    });

                    homeMarker = L.marker(homeLatLng, {
                        icon: homeIcon,
                        draggable: true,
                        zIndexOffset: 900
                    }).addTo(map);

                    homeMarker.bindTooltip("<b>HOME</b><br>Lat: " + data.home.lat.toFixed(7) + "<br>Lon: " + data.home.lon.toFixed(7));

                    homeMarker.on('dragend', function(e) {
                        var pt = e.target.getLatLng();
                        console.log("PYQT_HOME_MOVED:" + pt.lat.toFixed(7) + "," + pt.lng.toFixed(7));
                    });
                }

                // 3. Vẽ danh sách Waypoint
                if (data.items && data.items.length > 0) {
                    data.items.forEach(function(item, idx) {
                        var wpLatLng = [item.lat, item.lon];
                        polyCoords.push(wpLatLng);

                        var wpIcon = L.divIcon({
                            html: '<div class="wp-marker-icon">' + item.seq + '</div>',
                            iconSize: [28, 28],
                            iconAnchor: [14, 14],
                            className: ''
                        });

                        var marker = L.marker(wpLatLng, {
                            icon: wpIcon,
                            draggable: true,
                            zIndexOffset: 800 + idx
                        }).addTo(map);

                        marker.bindTooltip("<b>#" + item.seq + " " + item.command + "</b><br>Alt: " + item.alt + "m | Delay: " + item.delay + "s");

                        // Kéo thả di chuyển điểm
                        marker.on('dragend', function(e) {
                            var pt = e.target.getLatLng();
                            console.log("PYQT_WP_MOVED:" + item.seq + "," + pt.lat.toFixed(7) + "," + pt.lng.toFixed(7));
                        });

                        // Menu chuột phải trên marker để xóa
                        marker.on('contextmenu', function(e) {
                            L.DomEvent.stopPropagation(e);
                            showWpContextMenu(item.seq, e.containerPoint);
                        });

                        wpMarkers.push(marker);

                        // Vòng tròn bán kính chấp nhận điểm (Acceptance Radius)
                        var radius = item.radius || data.default_radius || 2.0;
                        var circle = L.circle(wpLatLng, {
                            radius: radius,
                            color: '#ffffff',
                            weight: 1.2,
                            dashArray: '4, 4',
                            fillColor: '#00f0ff',
                            fillOpacity: 0.08
                        }).addTo(map);
                        wpCircles.push(circle);
                    });
                }

                // 4. Cập nhật đường bay Polyline vàng
                missionPolyline.setLatLngs(polyCoords);

            } catch (err) {
                console.error("Loi renderMission: " + err);
            }
        }

        // Đưa bản đồ về tâm Drone
        function centerOnDrone() {
            if (lastDroneLatLng && map) {
                map.panTo(lastDroneLatLng);
            }
        }

        // Tái tính toán kích thước bản đồ khi chuyển Tab (khắc phục lỗi ẩn tab của Leaflet)
        function resizeMap() {
            if (map) {
                map.invalidateSize();
            }
        }

        // Bao quát toàn bộ nhiệm vụ (Home + WPs)
        function centerOnMission() {
            var group = [];
            if (homeMarker) group.push(homeMarker.getLatLng());
            wpMarkers.forEach(function(m) { group.push(m.getLatLng()); });
            if (group.length > 0) {
                var bounds = L.latLngBounds(group);
                map.fitBounds(bounds, {padding: [50, 50], maxZoom: 20});
            }
        }

        // Chỉ bao quát cụm Waypoints (dùng khi đọc Offline chưa có GPS thực để không sửa tọa độ Home)
        function centerOnWaypointsOnly() {
            var group = [];
            wpMarkers.forEach(function(m) { group.push(m.getLatLng()); });
            if (group.length > 0) {
                var bounds = L.latLngBounds(group);
                map.fitBounds(bounds, {padding: [50, 50], maxZoom: 20});
            } else {
                centerOnMission();
            }
        }

        // Đặt tâm toạ độ bản đồ
        function setMapCenter(lat, lon, zoom) {
            if (map) {
                map.setView([lat, lon], zoom || map.getZoom());
            }
        }
    </script>
</body>
</html>
"""
