import os

ASSETS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")

# Mã nguồn HTML và Javascript nhúng bản đồ Leaflet (tự nạp cục bộ offline + nền Google Maps khi có mạng).
# File này được load trực tiếp vào thành phần QWebEngineView của PyQt5.
MAP_HTML = """
<!DOCTYPE html>
<html>
<head>
    <meta charset="utf-8" />
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <!-- Nạp thư viện Leaflet cục bộ (không phụ thuộc Internet khi bay ngoài đồng) -->
    <link rel="stylesheet" href="leaflet.css" />
    <script src="leaflet.js"></script>
    <style>
        /* CSS thiết lập bản đồ tràn toàn màn hình hiển thị */
        html, body, #map { width: 100%; height: 100%; margin: 0; padding: 0; background: #121418; }
        .plane-marker-icon { background: none; border: none; }
        /* Style cho icon máy bay tương lai hiển thị nổi bật trên bản đồ vệ tinh */
        .plane-icon-inner {
            display: inline-block;
            width: 50px;
            height: 50px;
            transform-origin: 25px 25px; /* Xoay chính xác quanh tâm */
            transition: transform 0.08s linear; /* Xoay mượt mà khi góc yaw thay đổi */
            filter: drop-shadow(0 0 6px rgba(0, 240, 255, 0.9));
        }

        /* Marker Home đỏ cam */
        .home-marker-icon {
            display: flex;
            align-items: center;
            justify-content: center;
            width: 32px;
            height: 32px;
            background: radial-gradient(circle, #ff4422 40%, #b31d00 100%);
            border: 2px solid #ffffff;
            border-radius: 50%;
            color: #ffffff;
            font-size: 14px;
            font-weight: 900;
            box-shadow: 0 0 10px rgba(255, 68, 34, 0.9), 0 2px 6px rgba(0,0,0,0.8);
        }

        /* Marker Waypoint tròn xanh neon đánh số */
        .wp-marker-icon {
            display: flex;
            align-items: center;
            justify-content: center;
            width: 26px;
            height: 26px;
            background: radial-gradient(circle, #00f0ff 40%, #0088aa 100%);
            border: 2px solid #ffffff;
            border-radius: 50%;
            color: #0b1016;
            font-size: 12px;
            font-weight: 800;
            box-shadow: 0 0 10px rgba(0, 240, 255, 0.9), 0 2px 5px rgba(0,0,0,0.8);
        }
    </style>
</head>
<body>
    <!-- Thẻ div làm container chứa bản đồ -->
    <div id="map"></div>
    <script>
        var map;
        var droneMarker;
        var flightPath;
        var pathCoords = []; // Mảng lưu các tọa độ đã đi qua để vẽ đường bay
        var MAX_PATH_POINTS = 10000; // Lưu trữ vệt đường bay dài (10.000 điểm ~ hơn 2.5 km bay liên tục, lưu trọn vẹn cả chuyến bay)
        var currentRotAngle = 0; // Biến lưu góc xoay liên tục (chống lỗi quay ngược 360 độ của CSS transition)
        var autoPan = false; // Mặc định KHÔNG tự động cuộn theo drone (chuẩn ArduPilot: màn hình đứng yên, người dùng tự do zoom/kéo)
        var hasCenteredFirstTime = false; // Cờ đánh dấu đã căn giữa vào vị trí Drone lần đầu tiên
        var lastDroneLatLng = null; // Vị trí gần nhất của drone

        // Các biến phục vụ hiển thị nhiệm vụ bay đồng bộ từ Tab 2 (Plan Mission)
        var homeMarker = null;
        var wpMarkers = [];
        var wpCircles = [];
        var missionPolyline = null;

        // Chuỗi SVG máy bay tàng hình công nghệ tương lai (Futuristic Stealth Drone)
        var stealthDroneSvg = `
        <svg width="50" height="50" viewBox="0 0 100 100" style="overflow: visible;">
            <!-- 1. Quầng sáng hào quang quanh thân -->
            <polygon points="50,33 87,79 76,69 50,85 24,69 13,79" fill="none" stroke="#00f0ff" stroke-width="6" stroke-opacity="0.3" stroke-linejoin="round" />
            
            <!-- 2. Thân máy bay cánh tam giác tàng hình -->
            <polygon points="50,33 87,79 76,69 50,85 24,69 13,79" fill="#09202c" stroke="#00f0ff" stroke-width="2.5" stroke-linejoin="round" />
            
            <!-- 3. Đường thẳng dẫn hướng liền mạch dài nối từ mũi máy bay lên mũi tên -->
            <line x1="50" y1="16" x2="50" y2="33" stroke="#00ffff" stroke-width="2.5" stroke-linecap="round" />
            
            <!-- 4. Mũi tên tam giác dẫn hướng phía trước -->
            <polygon points="50,6 55,16 50,13.5 45,16" fill="#00ffff" stroke="#00ffff" stroke-width="1" />
            
            <!-- 5. Buồng lái kính / sensor cockpit phát sáng -->
            <polygon points="50,39 53,43 52,47 50,49 48,47 47,43" fill="#00ffff" stroke="#00f0ff" stroke-width="1" />
            
            <!-- 6. Đường gân panel lines công nghệ trên cánh -->
            <line x1="50" y1="49" x2="50" y2="65" stroke="#00f0ff" stroke-width="1.2" stroke-opacity="0.7" />
            <line x1="47" y1="51" x2="28" y2="70" stroke="#00f0ff" stroke-width="1.2" stroke-opacity="0.7" />
            <line x1="53" y1="51" x2="72" y2="70" stroke="#00f0ff" stroke-width="1.2" stroke-opacity="0.7" />
            
            <!-- 7. Hai khe động cơ phản lực năng lượng -->
            <rect x="45.5" y="65" width="3" height="9" rx="0.8" fill="#ffffff" stroke="#00f0ff" stroke-width="1" />
            <rect x="51.5" y="65" width="3" height="9" rx="0.8" fill="#ffffff" stroke="#00f0ff" stroke-width="1" />
            
            <!-- 8. Đèn định vị công nghệ ở 2 mút cánh -->
            <circle cx="13" cy="79" r="2" fill="#00ffff" />
            <circle cx="87" cy="79" r="2" fill="#00ffff" />
        </svg>
        `;

        // Hàm khởi tạo bản đồ vệ tinh tại tọa độ ban đầu (lat, lon)
        function initMap(lat, lon) {
            // Khởi tạo bản đồ Leaflet, zoom mặc định là 19 (cực kỳ cận cảnh)
            map = L.map('map').setView([lat, lon], 19);
            
            // Lớp lưới nền offline (hiển thị khi ra bãi bay mất mạng)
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
                    ctx.strokeStyle = 'rgba(0, 240, 255, 0.25)';
                    ctx.strokeRect(0, 0, size.x, size.y);
                    return tile;
                }
            });
            new OfflineGridLayer({ zIndex: 1, maxZoom: 22 }).addTo(map);

            // Sử dụng lớp bản đồ vệ tinh lai (Satellite Hybrid) của Google Maps khi có mạng
            L.tileLayer('https://mt1.google.com/vt/lyrs=y&x={x}&y={y}&z={z}', {
                maxZoom: 22,
                zIndex: 2,
                errorTileUrl: 'data:image/gif;base64,R0lGODlhAQABAIAAAAAAAP///yH5BAEAAAAALAAAAAABAAEAAAIBRAA7'
            }).addTo(map);

            // Tạo icon máy bay tàng hình tùy chỉnh
            var customIcon = L.divIcon({
                html: '<div class="plane-icon-inner">' + stealthDroneSvg + '</div>',
                iconSize: [50, 50],
                iconAnchor: [25, 25],
                className: 'plane-marker-icon'
            });

            // Đặt Marker hiển thị vị trí drone
            droneMarker = L.marker([lat, lon], {icon: customIcon}).addTo(map);
            
            // Khởi tạo đường vẽ hành trình bay màu xanh neon
            flightPath = L.polyline([], {color: '#00ffcc', weight: 3, opacity: 0.8}).addTo(map);

            // Khởi tạo đường bay kế hoạch màu vàng rực rỡ nối Home -> 1 -> 2 -> 3
            missionPolyline = L.polyline([], {
                color: '#ffe600',
                weight: 3.5,
                opacity: 0.9,
                lineJoin: 'round',
                dashArray: '8, 6'
            }).addTo(map);

            // Nhấp vào drone để đưa bản đồ về tâm vị trí drone
            droneMarker.on('click', function() {
                centerOnDrone();
            });

            // Khi người dùng thao tác kéo bản đồ, tự động tắt autoPan để không bị giật ngược lại
            map.on('dragstart', function() {
                autoPan = false;
            });

            // Thêm nút bấm "🎯" ngay trên thanh điều khiển của bản đồ Leaflet
            var CenterControl = L.Control.extend({
                options: { position: 'topleft' },
                onAdd: function(map) {
                    var container = L.DomUtil.create('div', 'leaflet-bar leaflet-control');
                    var button = L.DomUtil.create('a', 'leaflet-control-center-drone', container);
                    button.innerHTML = '🎯';
                    button.href = '#';
                    button.title = 'Đưa bản đồ về tâm vị trí Drone';
                    button.style.fontSize = '14px';
                    button.style.lineHeight = '30px';
                    button.style.textAlign = 'center';
                    button.style.width = '30px';
                    button.style.height = '30px';
                    button.style.display = 'block';
                    button.style.backgroundColor = '#1e2024';
                    button.style.color = '#00ffcc';
                    button.style.textDecoration = 'none';
                    button.style.cursor = 'pointer';

                    L.DomEvent.on(button, 'click', function(e) {
                        L.DomEvent.stopPropagation(e);
                        L.DomEvent.preventDefault(e);
                        centerOnDrone();
                    });
                    return container;
                }
            });
            map.addControl(new CenterControl());
        }

        // Hàm cập nhật vị trí mới của drone (được gọi từ code Python của PyQt5)
        function updateDronePosition(lat, lon, heading) {
            var newLatLng = new L.LatLng(lat, lon);
            lastDroneLatLng = newLatLng;
            
            // Cập nhật vị trí của marker trên bản đồ (chỉ có drone di chuyển)
            droneMarker.setLatLng(newLatLng);
            
            // Xoay icon theo đúng góc Yaw thực tế (0 độ = Bắc, 90 độ = Đông, 180 độ = Nam, 270 độ = Tây)
            if (heading !== undefined && heading !== null) {
                var inner = document.querySelector('.plane-icon-inner');
                if (inner) {
                    // Thuật toán Angular Unwrapping: tìm bước nhảy góc ngắn nhất để tránh lỗi quay ngược 360 độ của CSS transition
                    var normCurrent = ((currentRotAngle % 360) + 360) % 360;
                    var diff = heading - normCurrent;
                    if (diff > 180)  diff -= 360;
                    if (diff < -180) diff += 360;
                    currentRotAngle += diff;
                    inner.style.transform = 'rotate(' + currentRotAngle + 'deg)';
                }
            }
            
            // Chỉ lưu lại điểm vẽ hành trình nếu drone di chuyển một khoảng cách đáng kể (> 0.25m)
            if (pathCoords.length === 0 || pathCoords[pathCoords.length - 1].distanceTo(newLatLng) > 0.25) {
                pathCoords.push(newLatLng);
                // Giới hạn lịch sử hành trình bay dài (mặc định 10.000 điểm, đủ lưu trọn vẹn cả chuyến bay 20-30 phút)
                if (pathCoords.length > MAX_PATH_POINTS) {
                    pathCoords.shift();
                    flightPath.setLatLngs(pathCoords);
                } else {
                    flightPath.addLatLng(newLatLng);
                }
            }

            // Tự động căn giữa bản đồ vào vị trí drone 1 lần duy nhất khi nhận GPS hợp lệ đầu tiên
            if (!hasCenteredFirstTime && (lat !== 0 || lon !== 0)) {
                map.setView(newLatLng, map.getZoom() || 19);
                hasCenteredFirstTime = true;
            }

            // Chỉ tự động cuộn bản đồ nếu người dùng chủ động bật chế độ Theo dõi Drone (autoPan)
            // Mặc định tắt để màn hình đứng yên giống ArduPilot, người dùng tự do zoom/kéo
            if (autoPan) {
                map.panTo(newLatLng);
            }
        }

        // Hàm đưa bản đồ về tâm vị trí hiện tại của drone
        function centerOnDrone() {
            if (lastDroneLatLng && map) {
                map.panTo(lastDroneLatLng);
            }
        }

        // Hàm bật / tắt chế độ tự động cuộn theo drone
        function setAutoPan(enabled) {
            autoPan = !!enabled;
            if (autoPan && lastDroneLatLng && map) {
                map.panTo(lastDroneLatLng);
            }
        }

        // Hàm cài đặt độ dài vệt đường bay linh hoạt (số lượng điểm tối đa)
        function setMaxPathPoints(maxPoints) {
            if (maxPoints && maxPoints > 0) {
                MAX_PATH_POINTS = maxPoints;
                if (pathCoords.length > MAX_PATH_POINTS) {
                    pathCoords = pathCoords.slice(pathCoords.length - MAX_PATH_POINTS);
                    if (flightPath) {
                        flightPath.setLatLngs(pathCoords);
                    }
                }
            }
        }

        // Hàm xóa toàn bộ vệt đường bay đã vẽ trên bản đồ
        function clearFlightPath() {
            pathCoords = [];
            if (flightPath) {
                flightPath.setLatLngs([]);
            }
        }

        // Vẽ toàn bộ kịch bản nhiệm vụ (Home + Waypoints + Đường nối) từ Tab 2 gửi sang
        function renderMission(dataJsonStr) {
            try {
                if (!map) return;
                var data = JSON.parse(dataJsonStr);

                // 1. Dọn dẹp các marker nhiệm vụ cũ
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
                        iconSize: [32, 32],
                        iconAnchor: [16, 16],
                        className: ''
                    });

                    homeMarker = L.marker(homeLatLng, {
                        icon: homeIcon,
                        zIndexOffset: 850
                    }).addTo(map);

                    homeMarker.bindTooltip("<b>HOME</b><br>Lat: " + data.home.lat.toFixed(7) + "<br>Lon: " + data.home.lon.toFixed(7));
                }

                // 3. Vẽ danh sách Waypoint
                if (data.items && data.items.length > 0) {
                    data.items.forEach(function(item, idx) {
                        var wpLatLng = [item.lat, item.lon];
                        polyCoords.push(wpLatLng);

                        var wpIcon = L.divIcon({
                            html: '<div class="wp-marker-icon">' + item.seq + '</div>',
                            iconSize: [26, 26],
                            iconAnchor: [13, 13],
                            className: ''
                        });

                        var marker = L.marker(wpLatLng, {
                            icon: wpIcon,
                            zIndexOffset: 800 + idx
                        }).addTo(map);

                        marker.bindTooltip("<b>#" + item.seq + " " + item.command + "</b><br>Alt: " + item.alt + "m | Delay: " + item.delay + "s");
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

                // 4. Cập nhật đường bay Polyline vàng kế hoạch
                if (missionPolyline) {
                    missionPolyline.setLatLngs(polyCoords);
                }
            } catch (err) {
                console.error("Loi renderMission Tab 1: " + err);
            }
        }

        // Xóa hiển thị nhiệm vụ trên Tab 1
        function clearMission() {
            if (homeMarker) {
                map.removeLayer(homeMarker);
                homeMarker = null;
            }
            wpMarkers.forEach(function(m) { map.removeLayer(m); });
            wpMarkers = [];
            wpCircles.forEach(function(c) { map.removeLayer(c); });
            wpCircles = [];
            if (missionPolyline) {
                missionPolyline.setLatLngs([]);
            }
        }

        // Tái tính toán kích thước bản đồ khi chuyển Tab
        function resizeMap() {
            if (map) {
                map.invalidateSize();
            }
        }
    </script>
</body>
</html>
"""
