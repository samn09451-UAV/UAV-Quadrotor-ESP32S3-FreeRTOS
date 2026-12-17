-- =============================================================================
-- MILITARY GLASS COCKPIT / PRIMARY FLIGHT DISPLAY (PFD) CHO RADIOMASTER TX15
-- HEADING TAPE, ARTIFICIAL HORIZON, ALT, SPD, VARIO, HOME ARROW & POWER MONITOR
-- DONG BO 100% DU LIEU THUC TE TU CON DRONE (KHONG DUNG CAN GAT DE MO PHONG)
-- =============================================================================

local options = {}

-- Biến lưu thời gian bay (Flight Timer)
local armStartTime = 0
local lastArmState = false

-- Biến quản lý trạng thái kết nối Telemetry (Banner Notification)
local wasTelemConnected = false
local connectTimestamp = 0
local CONNECT_NOTIFY_DURATION = 1.8 -- Hiển thị thông báo màu xanh "ĐÃ KẾT NỐI" trong 1.8 giây

-- Cache Sensor IDs để tối ưu CPU của EdgeTX (tránh hash lookup liên tục gây giật lag)
local idRoll, idPtch, idAlt, idHdg, idSpd, idVario, idSats, idBatt, idCurr, idDist, idFM

local function resolveSensors()
    if not idRoll then
        local f = getFieldInfo("Roll")
        if f then idRoll = f.id end
    end
    if not idPtch then
        local f = getFieldInfo("Ptch") or getFieldInfo("Pitch")
        if f then idPtch = f.id end
    end
    if not idAlt then
        local f = getFieldInfo("Alt") or getFieldInfo("GAlt")
        if f then idAlt = f.id end
    end
    if not idHdg then
        local f = getFieldInfo("Hdg") or getFieldInfo("Yaw")
        if f then idHdg = f.id end
    end
    if not idSpd then
        local f = getFieldInfo("GSpd") or getFieldInfo("Spd")
        if f then idSpd = f.id end
    end
    if not idVario then
        local f = getFieldInfo("VSpd")
        if f then idVario = f.id end
    end
    if not idSats then
        local f = getFieldInfo("Sats")
        if f then idSats = f.id end
    end
    if not idBatt then
        local f = getFieldInfo("RxBt") or getFieldInfo("BtRx") or getFieldInfo("A1")
        if f then idBatt = f.id end
    end
    if not idCurr then
        local f = getFieldInfo("Curr")
        if f then idCurr = f.id end
    end
    if not idDist then
        local f = getFieldInfo("Dist")
        if f then idDist = f.id end
    end
    if not idFM then
        local f = getFieldInfo("FM")
        if f then idFM = f.id end
    end
end

local function create(zone, options)
    resolveSensors()
    return { zone = zone, options = options }
end

local function update(widget, options)
    widget.options = options
    resolveSensors()
end

local function background(widget)
    resolveSensors()
end

local function refresh(widget, event, touchState)
    local ok, err = pcall(function()
        resolveSensors()
        local w  = widget.zone.w
        local h  = widget.zone.h
        local x0 = widget.zone.x
        local y0 = widget.zone.y
        local cx = math.floor(x0 + w / 2)
        local cy = math.floor(y0 + h / 2)

        -- 1. BANG MAU CHUAN DO HOA HANG KHONG & GCS ARDUPILOT HUD
        local cSky      = lcd.RGB(0, 105, 195)     -- Xanh troi (Sky Blue)
        local cGround   = lcd.RGB(125, 60, 15)     -- Nau dat (Ground Brown)
        local cWhite    = lcd.RGB(255, 255, 255)   -- Trang
        local cYellow   = lcd.RGB(255, 215, 0)     -- Vang tam ngam
        local cGreen    = lcd.RGB(0, 240, 110)     -- Xanh HUD an toan
        local cRed      = lcd.RGB(255, 45, 45)     -- Do canh bao
        local cCyan     = lcd.RGB(0, 220, 255)     -- Xanh lo dieu huong
        local cPurple   = lcd.RGB(190, 80, 255)    -- Tim che do bay tu dong (Auto Mission)
        local cDarkBar  = lcd.RGB(18, 22, 28)      -- Nen panel toi
        local cBorder   = lcd.RGB(50, 65, 80)      -- Vien khung
        local cArmGreen = lcd.RGB(0, 120, 45)      -- Nen xanh Disarm

        -- 2. DOC CONG TAC ARM (CH5 / SA) & TINH THOI GIAN BAY
        local ch5 = getValue("ch5") or 0
        local isArmed = (ch5 > 200)

        local nowTime = getTime() / 100
        if isArmed and not lastArmState then
            armStartTime = nowTime
        end
        lastArmState = isArmed
        local flightSec = 0
        if isArmed then
            flightSec = math.floor(nowTime - armStartTime)
        end
        local timerStr = string.format("%02d:%02d", math.floor(flightSec / 60), flightSec % 60)

        -- Kiem tra song vo tuyen thuc te (Link Quality, RSSI & Telemetry Link)
        local lq = getValue("RQly") or 0
        local rssi = getValue("1RSS") or getValue("RSSI") or 0
        local rawRssi = (getRSSI and getRSSI()) or 0
        local isTelemConnected = (rawRssi > 0) or (lq > 0) or (rssi ~= 0)
        local hasLink = isTelemConnected

        -- Bat su kien chuyen trang thai ket noi (Edge Triggering)
        if isTelemConnected and not wasTelemConnected then
            connectTimestamp = nowTime
        end
        wasTelemConnected = isTelemConnected

        -- 3. DOC CHE DO BAY (FLIGHT MODE)
        -- Uu tien 100% Telemetry CRSF (sensor "FM") dong bo tu Drone FC
        local fmVal = idFM and getValue(idFM) or getValue("FM")
        local modeText = "STABILIZE"
        local modeColor = cWhite

        if type(fmVal) == "string" and string.len(fmVal) > 0 then
            if fmVal == "STAB" then
                modeText = "STABILIZE"
                modeColor = cWhite
            elseif fmVal == "ALTH" then
                modeText = "ALT HOLD"
                modeColor = cYellow
            elseif fmVal == "POSH" then
                modeText = "POS HOLD"
                modeColor = cGreen
            elseif fmVal == "AUTO" then
                modeText = "AUTO MISSION"
                modeColor = cPurple
            else
                modeText = fmVal
                modeColor = cCyan
            end
        else
            -- Du phong khi chua co hoac mat ket noi Telemetry: Doc truc tiep kenh tay cam
            local ch7 = getValue("ch7") or 0
            local ch8 = getValue("ch8") or 0
            if ch8 > 300 then
                modeText = "AUTO MISSION"
                modeColor = cPurple
            elseif ch7 < -300 then
                modeText = "STABILIZE"
                modeColor = cWhite
            elseif ch7 > 300 then
                modeText = "POS HOLD"
                modeColor = cGreen
            else
                modeText = "ALT HOLD"
                modeColor = cYellow
            end
        end

        -- =====================================================================
        -- 4. DOC DU LIEU GOC NGHIENG 100% TU DRONE (ROLL & PITCH)
        -- TUYET DOI KHONG DUNG CAN LAI STICK DE MO PHONG!
        -- =====================================================================
        local rollDeg = 0.0
        local pitchDeg = 0.0
        local hasTelemAttitude = false

        -- Ham quy doi don vi chuan tu EdgeTX Telemetry ve Don vi Do (Degrees)
        -- Chuan EdgeTX CRSF: Cam bien Roll va Ptch duoc gan don vi UNIT_RADIANS (-3.1416 .. +3.1416)
        local function toDegrees(val)
            if val == nil then return 0.0 end
            local absVal = math.abs(val)
            if absVal <= 3.15 then
                -- Radian sang Do: nhan 180 / PI (57.2958)
                return val * 57.2957795
            elseif absVal > 180 and absVal <= 3150 then
                -- Truong hop EdgeTX tra ve milli-radian (rad * 1000)
                return (val / 1000.0) * 57.2957795
            elseif absVal > 180 then
                -- Truong hop decidegrees (do * 10)
                return val / 10.0
            else
                return val
            end
        end

        -- =====================================================================
        -- 5. DOC DU LIEU DO CAO, TOC DO, VARIO, LA BAN 100% TU DRONE
        -- =====================================================================
        local alt = 0.0
        local hdg = 0
        local spd = 0.0
        local vario = 0.0
        local sats = 0
        local batt = 0.0
        local curr = 0.0
        local dist = 0

        -- Chi doc du lieu khi thuc su co ket noi Telemetry
        if isTelemConnected then
            if idRoll and idPtch then
                local r = getValue(idRoll)
                local p = getValue(idPtch)
                if r ~= nil and p ~= nil then
                    hasTelemAttitude = true
                    rollDeg = toDegrees(r)
                    pitchDeg = -toDegrees(p) -- Đổi dấu Pitch để khớp chuẩn HUD phi cơ
                end
            end

            -- Do cao thuc te (Altitude) tu Ap ke BMP388 / Kalman Z do FC gui
            if idAlt then
                local a = getValue(idAlt)
                if a ~= nil then alt = a end
            end

            -- Huong La ban Heading (0 - 360 do) tu ESEKF Yaw hoac GPS do FC gui
            if idHdg then
                local hVal = getValue(idHdg)
                if hVal ~= nil then
                    hdg = (math.floor(hVal) % 360 + 360) % 360
                end
            end

            -- Toc do mat dat Ground Speed (km/h) tu GPS do FC gui
            if idSpd then
                local s = getValue(idSpd)
                if s ~= nil then spd = s end
            end

            -- Toc do leo Vario (m/s) tu Kalman 2D AltHold do FC gui
            if idVario then
                local v = getValue(idVario)
                if v ~= nil then vario = v end
            end

            -- Ve tinh GPS (Sats)
            if idSats then
                local st = getValue(idSats)
                if st ~= nil then sats = math.floor(st) end
            end

            -- Dien ap pin Receiver / FC (RxBt)
            if idBatt then
                local b = getValue(idBatt)
                if b ~= nil and b > 0 then batt = b end
            end

            -- Dong dien (Curr) & Khoang cach (Dist)
            if idCurr then
                local c = getValue(idCurr)
                if c ~= nil then curr = c end
            end

            if idDist then
                local d = getValue(idDist)
                if d ~= nil then dist = math.floor(d) end
            end
        end

        -- =====================================================================
        -- 6. VE CHAN TROI AO THUC TE TU CON DRONE
        -- =====================================================================
        local hTop = 32
        local hBot = 30
        local hMid = h - hTop - hBot
        local midY = y0 + hTop

        -- Tinh offset Pitch theo so do goc thuc te cua Drone (2.5 px / do)
        local pitchOffset = math.floor(pitchDeg * 2.5)
        local hSky = math.floor(hMid / 2 + pitchOffset)
        if hSky < 0 then hSky = 0 end
        if hSky > hMid then hSky = hMid end
        local hGrd = hMid - hSky

        if hSky > 0 then
            lcd.drawFilledRectangle(x0, midY, w, hSky, cSky)
        end
        if hGrd > 0 then
            lcd.drawFilledRectangle(x0, midY + hSky, w, hGrd, cGround)
        end

        -- Duong phan cach chan troi xoay nghieng theo Roll cua Drone
        local rad = rollDeg * (3.14159 / 180.0)
        local lineLen = math.floor(w / 2 - 45)
        local dx = math.floor(lineLen * math.cos(rad))
        local dy = math.floor(lineLen * math.sin(rad))
        local lineY = midY + math.floor(hMid / 2) + pitchOffset

        lcd.drawLine(cx - dx, lineY - dy, cx + dx, lineY + dy, SOLID, cWhite)

        -- BAC THANG PITCH (+10, +20, -10, -20 do)
        local pitchSteps = {
            { deg = 20,  offset =  50 },
            { deg = 10,  offset =  25 },
            { deg = -10, offset = -25 },
            { deg = -20, offset = -50 }
        }
        for _, p in ipairs(pitchSteps) do
            local py = lineY - math.floor(p.offset * math.cos(rad))
            local px = cx + math.floor(p.offset * math.sin(rad))
            local pdx = math.floor(22 * math.cos(rad))
            local pdy = math.floor(22 * math.sin(rad))
            
            if py > midY + 4 and py < midY + hMid - 4 then
                lcd.drawLine(px - pdx, py - pdy, px + pdx, py + pdy, SOLID, cWhite)
                lcd.drawText(px + pdx + 3, py + pdy - 5, string.format("%d", math.abs(p.deg)), cWhite)
                lcd.drawText(px - pdx - 14, py - pdy - 5, string.format("%d", math.abs(p.deg)), cWhite)
            end
        end

        -- Tam ngam may bay (Aircraft Reticle - Vang co dinh tam man hinh)
        local acY = midY + math.floor(hMid / 2)
        lcd.drawLine(cx - 36, acY, cx - 12, acY, SOLID, cYellow)
        lcd.drawLine(cx - 12, acY, cx - 12, acY + 8, SOLID, cYellow)
        lcd.drawLine(cx + 12, acY, cx + 36, acY, SOLID, cYellow)
        lcd.drawLine(cx + 12, acY, cx + 12, acY + 8, SOLID, cYellow)
        lcd.drawFilledCircle(cx, acY, 3, cYellow)

        -- HOP THONG BAO TRANG THAI DU LIEU TELEMETRY DRONE
        local angW = 114
        local angH = 44
        local angX = x0 + 56
        local angY = midY + 6
        lcd.drawFilledRectangle(angX, angY, angW, angH, cDarkBar)
        lcd.drawRectangle(angX, angY, angW, angH, cBorder)
        lcd.drawText(angX + 6, angY + 3, string.format("ROLL : %+5.1f", rollDeg), cWhite)
        lcd.drawText(angX + 6, angY + 16, string.format("PITCH: %+5.1f", pitchDeg), cCyan)
        if isTelemConnected and hasTelemAttitude then
            lcd.drawText(angX + 6, angY + 29, "DRONE TELEM OK", cGreen)
        else
            lcd.drawText(angX + 6, angY + 29, "NO TELEMETRY", cRed)
        end

        -- =====================================================================
        -- 7. THUOC LA BAN CUON DONG O DINH (HEADING TAPE)
        -- =====================================================================
        local compW = 140
        local compH = 20
        local compX = cx - math.floor(compW / 2)
        local compY = y0 + 5
        lcd.drawFilledRectangle(compX, compY, compW, compH, cDarkBar)
        lcd.drawRectangle(compX, compY, compW, compH, cBorder)

        local dirs = { [0]="N", [45]="NE", [90]="E", [135]="SE", [180]="S", [225]="SW", [270]="W", [315]="NW" }
        for deg = math.floor(hdg - 35), math.floor(hdg + 35) do
            local cleanDeg = (deg % 360 + 360) % 360
            if cleanDeg % 15 == 0 then
                local tickX = cx + math.floor((deg - hdg) * (compW / 70))
                if tickX > compX + 4 and tickX < compX + compW - 4 then
                    if dirs[cleanDeg] then
                        lcd.drawText(tickX - 6, compY + 2, dirs[cleanDeg], cCyan)
                    else
                        lcd.drawLine(tickX, compY + 11, tickX, compY + 18, SOLID, cWhite)
                    end
                end
            end
        end
        lcd.drawFilledCircle(cx, compY + compH - 2, 3, cYellow)
        lcd.drawText(cx - 14, compY + compH + 2, string.format("%03d", hdg), cYellow)

        -- =====================================================================
        -- 8. COT TOC DO BEN TRAI (SPEED TAPE - km/h)
        -- =====================================================================
        local spdW = 48
        local spdH = 68
        local spdY = acY - math.floor(spdH / 2)
        lcd.drawFilledRectangle(x0 + 4, spdY, spdW, spdH, cDarkBar)
        lcd.drawRectangle(x0 + 4, spdY, spdW, spdH, cGreen)
        lcd.drawText(x0 + 8, spdY + 4, "SPD", cGreen)
        lcd.drawText(x0 + 8, spdY + 22, string.format("%.1f", spd), cWhite)
        lcd.drawText(x0 + 8, spdY + 48, "km/h", cCyan)

        -- =====================================================================
        -- 9. COT DO CAO (ALT - m) & THUOC VARIO (m/s) BEN PHAI
        -- =====================================================================
        local altW = 48
        local altH = 68
        local altX = x0 + w - altW - 20
        local altY = acY - math.floor(altH / 2)
        lcd.drawFilledRectangle(altX, altY, altW, altH, cDarkBar)
        lcd.drawRectangle(altX, altY, altW, altH, cGreen)
        lcd.drawText(altX + 6, altY + 4, "ALT", cGreen)
        -- Hien thi do cao thuc te 100% tu Drone voi do phan giai 0.1m
        lcd.drawText(altX + 6, altY + 22, string.format("%.1fm", alt), cWhite)
        lcd.drawText(altX + 6, altY + 48, sats >= 4 and "GPS" or "BARO", cCyan)

        -- Thuoc Vario (Toc do leo dung m/s)
        local varX = x0 + w - 16
        local varH = 68
        local varY = altY
        lcd.drawFilledRectangle(varX, varY, 12, varH, cDarkBar)
        lcd.drawRectangle(varX, varY, 12, varH, cBorder)
        local varioMidY = varY + math.floor(varH / 2)
        local varioH = math.floor((vario / 5.0) * (varH / 2))
        if varioH > varH / 2 then varioH = varH / 2 end
        if varioH < -varH / 2 then varioH = -varH / 2 end

        if varioH > 0 then
            lcd.drawFilledRectangle(varX + 2, varioMidY - varioH, 8, varioH, cGreen)
        elseif varioH < 0 then
            lcd.drawFilledRectangle(varX + 2, varioMidY, 8, -varioH, cRed)
        end
        lcd.drawLine(varX, varioMidY, varX + 11, varioMidY, SOLID, cWhite)

        -- =====================================================================
        -- 10. THANH TRANG THAI TREN CUNG (TOP STATUS BAR)
        -- =====================================================================
        local armW = 54
        if isArmed then
            lcd.drawFilledRectangle(x0 + 4, y0 + 5, armW, 18, cRed)
            lcd.drawText(x0 + 8, y0 + 7, "ARMED", cWhite)
        else
            lcd.drawFilledRectangle(x0 + 4, y0 + 5, armW, 18, cArmGreen)
            lcd.drawText(x0 + 6, y0 + 7, "DISARM", cWhite)
        end

        local modeX = x0 + 64
        local modeW = (modeText == "AUTO MISSION") and 94 or 76
        lcd.drawFilledRectangle(modeX, y0 + 5, modeW, 18, cDarkBar)
        lcd.drawRectangle(modeX, y0 + 5, modeW, 18, modeColor)
        lcd.drawText(modeX + 4, y0 + 7, modeText, modeColor)

        lcd.drawText(x0 + w - 120, y0 + 8, string.format("SAT:%d", sats), (sats >= 6 and cGreen) or (sats >= 4 and cYellow) or cWhite)
        if hasLink then
            lcd.drawText(x0 + w - 60, y0 + 8, string.format("LQ:%d", lq), cGreen)
        else
            lcd.drawText(x0 + w - 60, y0 + 8, "NO LINK", cRed)
        end

        -- =====================================================================
        -- 11. THANH THONG SO NGUON DIEN & DIEU HUONG DUOI DAY
        -- =====================================================================
        local botY = y0 + h - hBot
        lcd.drawFilledRectangle(x0, botY, w, hBot, cDarkBar)
        lcd.drawLine(x0, botY, x0 + w, botY, SOLID, cBorder)

        if batt > 0 then
            local cellVolt = batt / 4.0
            local battColor = cGreen
            if cellVolt < 3.65 then battColor = cRed
            elseif cellVolt < 3.75 then battColor = cYellow end
            lcd.drawText(x0 + 6, botY + 6, string.format("%.1fV (%.2fV/C)", batt, cellVolt), battColor)
        else
            lcd.drawText(x0 + 6, botY + 6, "--.-V (--.--V/C)", cBorder)
        end

        lcd.drawText(cx - 75, botY + 6, string.format("%.1fA", curr), cWhite)
        lcd.drawText(cx - 15, botY + 6, string.format("%s", timerStr), cYellow)

        local homeX = x0 + w - 85
        lcd.drawText(homeX, botY + 6, string.format("DIST:%dm", dist), cCyan)
        
        local arrowX = x0 + w - 12
        local arrowY = botY + 14
        lcd.drawFilledCircle(arrowX, arrowY, 6, cDarkBar)
        lcd.drawLine(arrowX - 4, arrowY + 4, arrowX, arrowY - 5, SOLID, cYellow)
        lcd.drawLine(arrowX + 4, arrowY + 4, arrowX, arrowY - 5, SOLID, cYellow)

        -- =====================================================================
        -- 12. BANNER THONG BAO TRANG THAI KET NOI TELEMETRY GIUA MAN HINH
        -- =====================================================================
        local isConnectingNotify = isTelemConnected and ((nowTime - connectTimestamp) < CONNECT_NOTIFY_DURATION)

        local function drawCenteredText(centerX, y, text, color)
            local tw = 0
            if lcd.getTextWidth then
                tw = lcd.getTextWidth(text)
            else
                tw = string.len(text) * 7
            end
            lcd.drawText(centerX - math.floor(tw / 2), y, text, color)
        end

        if not isTelemConnected or isConnectingNotify then
            local banW = math.floor(w * 0.84)
            if banW > 390 then banW = 390 end
            if banW < 240 then banW = 240 end
            local banH = 62
            local banX = cx - math.floor(banW / 2)
            local banY = cy - math.floor(banH / 2)

            -- Hop nen toi + vien noi bat
            lcd.drawFilledRectangle(banX, banY, banW, banH, cDarkBar)

            if not isTelemConnected then
                -- TRANG THAI: CHUA KET NOI TELEMETRY (VIEN DO + CHU DO/VANG)
                lcd.drawRectangle(banX, banY, banW, banH, cRed)
                lcd.drawRectangle(banX + 1, banY + 1, banW - 2, banH - 2, cRed)

                drawCenteredText(cx, banY + 10, "! TELEMETRY NOT CONNECTED !", cRed)

                -- Dong phu nhap nhay moi 0.5s de bao hieu he thong dang cho song
                local isBlink = (math.floor(nowTime * 2) % 2 == 0)
                if isBlink then
                    drawCenteredText(cx, banY + 34, "WAITING FOR DRONE CONNECTION...", cYellow)
                else
                    drawCenteredText(cx, banY + 34, "PLEASE POWER ON DRONE & RECEIVER", cWhite)
                end
            else
                -- TRANG THAI: VUA KET NOI THANH CONG (VIEN XANH LA + CHU XANH LA)
                lcd.drawRectangle(banX, banY, banW, banH, cGreen)
                lcd.drawRectangle(banX + 1, banY + 1, banW - 2, banH - 2, cGreen)

                drawCenteredText(cx, banY + 10, "[ TELEMETRY CONNECTED ]", cGreen)
                drawCenteredText(cx, banY + 34, "SYSTEM ONLINE - LOADING PFD...", cWhite)
            end
        end
    end)

    if not ok then
        lcd.drawText(widget.zone.x + 10, widget.zone.y + 10, "ERR: " .. tostring(err), lcd.RGB(255, 0, 0))
    end
end

return {
    name = "Horizon",
    options = options,
    create = create,
    update = update,
    refresh = refresh,
    background = background
}
