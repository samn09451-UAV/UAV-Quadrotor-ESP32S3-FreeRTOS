#include "MissionManager.h"
#include "../config/DebugUtils.h"
#include "../drivers/EspNowManager.h"
#include "../system/ParamManager.h"
#include <Preferences.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

MissionManager missionManager;

// =============================================================================
// CẤU TRÚC SINGLE-BLOB NVS (NGUYÊN TỬ ALL-OR-NOTHING KHI MẤT ĐIỆN)
// =============================================================================
struct __attribute__((packed)) MissionNvsBlob {
    uint32_t        magic;     // 0x4D534E32 ("MSN2")
    uint8_t         version;   // 1
    uint8_t         count;     // 0 .. MAX_WP
    uint16_t        reserved;  // 0 (Header đúng 12 bytes)
    uint32_t        crc32;     // CRC32 trên mảng wps[0 .. count-1]
    MissionWaypoint wps[MissionManager::MAX_WP];
};

static constexpr uint32_t MISSION_BLOB_MAGIC   = 0x4D534E32UL;
static constexpr uint8_t  MISSION_BLOB_VERSION = 1;
static MissionNvsBlob     s_nvsBlob; // Bộ đệm tĩnh trong .bss (0 byte Stack)

// =============================================================================
// CONSTRUCTOR & HÀM TIỆN ÍCH
// =============================================================================
MissionManager::MissionManager()
    : _flightSlot(0),
      _uploadExpectedIdx(0),
      _uploadExpectedTotal(0),
      _pendingAckIdx(0) {
    memset(_slots, 0, sizeof(_slots));
    _slotCounts[0] = 0;
    _slotCounts[1] = 0;
    _slotCrcs[0]   = 0;
    _slotCrcs[1]   = 0;
}

uint32_t MissionManager::computeCrc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 1UL) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
        }
    }
    return ~crc;
}

bool MissionManager::validateItem(uint8_t action, int32_t lat_e7, int32_t lon_e7,
                                  float alt_m, float stayTime_s, float radius_m) {
    constexpr int32_t WGS84_LAT_MAX = 90 * 10000000;
    constexpr int32_t WGS84_LON_MAX = 180 * 10000000;
    const float maxAlt = (PM_MIS_MAX_ALT_M >= 5.0f) ? PM_MIS_MAX_ALT_M : 120.0f;

    if (action > (uint8_t)WaypointAction::ACTION_LAND) return false;
    if (isnan(alt_m) || isnan(stayTime_s) || isnan(radius_m)) return false;
    const float minAlt = (action == (uint8_t)WaypointAction::ACTION_LAND ||
                          action == (uint8_t)WaypointAction::ACTION_RETURN_HOME) ? 0.0f : 0.5f;
    if (alt_m < minAlt || alt_m > maxAlt) return false;
    if (stayTime_s < 0.0f || stayTime_s > 600.0f) return false;
    if (radius_m < 0.5f || radius_m > 50.0f) return false;
    if (lat_e7 < -WGS84_LAT_MAX || lat_e7 > WGS84_LAT_MAX) return false;
    if (lon_e7 < -WGS84_LON_MAX || lon_e7 > WGS84_LON_MAX) return false;
    return true;
}

// =============================================================================
// NẠP / XÓA / ĐỌC LỘ TRÌNH (ĐỐI XỨNG STOP-AND-WAIT PUSH/PULL)
// =============================================================================
uint8_t MissionManager::handleWriteItem(uint8_t wpIndex, uint8_t totalWps, uint8_t action,
                                        int32_t lat_e7, int32_t lon_e7, float alt_m,
                                        float stayTime_s, float acceptanceRadius_m,
                                        bool isArmed, bool &outSendAckNow) {
    outSendAckNow = true;

    if (isArmed || _isSavingNvs.load(std::memory_order_acquire)) {
        return 1; // 1 = REJECTED_ARMED / BUSY
    }
    if (totalWps == 0 || totalWps > MAX_WP || wpIndex >= totalWps) {
        return 2; // 2 = FULL / OUT_OF_RANGE
    }
    if (!validateItem(action, lat_e7, lon_e7, alt_m, stayTime_s, acceptanceRadius_m)) {
        return 3; // 3 = INVALID_DATA
    }

    if (wpIndex == 0) {
        // Nếu kịch bản chỉ có 1 điểm và đang chờ luồng nền ghi xong Flash NVS -> hoãn ACK
        if (_pendingSave.load(std::memory_order_acquire) &&
            totalWps == 1 && _uploadExpectedTotal == 1 && _uploadExpectedIdx == 1) {
            outSendAckNow = false;
            return 0;
        }
        _uploadExpectedTotal = totalWps;
        _uploadExpectedIdx   = 0;
    } else {
        if (totalWps != _uploadExpectedTotal || wpIndex > _uploadExpectedIdx) {
            return 3; // Sai trình tự gói tin
        }
        if (wpIndex < _uploadExpectedIdx) {
            // Gói retry trùng (bao gồm cả retry điểm cuối sau commit):
            // Nếu điểm cuối vẫn đang chờ ghi xong Flash NVS -> để Task_Telemetry ghi xong mới gửi ACK!
            if (_pendingSave.load(std::memory_order_acquire) && (wpIndex + 1 == _uploadExpectedTotal)) {
                outSendAckNow = false;
            }
            return 0; // Đã ghi hợp lệ trước đó -> trả ACK OK
        }
    }

    const uint8_t curSlot   = _activeSlot.load(std::memory_order_acquire);
    const uint8_t writeSlot = 1 - curSlot;

    MissionWaypoint &wp     = _slots[writeSlot][wpIndex];
    wp.action               = action;
    wp.reserved[0]          = 0;
    wp.reserved[1]          = 0;
    wp.reserved[2]          = 0;
    wp.lat_e7               = lat_e7;
    wp.lon_e7               = lon_e7;
    wp.alt_m                = alt_m;
    wp.stayTime_s           = stayTime_s;
    wp.acceptanceRadius_m   = acceptanceRadius_m;

    _uploadExpectedIdx++; // Giữ _uploadExpectedIdx == totalWps sau commit để bắt retry điểm cuối

    if (_uploadExpectedIdx == _uploadExpectedTotal) {
        if (isArmed) {
            _uploadExpectedIdx   = 0;
            _uploadExpectedTotal = 0;
            return 1;
        }
        const size_t byteLen  = (size_t)totalWps * sizeof(MissionWaypoint);
        _slotCounts[writeSlot] = totalWps;
        _slotCrcs[writeSlot]   = computeCrc32((const uint8_t*)_slots[writeSlot], byteLen);

        // Rào cản phần cứng release: đảm bảo mảng Waypoints nằm yên trong SRAM trước khi đảo ngăn
        _activeSlot.store(writeSlot, std::memory_order_release);

        _pendingAckIdx = wpIndex;
        _pendingAck.store(true, std::memory_order_release);
        _pendingSave.store(true, std::memory_order_release);
        outSendAckNow = false; // Hoãn ACK điểm cuối cho đến khi Task_Telemetry ghi xong Blob NVS!

        DEBUG_PRINTF("[MissionManager] Da chot Ping-Pong slot %u (%u WPs, CRC=0x%08lX), dang luu Flash...\n",
                     writeSlot, totalWps, (unsigned long)_slotCrcs[writeSlot]);
    }

    return 0;
}

bool MissionManager::handleClear(bool isArmed) {
    if (isArmed || _isSavingNvs.load(std::memory_order_acquire)) {
        return false;
    }

    const uint8_t curSlot   = _activeSlot.load(std::memory_order_acquire);
    const uint8_t writeSlot = 1 - curSlot;
    _slotCounts[writeSlot]  = 0;
    _slotCrcs[writeSlot]    = 0;
    _activeSlot.store(writeSlot, std::memory_order_release);

    _uploadExpectedIdx   = 0;
    _uploadExpectedTotal = 0;

    _pendingAckIdx = 0;
    _pendingAck.store(true, std::memory_order_release);
    _pendingSave.store(true, std::memory_order_release);

    DEBUG_PRINTLN("[MissionManager] Da xoa lo trinh (0 WPs), dang cap nhat Flash NVS...");
    return true;
}

bool MissionManager::getActiveItem(uint8_t index, MissionWaypoint &outWp, uint8_t &outTotal) const {
    const uint8_t slot = _activeSlot.load(std::memory_order_acquire);
    outTotal           = _slotCounts[slot];
    if (index >= outTotal) {
        return false;
    }
    outWp = _slots[slot][index];
    return true;
}

uint8_t MissionManager::latchFlightSlot() {
    _flightSlot = _activeSlot.load(std::memory_order_acquire);
    return _slotCounts[_flightSlot];
}

// =============================================================================
// LƯU & KHÔI PHỤC SINGLE-BLOB FLASH NVS (CHỐNG MẤT ĐIỆN & TRÁNH GHI THỪA)
// =============================================================================
bool MissionManager::writeActiveSlotToNVS() {
    const uint8_t  slot      = _activeSlot.load(std::memory_order_acquire);
    const uint8_t  count     = _slotCounts[slot];
    const size_t   wpsBytes  = (size_t)count * sizeof(MissionWaypoint);
    const size_t   hdrSize   = offsetof(MissionNvsBlob, wps);
    const size_t   totalSize = hdrSize + wpsBytes;

    s_nvsBlob.magic    = MISSION_BLOB_MAGIC;
    s_nvsBlob.version  = MISSION_BLOB_VERSION;
    s_nvsBlob.count    = count;
    s_nvsBlob.reserved = 0;
    if (count > 0) {
        memcpy(s_nvsBlob.wps, _slots[slot], wpsBytes);
        s_nvsBlob.crc32 = computeCrc32((const uint8_t*)s_nvsBlob.wps, wpsBytes);
    } else {
        s_nvsBlob.crc32 = 0UL;
    }

    Preferences missionPrefs;
    if (!missionPrefs.begin("mission", false)) {
        return false;
    }

    // Tránh ghi thừa vào Flash nếu Blob hiện có trong NVS đã giống hệt 100%
    if (missionPrefs.getBytesLength("blob") == totalSize) {
        uint8_t oldHdrBuf[offsetof(MissionNvsBlob, wps)];
        if (missionPrefs.getBytes("blob", oldHdrBuf, hdrSize) == hdrSize) {
            const MissionNvsBlob* oldHdr = reinterpret_cast<const MissionNvsBlob*>(oldHdrBuf);
            if (oldHdr->magic   == s_nvsBlob.magic &&
                oldHdr->version == s_nvsBlob.version &&
                oldHdr->count   == s_nvsBlob.count &&
                oldHdr->crc32   == s_nvsBlob.crc32) {
                missionPrefs.end();
                DEBUG_PRINTLN("[MissionManager] Flash NVS da trung khop 100% -> Bo qua ghi thua.");
                return true;
            }
        }
    }

    size_t written = missionPrefs.putBytes("blob", &s_nvsBlob, totalSize);
    missionPrefs.end();
    return (written == totalSize);
}

void MissionManager::processBackgroundSave(bool isArmed) {
    if (isArmed || !_pendingSave.load(std::memory_order_acquire)) {
        return;
    }

    _isSavingNvs.store(true, std::memory_order_release);
    bool ok = writeActiveSlotToNVS();
    _pendingSave.store(false, std::memory_order_release);
    _isSavingNvs.store(false, std::memory_order_release);

    const uint8_t storedCount = getActiveCount();
    if (_pendingAck.exchange(false, std::memory_order_acq_rel)) {
        MissionAckPacket ack;
        ack.msgType       = MISSION_ACK;
        ack.receivedIndex = _pendingAckIdx;
        ack.totalStored   = storedCount;
        ack.status        = ok ? 0 : 4; // 0 = OK (Đã nằm bền vững trong Flash!)
        espNetwork.sendMissionAck(ack);
    }

    if (ok) {
        Serial.printf("[NVS] DISARMED: Da luu an toan %u Waypoints vao Flash NVS!\n", storedCount);
        espNetwork.sendGCSMessage(0, "[AUTO] Da luu Flash NVS (%u WPs)!", storedCount);
    } else {
        Serial.println("[NVS ERROR] Khong the ghi Mission Blob vao Flash NVS!");
        espNetwork.sendGCSMessage(2, "[AUTO] LOI ghi Mission vao Flash NVS!");
    }
}

bool MissionManager::loadFromNVS() {
    Preferences missionPrefs;
    if (!missionPrefs.begin("mission", true)) {
        return false;
    }

    const size_t hdrSize = offsetof(MissionNvsBlob, wps);
    const size_t blobLen = missionPrefs.getBytesLength("blob");
    if (blobLen < hdrSize || blobLen > sizeof(MissionNvsBlob)) {
        missionPrefs.end();
        return false;
    }

    const size_t readLen = missionPrefs.getBytes("blob", &s_nvsBlob, blobLen);
    missionPrefs.end();
    if (readLen != blobLen) {
        return false;
    }

    if (s_nvsBlob.magic != MISSION_BLOB_MAGIC ||
        s_nvsBlob.version != MISSION_BLOB_VERSION ||
        s_nvsBlob.count > MAX_WP) {
        return false;
    }

    const size_t wpsBytes = (size_t)s_nvsBlob.count * sizeof(MissionWaypoint);
    if (blobLen != hdrSize + wpsBytes) {
        return false;
    }

    if (s_nvsBlob.count > 0) {
        if (computeCrc32((const uint8_t*)s_nvsBlob.wps, wpsBytes) != s_nvsBlob.crc32) {
            DEBUG_PRINTLN("[MissionManager] CANH BAO: Sai CRC32 Mission Blob NVS -> Bo qua!");
            return false;
        }
        for (uint8_t i = 0; i < s_nvsBlob.count; i++) {
            const MissionWaypoint &w = s_nvsBlob.wps[i];
            if (!validateItem(w.action, w.lat_e7, w.lon_e7, w.alt_m, w.stayTime_s, w.acceptanceRadius_m)) {
                DEBUG_PRINTF("[MissionManager] CANH BAO: WP #%u trong NVS khong hop le -> Bo qua!\n", i);
                return false;
            }
        }
    }

    const uint8_t curSlot   = _activeSlot.load(std::memory_order_acquire);
    const uint8_t writeSlot = 1 - curSlot;
    if (s_nvsBlob.count > 0) {
        memcpy(_slots[writeSlot], s_nvsBlob.wps, wpsBytes);
    }
    _slotCounts[writeSlot] = s_nvsBlob.count;
    _slotCrcs[writeSlot]   = s_nvsBlob.crc32;
    _activeSlot.store(writeSlot, std::memory_order_release);
    _flightSlot = writeSlot;

    DEBUG_PRINTF("[MissionManager] Da khoi phuc %u Waypoints tu Flash NVS (CRC=0x%08lX)!\n",
                 s_nvsBlob.count, (unsigned long)s_nvsBlob.crc32);
    return true;
}
