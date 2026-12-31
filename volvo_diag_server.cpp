// ============================================================================
// Volvo PassThru CEM v2.30.02 · Full 6-Tab Open Source J2534 Suite (GPL-3.0)
// Author  : Kaan Yıldırım (Ayem Kaan Yildirim)
// Website : https://kaanyildirim.com/
// GitHub  : https://github.com/AyemKaan
// Repo    : https://github.com/AyemKaan/volvo-passthru-cem
// Single-File Native C++ Backend Server (WinSock2 + MSVC x86)
// Compliant with Volvo D2-on-CAN, UDS (ISO 14229/15765-2) & SAE J1979
// Dual-Bus J2534 Engine: HS-CAN 500 kbps + MS-CAN 125 kbps (Pin 3/11) + K-Line
// Includes Live P1 CarConfig Sector-0 & Multi-ECU RAM-SBL Read/Write Engine
// Copyright (C) 2026 Ayem Kaan Yildirim — Licensed under GNU GPL-3.0
// SPDX-License-Identifier: GPL-3.0-or-later
// GPL-3.0 Sec. 7(b): Mandatory attribution — retain Kaan Yıldırım, https://kaanyildirim.com/ & https://github.com/AyemKaan/volvo-passthru-cem in all copies, UIs & forks.
// ============================================================================

#define WIN32_LEAN_AND_MEAN
#define _WINSOCK_DEPRECATED_NO_WARNINGS
#include <windows.h>
#include <winsock2.h>
#include <ws2tcpip.h>
#include <shellapi.h>

#include <iostream>
#include <vector>
#include <string>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <thread>
#include <chrono>
#include <mutex>
#include <atomic>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <cstring>

#include "volvo_dtc_full.generated.h"
#include "volvo_service_reference.generated.h"
#include "volvo_sbl_embedded.generated.h"

#pragma comment(lib, "ws2_32.lib")
#pragma comment(lib, "advapi32.lib")
#pragma comment(lib, "shell32.lib")

// --- SAE J2534-1 (04.04) & J2534-2 (Pin-Switching / Dual-Bus) PassThru Definitions ---
#define CAN                          0x00000005
#define ISO15765                     0x00000006
#define ISO9141                      0x00000003
#define ISO14230                     0x00000004
#define CAN_PS                       0x00008004
#define ISO15765_PS                  0x00008005
#define CAN_29BIT_ID                 0x00000100
#define CAN_ID_BOTH                  0x00000800
#define ISO15765_FRAME_PAD           0x00000040
#define ISO9141_K_LINE_ONLY          0x00001000
#define PHYSICAL_CHANNEL_CAN_MS_PIN  0x20000000
#define PASS_FILTER                  0x00000001
#define BLOCK_FILTER                 0x00000002
#define FLOW_CONTROL_FILTER          0x00000003
#define GET_CONFIG                   0x00000001
#define SET_CONFIG                   0x00000002
#define READ_VBATT                   0x00000003
#define CLEAR_TX_BUFFER              0x00000007
#define CLEAR_RX_BUFFER              0x00000008
#define STATUS_NOERROR               0x00000000

// J2534 SET_CONFIG Parameter IDs (Matches Volvo VehCom2 ChannelList::SetMsBusPins)
#define CFG_DATA_RATE                0x00000001
#define CFG_LOOPBACK                 0x00000003
#define CFG_BIT_SAMPLE_POINT         0x00000017
#define CFG_J1962_PINS               0x00008001
#define MS_CAN_PINS_3_11             0x0000030B

#pragma pack(push, 1)
typedef struct {
    unsigned long ProtocolID;
    unsigned long RxStatus;
    unsigned long TxFlags;
    unsigned long Timestamp;
    unsigned long DataSize;
    unsigned long ExtraDataIndex;
    unsigned char Data[4128];
} PASSTHRU_MSG;

typedef struct {
    unsigned long Parameter;
    unsigned long Value;
} SCONFIG;

typedef struct {
    unsigned long NumOfParams;
    SCONFIG* ConfigPtr;
} SCONFIG_LIST;
#pragma pack(pop)

typedef long (WINAPI *PTOPEN)(void*, unsigned long*);
typedef long (WINAPI *PTCLOSE)(unsigned long);
typedef long (WINAPI *PTCONNECT)(unsigned long, unsigned long, unsigned long, unsigned long, unsigned long*);
typedef long (WINAPI *PTDISCONNECT)(unsigned long);
typedef long (WINAPI *PTREADMSGS)(unsigned long, PASSTHRU_MSG*, unsigned long*, unsigned long);
typedef long (WINAPI *PTWRITEMSGS)(unsigned long, PASSTHRU_MSG*, unsigned long*, unsigned long);
typedef long (WINAPI *PTSTARTMSGFILTER)(unsigned long, unsigned long, PASSTHRU_MSG*, PASSTHRU_MSG*, PASSTHRU_MSG*, unsigned long*);
typedef long (WINAPI *PTSTOPMSGFILTER)(unsigned long, unsigned long);
typedef long (WINAPI *PTSTARTPERIODICMSG)(unsigned long, PASSTHRU_MSG*, unsigned long*, unsigned long);
typedef long (WINAPI *PTSTOPPERIODICMSG)(unsigned long, unsigned long);
typedef long (WINAPI *PTIOCTL)(unsigned long, unsigned long, void*, void*);

struct J2534Interface {
    HMODULE hDll = NULL;
    PTOPEN PassThruOpen = NULL;
    PTCLOSE PassThruClose = NULL;
    PTCONNECT PassThruConnect = NULL;
    PTDISCONNECT PassThruDisconnect = NULL;
    PTREADMSGS PassThruReadMsgs = NULL;
    PTWRITEMSGS PassThruWriteMsgs = NULL;
    PTSTARTMSGFILTER PassThruStartMsgFilter = NULL;
    PTSTOPMSGFILTER PassThruStopMsgFilter = NULL;
    PTSTARTPERIODICMSG PassThruStartPeriodicMsg = NULL;
    PTSTOPPERIODICMSG PassThruStopPeriodicMsg = NULL;
    PTIOCTL PassThruIoctl = NULL;

    unsigned long deviceId = 0;

    // HS-CAN (500 kbps, Pins 6 & 14)
    unsigned long channelHsCan = 0;
    unsigned long hsProtocol = CAN;
    unsigned long filterId29 = 0;
    unsigned long filterId29Obd = 0;
    unsigned long filterId11 = 0;
    unsigned long periodicHsKeepId = 0;

    // MS-CAN (125 kbps, Pins 3 & 11 via J2534-2 CAN_PS + J1962_PINS=0x030B or DiCE flag)
    unsigned long channelMsCan = 0;
    unsigned long msProtocol = CAN_PS;
    unsigned long filterMs29 = 0;
    unsigned long filterMs11 = 0;
    unsigned long periodicMsKeepId = 0;
    bool hasMsCan = false;
    bool keepAliveActive = false;

    // K-Line (Pin 7, ISO9141 10400 bps for Early 1999-2004 P2 Diagnostic Relay)
    unsigned long channelKLine = 0;
    unsigned long filterKLine = 0;
    unsigned long periodicKLineRelayId = 0;
    bool hasKLine = false;
    bool p2RelayActive = false;

    bool isConnected = false;
    bool isSimulator = false;
    bool readOnlySession = false;
    std::string readOnlyReason = "";
    std::string deviceName = "";
};

static J2534Interface g_vci;
static std::mutex g_vciMutex;

static void LatchReadOnlySession_Locked(const std::string& reason) {
    if (!g_vci.readOnlySession) {
        g_vci.readOnlySession = true;
        g_vci.readOnlyReason = reason.empty() ? "READ_ONLY_SESSION" : reason;
    } else if (g_vci.readOnlyReason.empty() && !reason.empty()) {
        g_vci.readOnlyReason = reason;
    }
}

// Strict deny-by-default outbound allowlist enforced at the common transport layer
// whenever g_vci.readOnlySession is latched.
static bool IsD2RequestAllowedInReadOnly(const std::vector<uint8_t>& serviceAndParams) {
    if (serviceAndParams.empty()) return false;
    const uint8_t sid = serviceAndParams[0];
    // 0xB9: Read Data Block (F0/F5/F8/FA/FB/FC...)
    if (sid == 0xB9) return serviceAndParams.size() >= 2;
    // 0xAE: Read DTCs (sub-functions 0x01, 0x02, 0x03, 0x11 only)
    if (sid == 0xAE) {
        if (serviceAndParams.size() < 2) return false;
        const uint8_t sub = serviceAndParams[1];
        return (sub == 0x01 || sub == 0x02 || sub == 0x03 || sub == 0x11);
    }
    // 0xA6: Read Data By Identifier (live data), 0xA7: Read Freeze Frame
    if (sid == 0xA6 || sid == 0xA7) return serviceAndParams.size() >= 2;
    // Reject everything else (0xB8 Write Block, 0xAF Clear DTC, 0xB2 Actuation, 0xBE SecurityAccess, 0xFF ProgMode/SBL/Reset, ...)
    return false;
}

static bool IsIsoTpRequestAllowedInReadOnly(const std::vector<uint8_t>& reqPayload) {
    if (reqPayload.empty()) return false;
    const uint8_t sid = reqPayload[0];
    // OBD-II read modes (01, 02, 03, 07, 09, 0A) & UDS read/keepalive (19, 22, 3E)
    return (sid == 0x01 || sid == 0x02 || sid == 0x03 || sid == 0x07 ||
            sid == 0x09 || sid == 0x0A || sid == 0x19 || sid == 0x22 || sid == 0x3E);
}

// Asynchronous RAM-SBL Job State (Prevents concurrent CAN polling during EEPROM/Flash SBL ops)
static std::atomic<bool> g_sblBusy(false);

struct SblJobState {
    uint64_t jobId = 0;
    bool running = false;
    bool finished = false;
    bool ok = false;
    std::string op = "";       // "probe", "read", "write"
    std::string target = "";   // "dim", "cem_hs", "cem_ls"
    std::string memKind = "";  // "eeprom", "flash", "all", ""
    int progress = 0;          // 0..100
    std::string stage = "";
    std::string error = "";
    std::string errorCode = "";
    std::string hwNo = "";
    std::string chip = "";
    std::string partId = "";
    std::string memsiz0 = "";
    std::string memsiz1 = "";
    std::string fprot = "";
    std::string eprot = "";
    std::string fclkdiv = "";
    std::string eclkdiv = "";
    std::vector<std::string> logs;
    std::string resultJson = "null";
};

static std::mutex g_sblJobMutex;
static SblJobState g_sblJob;

static void AppendSblJobLog(const std::string& msg, int progress = -1, const std::string& stage = "") {
    std::lock_guard<std::mutex> lock(g_sblJobMutex);
    if (!msg.empty()) {
        if (g_sblJob.logs.size() >= 500) {
            g_sblJob.logs.erase(g_sblJob.logs.begin());
        }
        g_sblJob.logs.push_back(msg);
    }
    if (progress >= 0) {
        g_sblJob.progress = (progress > 100) ? 100 : progress;
    }
    if (!stage.empty()) {
        g_sblJob.stage = stage;
    }
}

// Global Vehicle Runtime State
struct VehicleState {
    std::string vin = "";
    std::string imaCodes[5] = { "", "", "", "", "" };
    std::string activePlatform = "P1";
    std::string activeProfile = "p1_diesel";
    uint32_t cemPartNumber = 30765471;
    std::string cemType = "Volvo P1 CEM (C30/S40/V50/C70)";
    int shuffleOrder = 0;
    uint32_t baudRate = 500000;
    double lastBatteryVoltage = 12.4;
    std::map<std::string, int> cemFeatures = {
        { "DRL_MODE", 1 },
        { "FRONT_FOG_LIGHTS", 1 },
        { "HEADLAMP_TYPE", 0 },
        { "FOLLOW_ME_HOME", 60 },
        { "APPROACH_LIGHTING", 30 },
        { "LANE_CHANGE_FLASH", 3 },
        { "US_SIDE_MARKERS", 0 },
        { "AUTO_HIGH_BEAM", 0 },
        { "HEADLAMP_WASHER", 5 },
        { "CORNERING_LIGHTS", 0 },
        { "WELCOME_LIGHTS", 1 },
        { "DIM_BACKLIGHT_ALWAYS_ON", 1 },
        { "THEATER_DIMMING", 1 },
        { "AUTO_LOCK", 1 },
        { "TWO_STEP_UNLOCK", 0 },
        { "AUTO_RELOCK", 1 },
        { "SEATBELT_CHIME", 0 },
        { "TAILGATE_UNLOCK", 0 },
        { "ALARM_SIREN", 1 },
        { "KEYLESS_DRIVE", 0 },
        { "PANIC_ALARM", 1 },
        { "AUTO_UNLOCK_PARK", 1 },
        { "VALET_LOCK", 0 },
        { "REAR_SEAT_BELT_REMINDER", 1 },
        { "PACOS_SWITCH", 1 },
        { "POWER_CHILD_LOCK", 0 },
        { "MIRROR_FOLD", 1 },
        { "MIRROR_TILT_REVERSE", 0 },
        { "GLOBAL_WINDOWS", 1 },
        { "GLOBAL_SUNROOF", 1 },
        { "RAIN_SENSOR_MEM", 1 },
        { "PUDDLE_LIGHTS", 1 },
        { "REAR_WIPER_REVERSE", 1 },
        { "SEAT_HEAT_LEVEL", 38 },
        { "REAR_HEATED_SEATS", 0 },
        { "PARKING_HEATER_TIMER", 1 },
        { "PARKING_HEATER_AUTO", 1 },
        { "REAR_DEFROST_AUTO", 1 },
        { "HEATED_STEERING", 0 },
        { "CLEAN_ZONE_AQS", 1 },
        { "SPEED_LIMITER", 210 },
        { "CRUISE_CONTROL", 1 },
        { "TRIP_COMPUTER", 1 },
        { "DIGITAL_SPEEDO", 1 },
        { "GEAR_SHIFT_INDICATOR", 1 },
        { "DIM_THEME", 0 },
        { "CLOCK_SYNC", 1 },
        { "SERVICE_INTERVAL_MONTHS", 12 },
        { "SERVICE_INTERVAL_KM", 15000 },
        { "AUDIO_PRESET", 1 },
        { "AUX_USB_ENABLE", 1 },
        { "SUBWOOFER_ENABLE", 0 },
        { "PARK_ASSIST", 1 },
        { "REAR_CAMERA", 0 },
        { "BLIS_SYSTEM", 0 },
        { "CITY_SAFETY", 0 },
        { "LANE_DEPARTURE", 0 },
        { "HILL_START_ASSIST", 1 },
        { "TPMS_MODE", 1 },
        { "STEERING_FORCE", 1 },
        { "SPEED_WARNING_BUZZER", 0 },
        { "TRAILER_MODULE", 0 },
        { "START_STOP_SYSTEM", 0 },
        { "PADDLE_SHIFTERS", 0 },
        { "AWD_HALDEX_MODE", 0 },
        { "BATTERY_TYPE_BMS", 80 },
        { "TIRE_DIMENSION", 1930 },
        { "FUEL_TANK_CAPACITY", 52 }
    };
    bool epbServiceMode = false;
    bool actuatorActive = false;
    std::string activeActuator = "";
};

static VehicleState g_car;
static std::mutex g_carMutex;

// Drain RX buffer helper for any J2534 channel
static void DrainRxBufferOnChannel_Locked(unsigned long channel) {
    if (!channel || !g_vci.PassThruReadMsgs) return;
    if (g_vci.PassThruIoctl) {
        g_vci.PassThruIoctl(channel, CLEAR_RX_BUFFER, NULL, NULL);
    }
    PASSTHRU_MSG rx[50];
    for (int iter = 0; iter < 8; iter++) {
        unsigned long num = 50;
        long st = g_vci.PassThruReadMsgs(channel, rx, &num, 0);
        if (st != STATUS_NOERROR || num == 0) break;
    }
}

static void DrainRxBuffer_Locked() {
    DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
}

// Pack a single CAN frame into PASSTHRU_MSG (supports HS-CAN ProtocolID=CAN and MS-CAN ProtocolID=CAN_PS)
static void PackCanFrame(PASSTHRU_MSG& msg, uint32_t canId, const uint8_t* payload, size_t len, unsigned long protocolId = CAN) {
    memset(&msg, 0, sizeof(msg));
    bool is29 = (canId > 0x7FF);
    msg.ProtocolID = protocolId;
    msg.TxFlags = is29 ? CAN_29BIT_ID : 0;
    msg.DataSize = 12;
    msg.Data[0] = (canId >> 24) & 0xFF;
    msg.Data[1] = (canId >> 16) & 0xFF;
    msg.Data[2] = (canId >> 8) & 0xFF;
    msg.Data[3] = canId & 0xFF;
    for (size_t i = 0; i < len && i < 8; i++) {
        msg.Data[4 + i] = payload[i];
    }
}

static std::string FormatUdsNrc(const std::vector<uint8_t>& udsResp) {
    if (udsResp.size() < 3 || udsResp[0] != 0x7F) return "";
    uint8_t nrc = udsResp[2];
    char buf[64];
    const char* name = "GeneralReject";
    if (nrc == 0x11) name = "ServiceNotSupported";
    else if (nrc == 0x12) name = "SubFunctionNotSupported";
    else if (nrc == 0x13) name = "IncorrectMessageLength";
    else if (nrc == 0x22) name = "ConditionsNotCorrect";
    else if (nrc == 0x24) name = "RequestSequenceError";
    else if (nrc == 0x31) name = "RequestOutOfRange";
    else if (nrc == 0x33) name = "SecurityAccessDenied";
    else if (nrc == 0x35) name = "InvalidKey";
    else if (nrc == 0x36) name = "ExceedNumberOfAttempts";
    else if (nrc == 0x37) name = "RequiredTimeDelayNotExpired";
    else if (nrc == 0x72) name = "GeneralProgrammingFailure";
    sprintf(buf, "UDS NRC 0x%02X (%s)", nrc, name);
    return std::string(buf);
}

// Low-level CAN send and receive (Thread-Safe, supports both 11-bit and 29-bit CAN)
static bool SendReceiveCan_Locked(uint32_t txCanId, const uint8_t* txData, uint32_t txLen,
                                  uint32_t expectedRxPrefix, uint8_t expectedSrv, uint8_t expectedPid,
                                  std::vector<uint8_t>& outRxPayload, int timeoutMs = 250) {
    if (!g_vci.isConnected || g_vci.isSimulator || !g_vci.channelHsCan || !g_vci.PassThruWriteMsgs || !g_vci.PassThruReadMsgs) {
        return false;
    }

    DrainRxBuffer_Locked();

    PASSTHRU_MSG txMsg;
    PackCanFrame(txMsg, txCanId, txData, txLen);

    unsigned long numTx = 1;
    if (g_vci.PassThruWriteMsgs(g_vci.channelHsCan, &txMsg, &numTx, 200) != STATUS_NOERROR) {
        return false;
    }

    auto start = std::chrono::steady_clock::now();
    while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count() < timeoutMs) {
        PASSTHRU_MSG rx[20];
        unsigned long numRx = 20;
        if (g_vci.PassThruReadMsgs(g_vci.channelHsCan, rx, &numRx, 50) == STATUS_NOERROR && numRx > 0) {
            for (unsigned long i = 0; i < numRx; i++) {
                if (rx[i].DataSize < 7) continue;
                uint32_t rxId = ((uint32_t)rx[i].Data[0] << 24) | ((uint32_t)rx[i].Data[1] << 16) | ((uint32_t)rx[i].Data[2] << 8) | (uint32_t)rx[i].Data[3];
                if (expectedRxPrefix != 0) {
                    if (expectedRxPrefix > 0x7FF) {
                        if ((rxId & 0xFFFF0000) != expectedRxPrefix && rxId != expectedRxPrefix) continue;
                    } else if (expectedRxPrefix == 0x7E8) {
                        if (rxId < 0x7E8 || rxId > 0x7EF) continue;
                    } else {
                        if (rxId != expectedRxPrefix) continue;
                    }
                }
                if (expectedSrv != 0) {
                    uint8_t srv = rx[i].Data[5];
                    if (srv != expectedSrv && srv != 0x7F) continue;
                    if (srv == 0x7F && rx[i].DataSize >= 8 && rx[i].Data[7] == 0x78) continue; // ResponsePending
                }
                if (expectedPid != 0 && rx[i].Data[5] != 0x7F) {
                    uint8_t p = rx[i].Data[6];
                    if (p != expectedPid) continue;
                }
                outRxPayload.clear();
                for (unsigned long b = 4; b < rx[i].DataSize; b++) {
                    outRxPayload.push_back(rx[i].Data[b]);
                }
                return true;
            }
        }
    }
    return false;
}

// Full ISO 15765-2 (ISO-TP) Single & Multi-Frame TX/RX Helper (Supports HS-CAN 500k and MS-CAN 125k)
static bool SendReceiveIsoTpOnBus_Locked(bool useMsCan, uint32_t txCanId, uint32_t expectedRxId,
                                         const std::vector<uint8_t>& reqPayload,
                                         std::vector<uint8_t>& outRespPayload, int timeoutMs = 450) {
    outRespPayload.clear();
    unsigned long chan = useMsCan ? g_vci.channelMsCan : g_vci.channelHsCan;
    unsigned long proto = useMsCan ? g_vci.msProtocol : g_vci.hsProtocol;
    if (!g_vci.isConnected || g_vci.isSimulator || !chan || !g_vci.PassThruWriteMsgs || !g_vci.PassThruReadMsgs) {
        return false;
    }
    if (reqPayload.empty()) return false;
    if (g_vci.readOnlySession && !IsIsoTpRequestAllowedInReadOnly(reqPayload)) {
        return false;
    }

    DrainRxBufferOnChannel_Locked(chan);

    auto matchRxId = [&](uint32_t rxId) -> bool {
        if (expectedRxId == 0) return true;
        if (expectedRxId > 0x7FF) return (rxId == expectedRxId) || ((expectedRxId & 0xFFFF) == 0 && (rxId & 0xFFFF0000) == expectedRxId);
        if (expectedRxId == 0x7E8) return (rxId >= 0x7E8 && rxId <= 0x7EF);
        return rxId == expectedRxId;
    };

    // Transmit: Single Frame vs Multi-Frame
    if (reqPayload.size() <= 7) {
        uint8_t sf[8] = {0};
        sf[0] = (uint8_t)reqPayload.size();
        for (size_t i = 0; i < reqPayload.size(); i++) sf[1 + i] = reqPayload[i];
        PASSTHRU_MSG txMsg;
        PackCanFrame(txMsg, txCanId, sf, 8, proto);
        unsigned long n = 1;
        if (g_vci.PassThruWriteMsgs(chan, &txMsg, &n, 200) != STATUS_NOERROR) return false;
    } else {
        uint16_t totalTx = (uint16_t)reqPayload.size();
        uint8_t ff[8] = {0};
        ff[0] = 0x10 | ((totalTx >> 8) & 0x0F);
        ff[1] = (uint8_t)(totalTx & 0xFF);
        for (int i = 0; i < 6; i++) ff[2 + i] = reqPayload[i];
        PASSTHRU_MSG ffMsg;
        PackCanFrame(ffMsg, txCanId, ff, 8, proto);
        unsigned long n = 1;
        if (g_vci.PassThruWriteMsgs(chan, &ffMsg, &n, 200) != STATUS_NOERROR) return false;

        // Wait for Flow Control (0x30)
        bool gotFc = false;
        uint8_t blockSize = 0, stMinMs = 5;
        auto fcStart = std::chrono::steady_clock::now();
        while (!gotFc && std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - fcStart).count() < 250) {
            PASSTHRU_MSG rx[10];
            unsigned long numRx = 10;
            if (g_vci.PassThruReadMsgs(chan, rx, &numRx, 30) == STATUS_NOERROR && numRx > 0) {
                for (unsigned long i = 0; i < numRx; i++) {
                    if (rx[i].DataSize < 7) continue;
                    uint32_t rxId = ((uint32_t)rx[i].Data[0] << 24) | ((uint32_t)rx[i].Data[1] << 16) | ((uint32_t)rx[i].Data[2] << 8) | (uint32_t)rx[i].Data[3];
                    if (matchRxId(rxId) && (rx[i].Data[4] & 0xF0) == 0x30) {
                        uint8_t fs = rx[i].Data[4] & 0x0F;
                        if (fs == 0x00) {
                            blockSize = rx[i].Data[5];
                            stMinMs = (rx[i].Data[6] <= 0x7F) ? rx[i].Data[6] : 1;
                            if (stMinMs < 2) stMinMs = 2;
                            gotFc = true;
                            break;
                        } else if (fs == 0x01) {
                            fcStart = std::chrono::steady_clock::now(); // FlowStatus WAIT
                        } else if (fs == 0x02) {
                            return false; // Overflow
                        }
                    }
                }
            }
        }
        if (!gotFc) return false;

        size_t offset = 6;
        uint8_t seq = 1;
        uint8_t blockSent = 0;
        while (offset < reqPayload.size()) {
            uint8_t cf[8] = {0};
            cf[0] = 0x20 | (seq & 0x0F);
            for (int i = 0; i < 7 && offset < reqPayload.size(); i++) {
                cf[1 + i] = reqPayload[offset++];
            }
            PASSTHRU_MSG cfMsg;
            PackCanFrame(cfMsg, txCanId, cf, 8, proto);
            unsigned long s = 1;
            if (g_vci.PassThruWriteMsgs(chan, &cfMsg, &s, 200) != STATUS_NOERROR) return false;
            seq = (seq + 1) & 0x0F;
            blockSent++;
            std::this_thread::sleep_for(std::chrono::milliseconds(stMinMs));

            if (blockSize > 0 && blockSent >= blockSize && offset < reqPayload.size()) {
                blockSent = 0;
                bool nextFc = false;
                auto bsStart = std::chrono::steady_clock::now();
                while (!nextFc && std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - bsStart).count() < 250) {
                    PASSTHRU_MSG rx[10];
                    unsigned long numRx = 10;
                    if (g_vci.PassThruReadMsgs(chan, rx, &numRx, 25) == STATUS_NOERROR && numRx > 0) {
                        for (unsigned long i = 0; i < numRx; i++) {
                            if (rx[i].DataSize < 7) continue;
                            uint32_t rxId = ((uint32_t)rx[i].Data[0] << 24) | ((uint32_t)rx[i].Data[1] << 16) | ((uint32_t)rx[i].Data[2] << 8) | (uint32_t)rx[i].Data[3];
                            if (matchRxId(rxId) && (rx[i].Data[4] & 0xF0) == 0x30) {
                                uint8_t fs = rx[i].Data[4] & 0x0F;
                                if (fs == 0x00) {
                                    blockSize = rx[i].Data[5];
                                    stMinMs = (rx[i].Data[6] <= 0x7F) ? rx[i].Data[6] : 1;
                                    if (stMinMs < 2) stMinMs = 2;
                                    nextFc = true;
                                    break;
                                } else if (fs == 0x01) {
                                    bsStart = std::chrono::steady_clock::now();
                                } else if (fs == 0x02) {
                                    return false;
                                }
                            }
                        }
                    }
                }
                if (!nextFc) return false;
            }
        }
    }

    // Receive: Single Frame or Multi-Frame
    bool receivingMulti = false;
    uint32_t lockedRxId = 0;
    uint16_t expectedTotal = 0;
    uint8_t expectedSeq = 1;
    uint8_t reqSid = reqPayload[0];

    auto start = std::chrono::steady_clock::now();
    while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count() < timeoutMs) {
        PASSTHRU_MSG rx[20];
        unsigned long numRx = 20;
        if (g_vci.PassThruReadMsgs(chan, rx, &numRx, 40) == STATUS_NOERROR && numRx > 0) {
            for (unsigned long i = 0; i < numRx; i++) {
                if (rx[i].DataSize < 6) continue;
                uint32_t rxId = ((uint32_t)rx[i].Data[0] << 24) | ((uint32_t)rx[i].Data[1] << 16) | ((uint32_t)rx[i].Data[2] << 8) | (uint32_t)rx[i].Data[3];
                if (!matchRxId(rxId)) continue;

                uint8_t pci = rx[i].Data[4];
                if (!receivingMulti && (pci & 0xF0) == 0x00) {
                    uint8_t sfLen = pci & 0x0F;
                    if (sfLen == 0 || (unsigned long)(5 + sfLen) > rx[i].DataSize) continue;
                    // Handle ResponsePending (0x7F reqSid 0x78)
                    if (sfLen >= 3 && rx[i].Data[5] == 0x7F && rx[i].Data[6] == reqSid && rx[i].Data[7] == 0x78) {
                        start = std::chrono::steady_clock::now();
                        continue;
                    }
                    // Verify matching positive response or negative response for THIS reqSid
                    uint8_t respSid = rx[i].Data[5];
                    if (respSid == 0x7F) {
                        if (sfLen < 3 || rx[i].Data[6] != reqSid) continue;
                    } else if (respSid != (uint8_t)(reqSid + 0x40)) {
                        continue;
                    }
                    for (uint8_t b = 0; b < sfLen; b++) outRespPayload.push_back(rx[i].Data[5 + b]);
                    return true;
                } else if (!receivingMulti && (pci & 0xF0) == 0x10) {
                    expectedTotal = ((pci & 0x0F) << 8) | rx[i].Data[5];
                    if (expectedTotal < 7 || rx[i].DataSize < 12) continue;
                    uint8_t respSid = rx[i].Data[6];
                    if (respSid == 0x7F) {
                        if (rx[i].Data[7] != reqSid) continue;
                    } else if (respSid != (uint8_t)(reqSid + 0x40)) {
                        continue;
                    }

                    for (int b = 6; b < 12 && outRespPayload.size() < expectedTotal; b++) {
                        outRespPayload.push_back(rx[i].Data[b]);
                    }
                    receivingMulti = true;
                    lockedRxId = rxId;
                    expectedSeq = 1;
                    start = std::chrono::steady_clock::now();

                    // Send Flow Control
                    uint32_t fcTxId = (txCanId == 0x7DF || txCanId == 0x18DB33F1)
                        ? ((rxId > 0x7FF) ? (0x18DA00F1 | ((rxId & 0xFF) << 8)) : (rxId - 8))
                        : txCanId;
                    uint8_t fc[8] = { 0x30, 0x00, 0x00, 0, 0, 0, 0, 0 };
                    PASSTHRU_MSG fcMsg;
                    PackCanFrame(fcMsg, fcTxId, fc, 8, proto);
                    unsigned long sent = 1;
                    g_vci.PassThruWriteMsgs(chan, &fcMsg, &sent, 100);
                } else if (receivingMulti && (pci & 0xF0) == 0x20) {
                    if (rxId != lockedRxId) continue;
                    uint8_t seq = pci & 0x0F;
                    if (seq != (expectedSeq & 0x0F)) continue;
                    expectedSeq++;
                    start = std::chrono::steady_clock::now();
                    for (unsigned long b = 5; b < rx[i].DataSize && outRespPayload.size() < expectedTotal; b++) {
                        outRespPayload.push_back(rx[i].Data[b]);
                    }
                    if (outRespPayload.size() >= expectedTotal) return true;
                }
            }
        }
    }
    return false;
}

static bool SendReceiveIsoTp_Locked(uint32_t txCanId, uint32_t expectedRxId,
                                    const std::vector<uint8_t>& reqPayload,
                                    std::vector<uint8_t>& outRespPayload, int timeoutMs = 450) {
    return SendReceiveIsoTpOnBus_Locked(false, txCanId, expectedRxId, reqPayload, outRespPayload, timeoutMs);
}

// ============================================================================
// Volvo D2-on-CAN Protocol Engine (Matches VehCom2 D2onCanApplication + D2ResponseInterpreter)
// TX ID: 0x000FFFFE (29-bit) | RX ID: Odd 29-bit CAN ID (rxId & 1 == 1)
// Framing: Single = 0xC8|len, First = 0x8F, Mid = 0x08|(idx&7), Last = 0x48|len
// ============================================================================
static bool SendReceiveD2_Locked(bool useMsCan, uint8_t ecuAddr,
                                 const std::vector<uint8_t>& serviceAndParams,
                                 std::vector<uint8_t>& outD2Payload, int timeoutMs = 260) {
    outD2Payload.clear();
    unsigned long chan = useMsCan ? g_vci.channelMsCan : g_vci.channelHsCan;
    unsigned long proto = useMsCan ? g_vci.msProtocol : g_vci.hsProtocol;
    if (!g_vci.isConnected || g_vci.isSimulator || !chan || !g_vci.PassThruWriteMsgs || !g_vci.PassThruReadMsgs) {
        return false;
    }
    if (serviceAndParams.empty()) return false;
    if (g_vci.readOnlySession && !IsD2RequestAllowedInReadOnly(serviceAndParams)) {
        return false;
    }

    std::vector<uint8_t> fullReq;
    fullReq.reserve(1 + serviceAndParams.size());
    fullReq.push_back(ecuAddr);
    fullReq.insert(fullReq.end(), serviceAndParams.begin(), serviceAndParams.end());

    uint8_t reqSrv = serviceAndParams[0];
    uint8_t reqBlockOffset = (serviceAndParams.size() > 1) ? serviceAndParams[1] : 0;

    DrainRxBufferOnChannel_Locked(chan);

    // D2onCanApplication::Send framing over 29-bit 0x000FFFFE
    size_t numFrames = (fullReq.size() + 6) / 7;
    for (size_t f = 0; f < numFrames; f++) {
        size_t chunkLen = 7;
        if (numFrames == 1) chunkLen = fullReq.size();
        else if (f == numFrames - 1) chunkLen = fullReq.size() - f * 7;

        uint8_t pci = 0;
        if (numFrames == 1) pci = (uint8_t)(0xC8 | (chunkLen & 0x07));
        else if (f == 0) pci = 0x8F;
        else if (f == numFrames - 1) pci = (uint8_t)(0x48 | (chunkLen & 0x07));
        else pci = (uint8_t)(0x08 | (f & 0x07));

        uint8_t frame[8] = { 0 };
        frame[0] = pci;
        for (size_t b = 0; b < chunkLen && (f * 7 + b) < fullReq.size(); b++) {
            frame[1 + b] = fullReq[f * 7 + b];
        }

        PASSTHRU_MSG txMsg;
        PackCanFrame(txMsg, 0x000FFFFE, frame, 8, proto);
        unsigned long n = 1;
        if (g_vci.PassThruWriteMsgs(chan, &txMsg, &n, 200) != STATUS_NOERROR) return false;
        if (numFrames > 1 && f + 1 < numFrames) {
            std::this_thread::sleep_for(std::chrono::milliseconds(4));
        }
    }

    // D2 RX reassembly (single, first, sequence-verified intermediate, last frames)
    bool receivingMulti = false;
    uint32_t lockedRxId = 0;
    uint8_t expectedD2Seq = 1;
    auto start = std::chrono::steady_clock::now();

    while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count() < timeoutMs) {
        PASSTHRU_MSG rx[20];
        unsigned long numRx = 20;
        if (g_vci.PassThruReadMsgs(chan, rx, &numRx, 35) == STATUS_NOERROR && numRx > 0) {
            for (unsigned long i = 0; i < numRx; i++) {
                if (rx[i].DataSize < 7) continue;
                uint32_t rxId = ((uint32_t)rx[i].Data[0] << 24) | ((uint32_t)rx[i].Data[1] << 16) | ((uint32_t)rx[i].Data[2] << 8) | (uint32_t)rx[i].Data[3];
                if ((rxId & 1U) == 0) continue; // Volvo D2 responses always have odd 29-bit CAN ID

                uint8_t pci = rx[i].Data[4];
                uint8_t frameType = pci & 0xC0;
                uint8_t msgType = (pci >> 3) & 0x07;
                bool isLast = (frameType == 0x40);
                if (!(msgType == 1 || msgType == 2 || (isLast && msgType == 0))) continue;

                if (!receivingMulti && frameType == 0xC0) {
                    // Single Frame
                    if (rx[i].Data[5] != ecuAddr) continue;
                    uint8_t sfLen = pci & 0x07;
                    if (sfLen < 2) continue;
                    uint8_t respSrv = rx[i].Data[6];
                    if (respSrv == 0x7E && rx[i].DataSize >= 8 && rx[i].Data[7] == reqSrv) {
                        // D2 General / Busy response
                        start = std::chrono::steady_clock::now();
                        continue;
                    }
                    if (respSrv == 0x7F && rx[i].DataSize >= 9 && rx[i].Data[7] == reqSrv) {
                        if (rx[i].Data[8] == 0x78) {
                            start = std::chrono::steady_clock::now();
                            continue;
                        }
                        for (uint8_t b = 0; b < sfLen && (unsigned long)(5 + b) < rx[i].DataSize; b++) {
                            outD2Payload.push_back(rx[i].Data[5 + b]);
                        }
                        return true;
                    }
                    if (respSrv != (uint8_t)(reqSrv + 0x40)) continue;
                    if (reqSrv == 0xB9 && (rx[i].DataSize < 8 || rx[i].Data[7] != reqBlockOffset)) continue;

                    for (uint8_t b = 0; b < sfLen && (unsigned long)(5 + b) < rx[i].DataSize; b++) {
                        outD2Payload.push_back(rx[i].Data[5 + b]);
                    }
                    return true;
                } else if (!receivingMulti && frameType == 0x80) {
                    // First Frame
                    if (rx[i].Data[5] != ecuAddr) continue;
                    uint8_t respSrv = rx[i].Data[6];
                    if (respSrv != (uint8_t)(reqSrv + 0x40) && !(respSrv == 0x7F && rx[i].DataSize >= 8 && rx[i].Data[7] == reqSrv)) continue;
                    if (respSrv == (uint8_t)(reqSrv + 0x40) && reqSrv == 0xB9 && (rx[i].DataSize < 8 || rx[i].Data[7] != reqBlockOffset)) continue;

                    receivingMulti = true;
                    lockedRxId = rxId;
                    expectedD2Seq = 1;
                    start = std::chrono::steady_clock::now();
                    for (unsigned long b = 5; b < 12 && b < rx[i].DataSize; b++) {
                        outD2Payload.push_back(rx[i].Data[b]);
                    }
                } else if (receivingMulti && rxId == lockedRxId && frameType == 0x00) {
                    // Intermediate Frame: validate 3-bit sequence counter (1..7, wrap mod 8)
                    if ((pci & 0x07) != expectedD2Seq) continue;
                    expectedD2Seq = (uint8_t)((expectedD2Seq + 1) & 0x07);
                    start = std::chrono::steady_clock::now();
                    for (unsigned long b = 5; b < 12 && b < rx[i].DataSize; b++) {
                        outD2Payload.push_back(rx[i].Data[b]);
                    }
                } else if (receivingMulti && rxId == lockedRxId && frameType == 0x40) {
                    // Last Frame: lower 3 bits hold final chunk byte count (0..7)
                    uint8_t lastLen = pci & 0x07;
                    for (uint8_t b = 0; b < lastLen && (unsigned long)(5 + b) < rx[i].DataSize; b++) {
                        outD2Payload.push_back(rx[i].Data[5 + b]);
                    }
                    return true;
                }
            }
        }
    }
    return false;
}

// Live OBD-II PID Query (Locked & Public Wrappers - Supports 29-bit and 11-bit CAN with Mode Cache)
static int g_lastObdMode = -1; // 0 = 29-bit 0x18DB33F1, 1 = 11-bit 0x7DF, 2 = 11-bit 0x7E0

static bool TryObd2PidMode_Locked(int mode, uint8_t pid, const uint8_t* payload, std::vector<uint8_t>& outData, DWORD timeoutMs) {
    std::vector<uint8_t> rx;
    uint32_t txId = (mode == 0) ? 0x18DB33F1U : ((mode == 1) ? 0x7DFU : 0x7E0U);
    uint32_t rxMask = (mode == 0) ? 0x18DA0000U : 0x7E8U;
    if (SendReceiveCan_Locked(txId, payload, 8, rxMask, 0x41, pid, rx, timeoutMs) && rx.size() >= 2 && rx[1] == 0x41) {
        outData = rx;
        g_lastObdMode = mode;
        return true;
    }
    return false;
}

static bool QueryObd2Pid_Locked(uint8_t pid, std::vector<uint8_t>& outData) {
    uint8_t payload[8] = { 0x02, 0x01, pid, 0x00, 0x00, 0x00, 0x00, 0x00 };
    if (g_lastObdMode >= 0 && g_lastObdMode <= 2) {
        if (TryObd2PidMode_Locked(g_lastObdMode, pid, payload, outData, 55)) return true;
    }
    for (int m = 0; m < 3; m++) {
        if (m == g_lastObdMode) continue;
        if (TryObd2PidMode_Locked(m, pid, payload, outData, 55)) return true;
    }
    return false;
}

static bool QueryObd2Pid(uint8_t pid, std::vector<uint8_t>& outData) {
    std::lock_guard<std::mutex> lock(g_vciMutex);
    return QueryObd2Pid_Locked(pid, outData);
}

// Shared Volvo VIN Decoder (P1, P2, P3 & V40 II)
static void DecodeVolvoVinInfo(const std::string& vin, std::string& model, std::string& platform,
                               std::string& engineType, std::string& fuel, int& cylinders,
                               bool& hasEPB, bool& hasDPF, bool& hasAWD, bool& hasBMS, int& year) {
    model = "Volvo V50";
    platform = "P1";
    engineType = "1.6D Turbo Diesel (D4164T)";
    fuel = "Diesel";
    cylinders = 4;
    hasEPB = false;
    hasDPF = true;
    hasAWD = false;
    hasBMS = false;
    year = 2010;

    if (vin.length() >= 10) {
        std::string series = vin.substr(3, 2);
        // P1 Platform (Ford C1)
        if (series == "MS") { model = "Volvo S40 II"; platform = "P1"; hasEPB = false; }
        else if (series == "MW") { model = "Volvo V50"; platform = "P1"; hasEPB = false; }
        else if (series == "MK") { model = "Volvo C30"; platform = "P1"; hasEPB = false; }
        else if (series == "MC") { model = "Volvo C70 II"; platform = "P1"; hasEPB = false; }
        else if (series == "MV") { model = "Volvo V40 II"; platform = "P1"; hasEPB = false; hasBMS = true; } // Ford Global C / C1
        // P2 Platform
        else if (series == "RS") { model = "Volvo S60 I"; platform = "P2"; hasEPB = false; }
        else if (series == "SW") { model = "Volvo V70 II"; platform = "P2"; hasEPB = false; }
        else if (series == "SZ") { model = "Volvo XC70 II"; platform = "P2"; hasEPB = false; hasAWD = true; }
        else if (series == "TS") { model = "Volvo S80 I"; platform = "P2"; hasEPB = false; }
        else if (series == "CM" || series == "CZ" || series == "CN" || series == "CT") { model = "Volvo XC90 I"; platform = "P2"; hasEPB = false; hasAWD = true; }
        // P3 Platform (EUCD)
        else if (series == "FS") { model = "Volvo S60 II"; platform = "P3"; hasEPB = true; hasBMS = true; }
        else if (series == "FW") { model = "Volvo V60"; platform = "P3"; hasEPB = true; hasBMS = true; }
        else if (series == "DZ") { model = "Volvo XC60"; platform = "P3"; hasEPB = true; hasAWD = true; hasBMS = true; }
        else if (series == "AS" || series == "AR") { model = "Volvo S80 II"; platform = "P3"; hasEPB = true; hasBMS = true; }
        else if (series == "BW") { model = "Volvo V70 III"; platform = "P3"; hasEPB = true; hasBMS = true; }
        else if (series == "BZ") { model = "Volvo XC70 III"; platform = "P3"; hasEPB = true; hasAWD = true; hasBMS = true; }

        // Decode model year (VIN[9]) before engine flags so year-dependent checks (e.g. D5 DPF >= 2006) use the actual model year
        char yChar = vin[9];
        if (yChar >= '1' && yChar <= '9') year = 2000 + (yChar - '0');
        else if (yChar >= 'A' && yChar <= 'Y') year = 2010 + (yChar - 'A');

        std::string eng = vin.substr(5, 2);
        if (eng == "76" || eng == "84") {
            engineType = (eng == "76") ? "1.6D Turbo Diesel (D4164T)" : "1.6 DRIVe / D2 (D4162T)";
            fuel = "Diesel"; cylinders = 4; hasDPF = true;
        } else if (eng == "75" || eng == "80") {
            engineType = "2.0D Turbo Diesel (D4204T)"; fuel = "Diesel"; cylinders = 4; hasDPF = true;
        } else if (eng == "69" || eng == "71" || eng == "77" || eng == "79") {
            engineType = "2.4 D5 Turbo Diesel"; fuel = "Diesel"; cylinders = 5; hasDPF = (year >= 2006);
        } else if (eng == "68" || eng == "67") {
            engineType = "2.5T / T5 Turbo Petrol"; fuel = "Petrol"; cylinders = 5; hasDPF = false;
        } else if (eng == "38" || eng == "43" || eng == "20" || eng == "21") {
            engineType = "1.6i / 1.8i / 2.0i Petrol"; fuel = "Petrol"; cylinders = 4; hasDPF = false;
        }
    }
}

static std::string DecodeVolvoBcdPartNumber(const std::vector<uint8_t>& buf, size_t bcdOff, size_t bcdLen, size_t asciiOff, size_t asciiLen) {
    if (buf.size() < asciiOff + asciiLen || bcdLen == 0) return "";
    bool allZero = true;
    std::string numStr;
    for (size_t i = 0; i < bcdLen; i++) {
        uint8_t b = buf[bcdOff + i];
        if ((b >> 4) > 9 || (b & 0x0F) > 9) return "";
        if (b != 0) allZero = false;
        char hx[4]; sprintf(hx, "%02X", b);
        numStr += hx;
    }
    if (allZero) return "";
    while (numStr.size() > 8 && numStr.rfind("00", 0) == 0) {
        numStr.erase(0, 2);
    }
    std::string suffix;
    for (size_t i = 0; i < asciiLen; i++) {
        uint8_t c = buf[asciiOff + i];
        if (c >= 0x21 && c <= 0x7E) suffix += (char)c;
    }
    return suffix.empty() ? numStr : (numStr + " " + suffix);
}

// Read Full 17-Character VIN from Physical Vehicle (Volvo D2 0xB9/0xB8 + UDS 0x22 F1 90 + OBD Mode 09 PID 02)
static std::string ReadPhysicalVin_Locked() {
    if (!g_vci.isConnected || g_vci.isSimulator || !g_vci.channelHsCan) return "";

    auto extractVin = [](const std::vector<uint8_t>& resp, size_t skipHeaderBytes) -> std::string {
        if (resp.size() < skipHeaderBytes + 17) return "";
        std::string candidate;
        for (size_t i = skipHeaderBytes; i < resp.size() && candidate.length() < 17; i++) {
            char c = (char)resp[i];
            if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z')) candidate += c;
        }
        if (candidate.length() == 17) {
            if (candidate.rfind("YV1", 0) == 0 || candidate.rfind("YV4", 0) == 0) {
                return candidate;
            }
            std::string rev(candidate.rbegin(), candidate.rend());
            if (rev.rfind("YV1", 0) == 0 || rev.rfind("YV4", 0) == 0) {
                return rev;
            }
        }
        return "";
    };

    std::vector<uint8_t> resp;
    // 1. Volvo P1/P2 D2-on-CAN (0x000FFFFE) Read VIN via CEM (0x40 P1, 0x50 P2) and ECM (0x7A, 0x11)
    const uint8_t d2VinNodes[4] = { 0x40, 0x50, 0x7A, 0x11 };
    for (int i = 0; i < 4; i++) {
        if (SendReceiveD2_Locked(false, d2VinNodes[i], { 0xB9, 0xF0 }, resp, 220) && resp.size() >= 20 && resp[1] == 0xF9) {
            std::string v = extractVin(resp, 3);
            if (!v.empty()) return v;
        }
        if (!g_vci.readOnlySession &&
            SendReceiveD2_Locked(false, d2VinNodes[i], { 0xB8 }, resp, 220) && resp.size() >= 19 && resp[1] == 0xF8) {
            std::string v = extractVin(resp, 2);
            if (!v.empty()) return v;
        }
    }
    // 1b. Strictly read-only MS-CAN fallback for MY2011-2012 P1 PJB (D2 address 0x4F)
    // NOTE: Service 0xB8 is intentionally NEVER sent on PJB 0x4F (VIDA 3420 classifies 0xB8 as Write Data Block By Offset).
    if (g_vci.hasMsCan) {
        if (SendReceiveD2_Locked(true, 0x4F, { 0xB9, 0xFB }, resp, 260) && resp.size() >= 20 && resp[1] == 0xF9 && resp[2] == 0xFB) {
            LatchReadOnlySession_Locked("PJB_0x4F_MS_CAN");
            std::string v = extractVin(resp, 3);
            if (!v.empty()) return v;
        }
        if (SendReceiveD2_Locked(true, 0x4F, { 0xB9, 0xF0 }, resp, 260) && resp.size() >= 11 && resp[1] == 0xF9 && resp[2] == 0xF0) {
            LatchReadOnlySession_Locked("PJB_0x4F_MS_CAN");
            std::string v = extractVin(resp, 3);
            if (!v.empty()) return v;
        }
    }
    // 2. P3/UDS 0x22 F1 90 on CEM (0x726 -> 0x72E) and ECM (0x7E0 -> 0x7E8)
    if (SendReceiveIsoTp_Locked(0x726, 0x72E, { 0x22, 0xF1, 0x90 }, resp, 350) && resp.size() >= 20 && resp[0] == 0x62) {
        std::string v = extractVin(resp, 3);
        if (!v.empty()) return v;
    }
    if (SendReceiveIsoTp_Locked(0x7E0, 0x7E8, { 0x22, 0xF1, 0x90 }, resp, 350) && resp.size() >= 20 && resp[0] == 0x62) {
        std::string v = extractVin(resp, 3);
        if (!v.empty()) return v;
    }
    // 3. OBD-II Mode 09 PID 02 via 29-bit broadcast (0x18DB33F1), 11-bit broadcast (0x7DF), and ECM (0x7E0)
    if (SendReceiveIsoTp_Locked(0x18DB33F1, 0x18DA0000, { 0x09, 0x02 }, resp, 450) && resp.size() >= 20 && resp[0] == 0x49) {
        std::string v = extractVin(resp, 3);
        if (!v.empty()) return v;
    }
    if (SendReceiveIsoTp_Locked(0x7DF, 0x7E8, { 0x09, 0x02 }, resp, 450) && resp.size() >= 20 && resp[0] == 0x49) {
        std::string v = extractVin(resp, 3);
        if (!v.empty()) return v;
    }
    if (SendReceiveIsoTp_Locked(0x7E0, 0x7E8, { 0x09, 0x02 }, resp, 450) && resp.size() >= 20 && resp[0] == 0x49) {
        std::string v = extractVin(resp, 3);
        if (!v.empty()) return v;
    }

    return "";
}

// Platform Compatibility Validator (Exact parity with UI hiddenFeatures: P2=52, P1=56, P3=67, Total=68)
static bool IsFeatureSupportedOnPlatform(const std::string& feature, const std::string& platform) {
    if (platform == "ALL" || platform.empty()) return true;

    static const std::set<std::string> p2_unsupported = {
        "LANE_CHANGE_FLASH", "AUTO_HIGH_BEAM", "CORNERING_LIGHTS", "KEYLESS_DRIVE",
        "HEATED_STEERING", "GEAR_SHIFT_INDICATOR", "DIM_THEME", "REAR_CAMERA",
        "CITY_SAFETY", "LANE_DEPARTURE", "HILL_START_ASSIST", "STEERING_FORCE",
        "START_STOP_SYSTEM", "PADDLE_SHIFTERS", "BATTERY_TYPE_BMS", "REAR_SEAT_BELT_REMINDER"
    };

    static const std::set<std::string> p1_unsupported = {
        "AUTO_HIGH_BEAM", "CORNERING_LIGHTS", "REAR_HEATED_SEATS", "HEATED_STEERING",
        "DIM_THEME", "REAR_CAMERA", "CITY_SAFETY", "LANE_DEPARTURE",
        "STEERING_FORCE", "START_STOP_SYSTEM", "PADDLE_SHIFTERS", "AWD_HALDEX_MODE"
    };

    static const std::set<std::string> p3_unsupported = {
        "TRIP_COMPUTER"
    };

    if (platform == "P2" && p2_unsupported.count(feature)) return false;
    if (platform == "P1" && p1_unsupported.count(feature)) return false;
    if (platform == "P3" && p3_unsupported.count(feature)) return false;
    return true;
}

struct RegistryDevice {
    std::string name;
    std::string vendor;
    std::string functionLibrary;
};

// Scan Windows Registry (HKLM WOW64_32KEY + HKCU) & local teensy_j2534.dll for J2534 Devices
std::vector<RegistryDevice> EnumerateJ2534Devices() {
    std::vector<RegistryDevice> list;
    auto insertUnique = [&](const RegistryDevice& dev) {
        for (const auto& existing : list) {
            if (_stricmp(existing.functionLibrary.c_str(), dev.functionLibrary.c_str()) == 0) {
                return;
            }
        }
        bool isTeensy = (dev.name.find("Teensy") != std::string::npos || dev.functionLibrary.find("teensy_j2534") != std::string::npos);
        bool isMongoose = (dev.name.find("Mongoose") != std::string::npos || dev.functionLibrary.find("monpj432") != std::string::npos);
        if (isTeensy) {
            list.insert(list.begin(), dev);
        } else if (isMongoose) {
            size_t pos = 0;
            while (pos < list.size() && (list[pos].name.find("Teensy") != std::string::npos || list[pos].functionLibrary.find("teensy_j2534") != std::string::npos)) {
                pos++;
            }
            list.insert(list.begin() + (ptrdiff_t)pos, dev);
        } else {
            list.push_back(dev);
        }
    };

    auto scanHive = [&](HKEY rootKey, REGSAM extraSam) {
        HKEY hKey = NULL;
        if (RegOpenKeyExA(rootKey, "SOFTWARE\\PassThruSupport.04.04", 0, KEY_READ | extraSam, &hKey) == ERROR_SUCCESS) {
            char subKeyName[256];
            DWORD index = 0;
            DWORD subKeyLen = sizeof(subKeyName);

            while (RegEnumKeyExA(hKey, index, subKeyName, &subKeyLen, NULL, NULL, NULL, NULL) == ERROR_SUCCESS) {
                HKEY hSubKey = NULL;
                if (RegOpenKeyExA(hKey, subKeyName, 0, KEY_READ | extraSam, &hSubKey) == ERROR_SUCCESS) {
                    char nameBuf[256] = {0};
                    char vendorBuf[256] = {0};
                    char dllBuf[512] = {0};
                    DWORD size = sizeof(nameBuf);

                    RegQueryValueExA(hSubKey, "Name", NULL, NULL, (LPBYTE)nameBuf, &size);
                    size = sizeof(vendorBuf);
                    RegQueryValueExA(hSubKey, "Vendor", NULL, NULL, (LPBYTE)vendorBuf, &size);
                    size = sizeof(dllBuf);
                    RegQueryValueExA(hSubKey, "FunctionLibrary", NULL, NULL, (LPBYTE)dllBuf, &size);

                    if (strlen(dllBuf) > 0) {
                        DWORD attr = GetFileAttributesA(dllBuf);
                        if (attr != INVALID_FILE_ATTRIBUTES && !(attr & FILE_ATTRIBUTE_DIRECTORY)) {
                            RegistryDevice dev;
                            dev.name = (strlen(nameBuf) > 0) ? nameBuf : subKeyName;
                            dev.vendor = (strlen(vendorBuf) > 0) ? vendorBuf : "J2534 PassThru";
                            dev.functionLibrary = dllBuf;
                            insertUnique(dev);
                        }
                    }
                    RegCloseKey(hSubKey);
                }
                index++;
                subKeyLen = sizeof(subKeyName);
            }
            RegCloseKey(hKey);
        }
    };

    // Check portable teensy_j2534.dll next to executable first
    char exePath[MAX_PATH] = {0};
    if (GetModuleFileNameA(NULL, exePath, MAX_PATH) > 0) {
        std::string dir(exePath);
        size_t slash = dir.find_last_of("\\/");
        if (slash != std::string::npos) {
            std::string teensyDll = dir.substr(0, slash + 1) + "teensy_j2534.dll";
            DWORD attr = GetFileAttributesA(teensyDll.c_str());
            if (attr != INVALID_FILE_ATTRIBUTES && !(attr & FILE_ATTRIBUTE_DIRECTORY)) {
                RegistryDevice tdev;
                tdev.name = "Teensy 4.0 Dual-CAN J2534 (HS/MS-CAN)";
                tdev.vendor = "PJRC / Volvo Suite";
                tdev.functionLibrary = teensyDll;
                insertUnique(tdev);
            }
        }
    }

    scanHive(HKEY_LOCAL_MACHINE, KEY_WOW64_32KEY);
    scanHive(HKEY_CURRENT_USER, 0);
    return list;
}

// Helper to unescape JSON strings
static std::string UnescapeJsonString(const std::string& in) {
    std::string out;
    for (size_t i = 0; i < in.length(); i++) {
        if (in[i] == '\\' && i + 1 < in.length()) {
            if (in[i+1] == '\\') { out += '\\'; i++; }
            else if (in[i+1] == '"') { out += '"'; i++; }
            else if (in[i+1] == '/') { out += '/'; i++; }
            else { out += in[i]; }
        } else {
            out += in[i];
        }
    }
    return out;
}

// Measure Battery Voltage directly from J2534 Hardware (READ_VBATT = 0x03) or ECM OBD Mode 01 PID 0x42 (29-bit & 11-bit)
static double ReadHardwareBatteryVoltage_Locked() {
    if (!g_vci.isConnected || g_vci.isSimulator || !g_vci.channelHsCan) return 0.0;
    unsigned long vbatt_mv = 0;
    double batt = 0.0;
    if (g_vci.PassThruIoctl && g_vci.PassThruIoctl(g_vci.deviceId, READ_VBATT, NULL, &vbatt_mv) == STATUS_NOERROR && vbatt_mv > 0) {
        batt = vbatt_mv / 1000.0;
        if (batt > 24.0 && batt < 45.0) {
            // DrewTech MongoosePro JLR internal 3:1 ADC attenuation correction
            batt = batt / 3.0;
        }
    }
    if (batt <= 0.0) {
        std::vector<uint8_t> rxV;
        uint8_t p42[8] = { 0x02, 0x01, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00 };
        if (SendReceiveCan_Locked(0x18DB33F1, p42, 8, 0x18DA0000, 0x41, 0x42, rxV, 120) && rxV.size() >= 5) {
            batt = ((rxV[3] * 256) + rxV[4]) / 1000.0;
        } else if (SendReceiveCan_Locked(0x7DF, p42, 8, 0x7E8, 0x41, 0x42, rxV, 120) && rxV.size() >= 5) {
            batt = ((rxV[3] * 256) + rxV[4]) / 1000.0;
        } else if (SendReceiveCan_Locked(0x7E0, p42, 8, 0x7E8, 0x41, 0x42, rxV, 120) && rxV.size() >= 5) {
            batt = ((rxV[3] * 256) + rxV[4]) / 1000.0;
        }
    }
    return batt;
}

// Send one-shot Volvo D2 KeepDiagSession broadcast (0x000FFFFE: D8 00 00 00 00 00 00 00) on HS-CAN & MS-CAN
static void SendD2KeepAliveBurst_Locked() {
    if (!g_vci.PassThruWriteMsgs || g_vci.isSimulator) return;
    static const uint8_t keepPayload[8] = { 0xD8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    if (g_vci.channelHsCan) {
        PASSTHRU_MSG m;
        PackCanFrame(m, 0x000FFFFE, keepPayload, 8, g_vci.hsProtocol);
        unsigned long n = 1;
        g_vci.PassThruWriteMsgs(g_vci.channelHsCan, &m, &n, 100);
    }
    if (g_vci.hasMsCan && g_vci.channelMsCan) {
        PASSTHRU_MSG m;
        PackCanFrame(m, 0x000FFFFE, keepPayload, 8, g_vci.msProtocol);
        unsigned long n = 1;
        g_vci.PassThruWriteMsgs(g_vci.channelMsCan, &m, &n, 100);
    }
}

// Start hardware-timed 4000ms D2 KeepDiagSession (Matches VehCom2 DiagnosticSessionKeeper)
static void StartD2KeepDiagSession_Locked() {
    g_vci.keepAliveActive = false;
    g_vci.periodicHsKeepId = 0;
    g_vci.periodicMsKeepId = 0;
    static const uint8_t keepPayload[8] = { 0xD8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };

    if (g_vci.PassThruStartPeriodicMsg) {
        if (g_vci.channelHsCan) {
            PASSTHRU_MSG m;
            PackCanFrame(m, 0x000FFFFE, keepPayload, 8, g_vci.hsProtocol);
            if (g_vci.PassThruStartPeriodicMsg(g_vci.channelHsCan, &m, &g_vci.periodicHsKeepId, 4000) == STATUS_NOERROR) {
                g_vci.keepAliveActive = true;
            }
        }
        if (g_vci.hasMsCan && g_vci.channelMsCan) {
            PASSTHRU_MSG m;
            PackCanFrame(m, 0x000FFFFE, keepPayload, 8, g_vci.msProtocol);
            if (g_vci.PassThruStartPeriodicMsg(g_vci.channelMsCan, &m, &g_vci.periodicMsKeepId, 4000) == STATUS_NOERROR) {
                g_vci.keepAliveActive = true;
            }
        }
    }
    SendD2KeepAliveBurst_Locked();
}

// Early 1999-2004 Volvo P2 Diagnostic Relay Opener over K-Line Pin 7 (ISO9141 10400 bps: 84 40 13 B2 F0 03 every 2000ms)
static void StartP2KLineRelayOpener_Locked() {
    if (!g_vci.hasKLine || !g_vci.channelKLine || g_vci.p2RelayActive) return;
    static const uint8_t openRelay[6] = { 0x84, 0x40, 0x13, 0xB2, 0xF0, 0x03 };
    PASSTHRU_MSG rm;
    memset(&rm, 0, sizeof(rm));
    rm.ProtocolID = ISO9141;
    rm.DataSize = 6;
    memcpy(rm.Data, openRelay, 6);

    if (g_vci.PassThruWriteMsgs) {
        unsigned long n = 1;
        g_vci.PassThruWriteMsgs(g_vci.channelKLine, &rm, &n, 200);
    }
    if (g_vci.PassThruStartPeriodicMsg) {
        g_vci.PassThruStartPeriodicMsg(g_vci.channelKLine, &rm, &g_vci.periodicKLineRelayId, 2000);
    }
    g_vci.p2RelayActive = true;
    std::this_thread::sleep_for(std::chrono::milliseconds(350));
}

static void StopP2KLineRelayOpener_Locked() {
    if (!g_vci.p2RelayActive) return;
    if (g_vci.PassThruStopPeriodicMsg && g_vci.channelKLine && g_vci.periodicKLineRelayId) {
        g_vci.PassThruStopPeriodicMsg(g_vci.channelKLine, g_vci.periodicKLineRelayId);
        g_vci.periodicKLineRelayId = 0;
    }
    if (g_vci.PassThruWriteMsgs && g_vci.channelKLine) {
        static const uint8_t closeRelay[6] = { 0x84, 0x40, 0x13, 0xB2, 0xF0, 0x00 };
        PASSTHRU_MSG cm;
        memset(&cm, 0, sizeof(cm));
        cm.ProtocolID = ISO9141;
        cm.DataSize = 6;
        memcpy(cm.Data, closeRelay, 6);
        unsigned long n = 1;
        g_vci.PassThruWriteMsgs(g_vci.channelKLine, &cm, &n, 200);
    }
    g_vci.p2RelayActive = false;
}

static void DisconnectVci_Locked() {
    if (!g_vci.isConnected && !g_vci.hDll) return;

    StopP2KLineRelayOpener_Locked();

    if (g_vci.PassThruStopPeriodicMsg) {
        if (g_vci.channelHsCan && g_vci.periodicHsKeepId) {
            g_vci.PassThruStopPeriodicMsg(g_vci.channelHsCan, g_vci.periodicHsKeepId);
            g_vci.periodicHsKeepId = 0;
        }
        if (g_vci.channelMsCan && g_vci.periodicMsKeepId) {
            g_vci.PassThruStopPeriodicMsg(g_vci.channelMsCan, g_vci.periodicMsKeepId);
            g_vci.periodicMsKeepId = 0;
        }
    }
    if (g_vci.PassThruStopMsgFilter) {
        if (g_vci.channelHsCan) {
            if (g_vci.filterId29) { g_vci.PassThruStopMsgFilter(g_vci.channelHsCan, g_vci.filterId29); g_vci.filterId29 = 0; }
            if (g_vci.filterId29Obd) { g_vci.PassThruStopMsgFilter(g_vci.channelHsCan, g_vci.filterId29Obd); g_vci.filterId29Obd = 0; }
            if (g_vci.filterId11) { g_vci.PassThruStopMsgFilter(g_vci.channelHsCan, g_vci.filterId11); g_vci.filterId11 = 0; }
        }
        if (g_vci.channelMsCan) {
            if (g_vci.filterMs29) { g_vci.PassThruStopMsgFilter(g_vci.channelMsCan, g_vci.filterMs29); g_vci.filterMs29 = 0; }
            if (g_vci.filterMs11) { g_vci.PassThruStopMsgFilter(g_vci.channelMsCan, g_vci.filterMs11); g_vci.filterMs11 = 0; }
        }
        if (g_vci.channelKLine && g_vci.filterKLine) {
            g_vci.PassThruStopMsgFilter(g_vci.channelKLine, g_vci.filterKLine);
            g_vci.filterKLine = 0;
        }
    }
    if (g_vci.PassThruDisconnect) {
        if (g_vci.channelHsCan) { g_vci.PassThruDisconnect(g_vci.channelHsCan); g_vci.channelHsCan = 0; }
        if (g_vci.channelMsCan) { g_vci.PassThruDisconnect(g_vci.channelMsCan); g_vci.channelMsCan = 0; }
        if (g_vci.channelKLine) { g_vci.PassThruDisconnect(g_vci.channelKLine); g_vci.channelKLine = 0; }
    }
    if (g_vci.PassThruClose && g_vci.deviceId) {
        g_vci.PassThruClose(g_vci.deviceId);
        g_vci.deviceId = 0;
    }
    if (g_vci.hDll) {
        FreeLibrary(g_vci.hDll);
        g_vci.hDll = NULL;
    }
    g_vci.hasMsCan = false;
    g_vci.hasKLine = false;
    g_vci.keepAliveActive = false;
    g_vci.p2RelayActive = false;
    g_vci.isConnected = false;
    g_vci.isSimulator = false;
    g_vci.readOnlySession = false;
    g_vci.readOnlyReason.clear();
}

static void DisconnectVci() {
    std::lock_guard<std::mutex> lock(g_vciMutex);
    DisconnectVci_Locked();
}

// Connect to VCI
bool ConnectVci(const std::string& targetInput, const std::string& profileHint, std::string& outMsg, double& outVoltage, bool forceReadOnly = false) {
    std::lock_guard<std::mutex> lock(g_vciMutex);

    std::string target = UnescapeJsonString(targetInput);

    if (g_vci.isConnected) {
        DisconnectVci_Locked();
    }
    g_vci.readOnlySession = false;
    g_vci.readOnlyReason.clear();
    if (forceReadOnly) {
        LatchReadOnlySession_Locked("USER_REQUESTED_READ_ONLY");
    }

    std::vector<RegistryDevice> devices = EnumerateJ2534Devices();
    std::string dllPath = "";

    if (target == "sim") {
        g_vci.isSimulator = true;
        g_vci.isConnected = true;
        g_vci.deviceName = "Volvo DiCE Simulator (Dual-Bus Virtual Car)";
        outVoltage = 12.8;
        outMsg = "Connected to internal Volvo Dual-Bus Simulator.";
        return true;
    } else if (target.empty() && !devices.empty()) {
        dllPath = devices[0].functionLibrary;
        g_vci.deviceName = devices[0].name;
    } else {
        for (const auto& d : devices) {
            if (d.name == target || d.functionLibrary == target ||
                d.name.find(target) != std::string::npos || target.find(d.name) != std::string::npos ||
                (target.find("Teensy") != std::string::npos && d.name.find("Teensy") != std::string::npos) ||
                (target.find("teensy_j2534") != std::string::npos && d.functionLibrary.find("teensy_j2534") != std::string::npos) ||
                (target.find("Mongoose") != std::string::npos && d.name.find("Mongoose") != std::string::npos) ||
                (target.find("monpj432") != std::string::npos && d.functionLibrary.find("monpj432") != std::string::npos)) {
                dllPath = d.functionLibrary;
                g_vci.deviceName = d.name;
                break;
            }
        }
    }

    if (dllPath.empty()) {
        dllPath = target;
        g_vci.deviceName = target;
    }

    HMODULE h = LoadLibraryA(dllPath.c_str());
    if (!h) {
        outVoltage = 0.0;
        outMsg = "Failed to load hardware driver DLL: " + dllPath + " (Err=" + std::to_string(GetLastError()) + ")";
        return false;
    }

    g_vci.hDll = h;
    g_vci.PassThruOpen = (PTOPEN)GetProcAddress(h, "PassThruOpen");
    g_vci.PassThruClose = (PTCLOSE)GetProcAddress(h, "PassThruClose");
    g_vci.PassThruConnect = (PTCONNECT)GetProcAddress(h, "PassThruConnect");
    g_vci.PassThruDisconnect = (PTDISCONNECT)GetProcAddress(h, "PassThruDisconnect");
    g_vci.PassThruReadMsgs = (PTREADMSGS)GetProcAddress(h, "PassThruReadMsgs");
    g_vci.PassThruWriteMsgs = (PTWRITEMSGS)GetProcAddress(h, "PassThruWriteMsgs");
    g_vci.PassThruStartMsgFilter = (PTSTARTMSGFILTER)GetProcAddress(h, "PassThruStartMsgFilter");
    g_vci.PassThruStopMsgFilter = (PTSTOPMSGFILTER)GetProcAddress(h, "PassThruStopMsgFilter");
    g_vci.PassThruStartPeriodicMsg = (PTSTARTPERIODICMSG)GetProcAddress(h, "PassThruStartPeriodicMsg");
    g_vci.PassThruStopPeriodicMsg = (PTSTOPPERIODICMSG)GetProcAddress(h, "PassThruStopPeriodicMsg");
    g_vci.PassThruIoctl = (PTIOCTL)GetProcAddress(h, "PassThruIoctl");

    if (!g_vci.PassThruOpen || !g_vci.PassThruConnect || !g_vci.PassThruWriteMsgs || !g_vci.PassThruReadMsgs || !g_vci.PassThruStartMsgFilter) {
        FreeLibrary(h);
        g_vci.hDll = NULL;
        outVoltage = 0.0;
        outMsg = "Incomplete J2534 function export table in DLL.";
        return false;
    }

    long status = g_vci.PassThruOpen(NULL, &g_vci.deviceId);
    if (status != STATUS_NOERROR) {
        FreeLibrary(h);
        g_vci.hDll = NULL;
        outVoltage = 0.0;
        outMsg = "Hardware PassThruOpen returned error: " + std::to_string(status);
        return false;
    }

    // 1. Connect HS-CAN (500 kbps, Pins 6 & 14): prefer CAN_ID_BOTH (11-bit + 29-bit), then CAN_29BIT_ID, then 11-bit
    g_vci.hsProtocol = CAN;
    status = g_vci.PassThruConnect(g_vci.deviceId, CAN, CAN_ID_BOTH, 500000, &g_vci.channelHsCan);
    if (status != STATUS_NOERROR) {
        status = g_vci.PassThruConnect(g_vci.deviceId, CAN, CAN_29BIT_ID, 500000, &g_vci.channelHsCan);
    }
    if (status != STATUS_NOERROR) {
        status = g_vci.PassThruConnect(g_vci.deviceId, CAN, 0, 500000, &g_vci.channelHsCan);
    }

    if (status != STATUS_NOERROR) {
        g_vci.PassThruClose(g_vci.deviceId);
        FreeLibrary(h);
        g_vci.hDll = NULL;
        outVoltage = 0.0;
        outMsg = "PassThruConnect to HS-CAN (500 kbps) failed: " + std::to_string(status);
        return false;
    }

    // Apply VehCom2 HS-CAN timing settings (LOOPBACK=0, BIT_SAMPLE_POINT=80) if supported by adapter
    if (g_vci.PassThruIoctl) {
        SCONFIG hsCfg[2] = { { CFG_LOOPBACK, 0 }, { CFG_BIT_SAMPLE_POINT, 80 } };
        SCONFIG_LIST hsList = { 2, hsCfg };
        g_vci.PassThruIoctl(g_vci.channelHsCan, SET_CONFIG, &hsList, NULL);
    }

    // Install Hardware Diagnostic Filters (Matches VehCom2 J2534TesterFilter: blocks normal car telemetry noise in adapter FIFO)
    // 1a. 29-bit Volvo D2 Filter: odd CAN IDs only (mask=0x00000001, pattern=0x00000001)
    PASSTHRU_MSG mask29 = {0}, pattern29 = {0};
    mask29.ProtocolID = CAN; mask29.TxFlags = CAN_29BIT_ID; mask29.DataSize = 4; mask29.Data[3] = 0x01;
    pattern29.ProtocolID = CAN; pattern29.TxFlags = CAN_29BIT_ID; pattern29.DataSize = 4; pattern29.Data[3] = 0x01;
    if (g_vci.PassThruStartMsgFilter(g_vci.channelHsCan, PASS_FILTER, &mask29, &pattern29, NULL, &g_vci.filterId29) != STATUS_NOERROR) {
        mask29.Data[3] = 0x00; pattern29.Data[3] = 0x00;
        g_vci.PassThruStartMsgFilter(g_vci.channelHsCan, PASS_FILTER, &mask29, &pattern29, NULL, &g_vci.filterId29);
    }
    // 1b. 29-bit OBD-II Filter: 0x18DAxxxx replies (mask=0x1FFF0000, pattern=0x18DA0000)
    PASSTHRU_MSG maskObd29 = {0}, patternObd29 = {0};
    maskObd29.ProtocolID = CAN; maskObd29.TxFlags = CAN_29BIT_ID; maskObd29.DataSize = 4;
    maskObd29.Data[0] = 0x1F; maskObd29.Data[1] = 0xFF;
    patternObd29.ProtocolID = CAN; patternObd29.TxFlags = CAN_29BIT_ID; patternObd29.DataSize = 4;
    patternObd29.Data[0] = 0x18; patternObd29.Data[1] = 0xDA;
    g_vci.PassThruStartMsgFilter(g_vci.channelHsCan, PASS_FILTER, &maskObd29, &patternObd29, NULL, &g_vci.filterId29Obd);

    // 1c. 11-bit UDS/OBD Diagnostic Filter: 0x700-0x7FF only (mask=0x00000700, pattern=0x00000700)
    PASSTHRU_MSG mask11 = {0}, pattern11 = {0};
    mask11.ProtocolID = CAN; mask11.TxFlags = 0; mask11.DataSize = 4; mask11.Data[2] = 0x07;
    pattern11.ProtocolID = CAN; pattern11.TxFlags = 0; pattern11.DataSize = 4; pattern11.Data[2] = 0x07;
    if (g_vci.PassThruStartMsgFilter(g_vci.channelHsCan, PASS_FILTER, &mask11, &pattern11, NULL, &g_vci.filterId11) != STATUS_NOERROR) {
        mask11.Data[2] = 0x00; pattern11.Data[2] = 0x00;
        g_vci.PassThruStartMsgFilter(g_vci.channelHsCan, PASS_FILTER, &mask11, &pattern11, NULL, &g_vci.filterId11);
    }

    // 2. Connect MS-CAN (125 kbps, Pins 3 & 11) — Exact Volvo VehCom2 ChannelList::CreateRawCanChannel + SetMsBusPins
    g_vci.hasMsCan = false;
    g_vci.channelMsCan = 0;
    unsigned long msChan = 0;
    long msStatus = g_vci.PassThruConnect(g_vci.deviceId, CAN_PS, CAN_ID_BOTH, 125000, &msChan);
    if (msStatus != STATUS_NOERROR) {
        msStatus = g_vci.PassThruConnect(g_vci.deviceId, CAN_PS, CAN_29BIT_ID, 125000, &msChan);
    }
    if (msStatus != STATUS_NOERROR) {
        msStatus = g_vci.PassThruConnect(g_vci.deviceId, CAN_PS, 0, 125000, &msChan);
    }
    if (msStatus == STATUS_NOERROR && msChan != 0) {
        bool pinsOk = false;
        if (g_vci.PassThruIoctl) {
            SCONFIG pinCfg = { CFG_J1962_PINS, MS_CAN_PINS_3_11 }; // Pin 3 High / Pin 11 Low (0x030B)
            SCONFIG_LIST pinList = { 1, &pinCfg };
            if (g_vci.PassThruIoctl(msChan, SET_CONFIG, &pinList, NULL) == STATUS_NOERROR) {
                pinsOk = true;
                SCONFIG msTiming[2] = { { CFG_LOOPBACK, 0 }, { CFG_BIT_SAMPLE_POINT, 68 } };
                SCONFIG_LIST msList = { 2, msTiming };
                g_vci.PassThruIoctl(msChan, SET_CONFIG, &msList, NULL);
            }
        }
        if (pinsOk) {
            g_vci.channelMsCan = msChan;
            g_vci.msProtocol = CAN_PS;
            g_vci.hasMsCan = true;
        } else if (g_vci.PassThruDisconnect) {
            g_vci.PassThruDisconnect(msChan);
            msChan = 0;
        }
    }
    // DiCE MS-CAN Fallback (PHYSICAL_CHANNEL_CAN_MS_PIN = 0x20000000)
    if (!g_vci.hasMsCan) {
        msStatus = g_vci.PassThruConnect(g_vci.deviceId, CAN, CAN_29BIT_ID | PHYSICAL_CHANNEL_CAN_MS_PIN, 125000, &msChan);
        if (msStatus == STATUS_NOERROR && msChan != 0) {
            g_vci.channelMsCan = msChan;
            g_vci.msProtocol = CAN;
            g_vci.hasMsCan = true;
        }
    }
    if (g_vci.hasMsCan) {
        // MS-CAN 29-bit odd D2 filter + 11-bit 0x700-0x7FF diagnostic filter
        PASSTHRU_MSG m29 = {0}, p29 = {0};
        m29.ProtocolID = g_vci.msProtocol; m29.TxFlags = CAN_29BIT_ID; m29.DataSize = 4; m29.Data[3] = 0x01;
        p29.ProtocolID = g_vci.msProtocol; p29.TxFlags = CAN_29BIT_ID; p29.DataSize = 4; p29.Data[3] = 0x01;
        if (g_vci.PassThruStartMsgFilter(g_vci.channelMsCan, PASS_FILTER, &m29, &p29, NULL, &g_vci.filterMs29) != STATUS_NOERROR) {
            m29.Data[3] = 0x00; p29.Data[3] = 0x00;
            g_vci.PassThruStartMsgFilter(g_vci.channelMsCan, PASS_FILTER, &m29, &p29, NULL, &g_vci.filterMs29);
        }

        PASSTHRU_MSG m11 = {0}, p11 = {0};
        m11.ProtocolID = g_vci.msProtocol; m11.TxFlags = 0; m11.DataSize = 4; m11.Data[2] = 0x07;
        p11.ProtocolID = g_vci.msProtocol; p11.TxFlags = 0; p11.DataSize = 4; p11.Data[2] = 0x07;
        if (g_vci.PassThruStartMsgFilter(g_vci.channelMsCan, PASS_FILTER, &m11, &p11, NULL, &g_vci.filterMs11) != STATUS_NOERROR) {
            m11.Data[2] = 0x00; p11.Data[2] = 0x00;
            g_vci.PassThruStartMsgFilter(g_vci.channelMsCan, PASS_FILTER, &m11, &p11, NULL, &g_vci.filterMs11);
        }
    }

    // 3. Optional K-Line (Pin 7, ISO9141 10400 bps for Early 1999-2004 P2 Diagnostic Relay)
    g_vci.hasKLine = false;
    g_vci.channelKLine = 0;
    unsigned long kChan = 0;
    long kStatus = g_vci.PassThruConnect(g_vci.deviceId, ISO9141, ISO9141_K_LINE_ONLY, 10400, &kChan);
    if (kStatus != STATUS_NOERROR) {
        kStatus = g_vci.PassThruConnect(g_vci.deviceId, ISO9141, 0, 10400, &kChan);
    }
    if (kStatus == STATUS_NOERROR && kChan != 0) {
        g_vci.channelKLine = kChan;
        g_vci.hasKLine = true;
        PASSTHRU_MSG km = {0}, kp = {0};
        km.ProtocolID = ISO9141; km.DataSize = 1;
        kp.ProtocolID = ISO9141; kp.DataSize = 1;
        g_vci.PassThruStartMsgFilter(g_vci.channelKLine, PASS_FILTER, &km, &kp, NULL, &g_vci.filterKLine);
    }

    g_vci.isConnected = true;
    g_vci.isSimulator = false;
    if (forceReadOnly) {
        LatchReadOnlySession_Locked("USER_REQUESTED_READ_ONLY");
    }

    // 4. Start Volvo D2 KeepDiagSession (0x000FFFFE: D8 00 00 00 00 00 00 00 every 4000ms) on HS-CAN & MS-CAN
    StartD2KeepDiagSession_Locked();
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    // If user explicitly chose a P2 profile, open the early P2 K-Line diagnostic relay immediately
    bool isExplicitP2 = (profileHint.rfind("p2_", 0) == 0);
    if (isExplicitP2 && g_vci.hasKLine) {
        StartP2KLineRelayOpener_Locked();
        SendD2KeepAliveBurst_Locked();
    }

    double batt = ReadHardwareBatteryVoltage_Locked();

    // 5. Read Real Vehicle VIN from CAN (D2 + UDS + OBD)
    std::string realVin = ReadPhysicalVin_Locked();

    // Auto-fallback for early 1999-2004 P2 vehicles: if CAN was silent and K-Line is open, pulse P2 diagnostic relay & retry
    if (realVin.empty() && g_vci.hasKLine && !g_vci.p2RelayActive) {
        StartP2KLineRelayOpener_Locked();
        SendD2KeepAliveBurst_Locked();
        realVin = ReadPhysicalVin_Locked();
        if (realVin.empty()) {
            // Keep Pin 7 quiet if CAN still didn't respond on non-P2 profile
            StopP2KLineRelayOpener_Locked();
        }
    }

    std::string busSummary = std::string("HS-CAN 500k")
        + (g_vci.hasMsCan ? " + MS-CAN 125k (Pin 3/11)" : " (MS-CAN yok)")
        + (g_vci.p2RelayActive ? " + P2 K-Line Röle" : (g_vci.hasKLine ? " + K-Line" : ""))
        + (g_vci.keepAliveActive ? " · D2 KeepAlive" : "");

    if (!realVin.empty()) {
        std::string model, platform, engineType, fuel;
        int cylinders = 4, year = 2010;
        bool hasEPB = false, hasDPF = true, hasAWD = false, hasBMS = false;
        DecodeVolvoVinInfo(realVin, model, platform, engineType, fuel, cylinders, hasEPB, hasDPF, hasAWD, hasBMS, year);

        std::lock_guard<std::mutex> clk(g_carMutex);
        g_car.vin = realVin;
        g_car.activePlatform = platform;
        g_car.lastBatteryVoltage = batt;
        if (platform == "P2") {
            g_car.cemType = "Volvo P2 CEM (D2 0x50 · S60/V70/XC70/S80/XC90)";
            g_car.cemPartNumber = 30728539;
        } else if (platform == "P3") {
            g_car.cemType = "Volvo P3 CEM (UDS 0x726 · S60/V60/XC60/V70/XC70/S80)";
            g_car.cemPartNumber = 31327215;
        } else {
            g_car.cemType = "Volvo P1 CEM (D2 0x40 / UDS 0x726 · C30/S40/V50/C70/V40)";
            g_car.cemPartNumber = 30765471;
        }
        outMsg = "Volvo Bağlantısı Başarılı (" + busSummary + ")! VIN: " + realVin + " [" + model + " / " + platform + "]";
    } else {
        std::lock_guard<std::mutex> clk(g_carMutex);
        g_car.lastBatteryVoltage = batt;
        outMsg = "J2534 Donanım Bağlandı (" + busSummary + "). Kontak Konum II açık olmalıdır.";
    }

    outVoltage = batt;
    return true;
}

// Forward declaration for SHA-256 integrity check on embedded UI payload
static std::string Sha256Hex(const uint8_t* data, size_t len);

// Load HTML File (resolves external dev index.html next to exe first, otherwise verifies & decodes embedded UI)
std::string LoadHtmlFile() {
    char exePath[MAX_PATH] = {0};
    if (GetModuleFileNameA(NULL, exePath, MAX_PATH) > 0) {
        std::string dir(exePath);
        size_t slash = dir.find_last_of("\\/");
        if (slash != std::string::npos) {
            std::string candidate = dir.substr(0, slash + 1) + "index.html";
            std::ifstream fExe(candidate, std::ios::binary);
            if (fExe.is_open()) {
                std::ostringstream ss;
                ss << fExe.rdbuf();
                return ss.str();
            }
        }
    }
    std::ifstream fRel("index.html", std::ios::binary);
    if (fRel.is_open()) {
        std::ostringstream ss;
        ss << fRel.rdbuf();
        return ss.str();
    }
    return "<html><body><h2>Volvo PassThru CEM v2.30.02</h2><p>Place <code>index.html</code> next to <code>volvo_diag_server.exe</code>.</p><p>by <a href=\"https://kaanyildirim.com/\">Kaan Yıldırım</a> · <a href=\"https://github.com/AyemKaan/volvo-passthru-cem\">https://github.com/AyemKaan/volvo-passthru-cem</a> (GNU GPL-3.0)</p></body></html>";
}

// HTTP Response Helper
void SendHttpResponse(SOCKET sock, const std::string& contentType, const std::string& body, const char* statusLine = "HTTP/1.1 200 OK") {
    std::ostringstream ss;
    ss << statusLine << "\r\n";
    ss << "Content-Type: " << contentType << "; charset=utf-8\r\n";
    ss << "Content-Length: " << body.length() << "\r\n";
    ss << "Access-Control-Allow-Origin: http://127.0.0.1:8090\r\n";
    ss << "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n";
    ss << "Access-Control-Allow-Headers: Content-Type\r\n";
    ss << "Connection: close\r\n\r\n";
    ss << body;

    std::string resp = ss.str();
    size_t totalSent = 0;
    while (totalSent < resp.length()) {
        int n = send(sock, resp.c_str() + totalSent, (int)(resp.length() - totalSent), 0);
        if (n <= 0) break;
        totalSent += (size_t)n;
    }
}

std::string EscapeJson(const std::string& input) {
    std::string out;
    for (unsigned char c : input) {
        if (c == '\\') out += "\\\\";
        else if (c == '"') out += "\\\"";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else if (c == '\t') out += "\\t";
        else if (c == '\b') out += "\\b";
        else if (c == '\f') out += "\\f";
        else if (c < 0x20) {
            char escaped[7];
            sprintf(escaped, "\\u%04X", (unsigned int)c);
            out += escaped;
        } else out += (char)c;
    }
    return out;
}

static size_t FindJsonValueStart(const std::string& body, const std::string& key) {
    std::string search = "\"" + key + "\"";
    size_t pos = 0;
    while ((pos = body.find(search, pos)) != std::string::npos) {
        size_t afterKey = pos + search.length();
        while (afterKey < body.size() && (body[afterKey] == ' ' || body[afterKey] == '\t' || body[afterKey] == '\r' || body[afterKey] == '\n')) afterKey++;
        if (afterKey < body.size() && body[afterKey] == ':') {
            size_t valPos = afterKey + 1;
            while (valPos < body.size() && (body[valPos] == ' ' || body[valPos] == '\t' || body[valPos] == '\r' || body[valPos] == '\n')) valPos++;
            return valPos;
        }
        pos = afterKey;
    }
    return std::string::npos;
}

std::string GetJsonString(const std::string& body, const std::string& key) {
    size_t v = FindJsonValueStart(body, key);
    if (v == std::string::npos || v >= body.size() || body[v] != '"') return "";
    std::string out;
    for (size_t i = v + 1; i < body.size(); i++) {
        if (body[i] == '\\' && i + 1 < body.size()) {
            out += body[i];
            out += body[i + 1];
            i++;
        } else if (body[i] == '"') {
            return out;
        } else if (body[i] == '\\' || (unsigned char)body[i] < 0x20) {
            return std::string(1, '\xFF');
        } else {
            out += body[i];
        }
    }
    return std::string(1, '\xFF');
}

int GetJsonInt(const std::string& body, const std::string& key, int defaultVal = 0) {
    size_t v = FindJsonValueStart(body, key);
    if (v == std::string::npos || v >= body.size()) return defaultVal;
    if (body[v] == '"') v++;
    if (v >= body.size() || (body[v] != '-' && (body[v] < '0' || body[v] > '9'))) return defaultVal;
    size_t end = body.find_first_not_of("-0123456789", v);
    std::string numStr = (end != std::string::npos) ? body.substr(v, end - v) : body.substr(v);
    try {
        return std::stoi(numStr);
    } catch (...) {
        return defaultVal;
    }
}

double GetJsonDouble(const std::string& body, const std::string& key, double defaultVal = 0.0) {
    size_t v = FindJsonValueStart(body, key);
    if (v == std::string::npos || v >= body.size()) return defaultVal;
    if (body[v] == '"') v++;
    if (v >= body.size() || (body[v] != '-' && (body[v] < '0' || body[v] > '9'))) return defaultVal;
    size_t end = body.find_first_not_of("-0123456789.", v);
    std::string numStr = (end != std::string::npos) ? body.substr(v, end - v) : body.substr(v);
    try {
        return std::stod(numStr);
    } catch (...) {
        return defaultVal;
    }
}

static uint16_t CalculateCrc16Ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    return crc;
}

static bool GetJsonBool(const std::string& body, const std::string& key, bool defaultVal = false) {
    size_t v = FindJsonValueStart(body, key);
    if (v == std::string::npos || v >= body.size()) return defaultVal;
    if (body.compare(v, 4, "true") == 0) return true;
    if (body.compare(v, 5, "false") == 0) return false;
    if (body[v] == '1') return true;
    if (body[v] == '0') return false;
    return defaultVal;
}

// Standalone SHA-256 implementation (C++14, zero external dependencies)
static std::string Sha256Hex(const uint8_t* data, size_t len) {
    static const uint32_t K[64] = {
        0x428a2f98UL,0x71374491UL,0xb5c0fbcfUL,0xe9b5dba5UL,0x3956c25bUL,0x59f111f1UL,0x923f82a4UL,0xab1c5ed5UL,
        0xd807aa98UL,0x12835b01UL,0x243185beUL,0x550c7dc3UL,0x72be5d74UL,0x80deb1feUL,0x9bdc06a7UL,0xc19bf174UL,
        0xe49b69c1UL,0xefbe4786UL,0x0fc19dc6UL,0x240ca1ccUL,0x2de92c6fUL,0x4a7484aaUL,0x5cb0a9dcUL,0x76f988daUL,
        0x983e5152UL,0xa831c66dUL,0xb00327c8UL,0xbf597fc7UL,0xc6e00bf3UL,0xd5a79147UL,0x06ca6351UL,0x14292967UL,
        0x27b70a85UL,0x2e1b2138UL,0x4d2c6dfcUL,0x53380d13UL,0x650a7354UL,0x766a0abbUL,0x81c2c92eUL,0x92722c85UL,
        0xa2bfe8a1UL,0xa81a664bUL,0xc24b8b70UL,0xc76c51a3UL,0xd192e819UL,0xd6990624UL,0xf40e3585UL,0x106aa070UL,
        0x19a4c116UL,0x1e376c08UL,0x2748774cUL,0x34b0bcb5UL,0x391c0cb3UL,0x4ed8aa4aUL,0x5b9cca4fUL,0x682e6ff3UL,
        0x748f82eeUL,0x78a5636fUL,0x84c87814UL,0x8cc70208UL,0x90befffaUL,0xa4506cebUL,0xbef9a3f7UL,0xc67178f2UL
    };
    auto rotr = [](uint32_t x, uint32_t n) -> uint32_t { return (x >> n) | (x << (32 - n)); };
    uint32_t h[8] = {
        0x6a09e667UL,0xbb67ae85UL,0x3c6ef372UL,0xa54ff53aUL,
        0x510e527fUL,0x9b05688cUL,0x1f83d9abUL,0x5be0cd19UL
    };
    size_t paddedLen = ((len + 9 + 63) / 64) * 64;
    std::vector<uint8_t> buf(paddedLen, 0);
    if (len > 0 && data != NULL) memcpy(buf.data(), data, len);
    buf[len] = 0x80;
    uint64_t bitLen = (uint64_t)len * 8ULL;
    for (int i = 0; i < 8; i++) {
        buf[paddedLen - 1 - i] = (uint8_t)((bitLen >> (8 * i)) & 0xFF);
    }
    for (size_t off = 0; off < paddedLen; off += 64) {
        uint32_t w[64];
        for (int i = 0; i < 16; i++) {
            size_t j = off + (size_t)i * 4;
            w[i] = ((uint32_t)buf[j] << 24) | ((uint32_t)buf[j + 1] << 16) | ((uint32_t)buf[j + 2] << 8) | (uint32_t)buf[j + 3];
        }
        for (int i = 16; i < 64; i++) {
            uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; i++) {
            uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t temp1 = hh + S1 + ch + K[i] + w[i];
            uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t temp2 = S0 + maj;
            hh = g; g = f; f = e; e = d + temp1;
            d = c; c = b; b = a; a = temp1 + temp2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d;
        h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }
    std::ostringstream oss;
    for (int i = 0; i < 8; i++) {
        oss << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << h[i];
    }
    return oss.str();
}

static std::string Base64Encode(const uint8_t* data, size_t len) {
    static const char* kTbl = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve(((len + 2) / 3) * 4);
    for (size_t i = 0; i < len; i += 3) {
        uint32_t v = ((uint32_t)data[i]) << 16;
        if (i + 1 < len) v |= ((uint32_t)data[i + 1]) << 8;
        if (i + 2 < len) v |= (uint32_t)data[i + 2];
        out.push_back(kTbl[(v >> 18) & 0x3F]);
        out.push_back(kTbl[(v >> 12) & 0x3F]);
        out.push_back((i + 1 < len) ? kTbl[(v >> 6) & 0x3F] : '=');
        out.push_back((i + 2 < len) ? kTbl[v & 0x3F] : '=');
    }
    return out;
}

static bool Base64Decode(const std::string& b64, std::vector<uint8_t>& out) {
    out.clear();
    static int8_t rev[256];
    static bool revInit = false;
    if (!revInit) {
        for (int i = 0; i < 256; i++) rev[i] = -1;
        for (int i = 0; i < 26; i++) rev[(unsigned char)('A' + i)] = (int8_t)i;
        for (int i = 0; i < 26; i++) rev[(unsigned char)('a' + i)] = (int8_t)(26 + i);
        for (int i = 0; i < 10; i++) rev[(unsigned char)('0' + i)] = (int8_t)(52 + i);
        rev[(unsigned char)'+'] = 62;
        rev[(unsigned char)'/'] = 63;
        revInit = true;
    }

    std::string clean;
    clean.reserve(b64.size());
    for (size_t i = 0; i < b64.size(); i++) {
        unsigned char c = (unsigned char)b64[i];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
        clean.push_back((char)c);
    }
    if (clean.empty()) return true;
    if ((clean.size() % 4) != 0) return false;

    out.reserve((clean.size() / 4) * 3);
    for (size_t i = 0; i < clean.size(); i += 4) {
        unsigned char c0 = (unsigned char)clean[i];
        unsigned char c1 = (unsigned char)clean[i + 1];
        unsigned char c2 = (unsigned char)clean[i + 2];
        unsigned char c3 = (unsigned char)clean[i + 3];
        if (c0 == '=' || c1 == '=' || rev[c0] < 0 || rev[c1] < 0) return false;
        bool pad2 = (c2 == '=');
        bool pad3 = (c3 == '=');
        if (pad2 && !pad3) return false;
        if ((pad2 || pad3) && (i + 4 < clean.size())) return false;
        if (!pad2 && rev[c2] < 0) return false;
        if (!pad3 && rev[c3] < 0) return false;

        uint32_t v = ((uint32_t)rev[c0] << 18) | ((uint32_t)rev[c1] << 12) |
                     ((uint32_t)(pad2 ? 0 : rev[c2]) << 6) | (uint32_t)(pad3 ? 0 : rev[c3]);
        out.push_back((uint8_t)((v >> 16) & 0xFF));
        if (!pad2) out.push_back((uint8_t)((v >> 8) & 0xFF));
        if (!pad3) out.push_back((uint8_t)(v & 0xFF));
    }
    return true;
}

static uint8_t PblAddChecksum(uint8_t cks, uint8_t b) {
    uint16_t s = (uint16_t)cks + (uint16_t)b;
    return (uint8_t)((s > 255) ? ((s + 1) & 0xFF) : (s & 0xFF));
}

static uint8_t CalculateP1CarConfigChecksum(const uint8_t* cc142) {
    uint8_t sum = 0;
    for (size_t i = 2; i < 142; i++) {
        sum = (uint8_t)((sum + cc142[i]) & 0xFF);
    }
    return sum;
}

static bool ValidateStrictP1CarConfigPayload(const std::vector<uint8_t>& payload,
                                             uint8_t& outStoredCks,
                                             uint8_t& outCalcCks,
                                             std::string& outErr) {
    outStoredCks = 0;
    outCalcCks = 0;
    if (payload.size() != 142) {
        outErr = "CarConfig payload must be exactly 142 bytes (received " + std::to_string(payload.size()) + " bytes).";
        return false;
    }
    if (payload[0] != 0x8C) {
        char hb[8]; sprintf(hb, "0x%02X", payload[0]);
        outErr = std::string("Invalid CarConfig header byte (expected 0x8C, received ") + hb + ").";
        return false;
    }
    outStoredCks = payload[1];
    outCalcCks = CalculateP1CarConfigChecksum(payload.data());
    if (outStoredCks != outCalcCks) {
        char sb[8], cb[8];
        sprintf(sb, "0x%02X", outStoredCks);
        sprintf(cb, "0x%02X", outCalcCks);
        outErr = std::string("Invalid CarConfig $C101 checksum (stored ") + sb + ", calculated " + cb + ").";
        return false;
    }
    outErr.clear();
    return true;
}

static bool VerifyRepeatableCarConfigReads(const std::vector<uint8_t>& first,
                                            const std::vector<uint8_t>& second,
                                            std::string& outErr) {
    uint8_t s1 = 0, c1 = 0, s2 = 0, c2 = 0;
    std::string e1, e2;
    if (!ValidateStrictP1CarConfigPayload(first, s1, c1, e1)) {
        outErr = "Read #1 failed validation: " + e1;
        return false;
    }
    if (!ValidateStrictP1CarConfigPayload(second, s2, c2, e2)) {
        outErr = "Read #2 failed validation: " + e2;
        return false;
    }
    if (first != second) {
        size_t diffByte = 0;
        for (size_t i = 0; i < first.size(); i++) {
            if (first[i] != second[i]) { diffByte = i; break; }
        }
        outErr = "Non-repeatable CarConfig acquisition: Read #1 and Read #2 differed at byte " + std::to_string(diffByte) + ".";
        return false;
    }
    outErr.clear();
    return true;
}

static std::string GetExeDir() {
    char exePath[MAX_PATH] = {0};
    if (GetModuleFileNameA(NULL, exePath, MAX_PATH) > 0) {
        std::string p(exePath);
        size_t pos = p.find_last_of("\\/");
        if (pos != std::string::npos) return p.substr(0, pos);
    }
    return ".";
}

static std::string ResolveWorkspaceRelativePath(const std::string& relPath) {
    std::string candidates[2] = {
        GetExeDir() + "\\" + relPath,
        relPath
    };
    for (int i = 0; i < 2; i++) {
        DWORD attr = GetFileAttributesA(candidates[i].c_str());
        if (attr != INVALID_FILE_ATTRIBUTES && !(attr & FILE_ATTRIBUTE_DIRECTORY)) {
            return candidates[i];
        }
    }
    return "";
}

static bool EnsureDirectoryRecursive(const std::string& dirPath) {
    if (dirPath.empty()) return false;
    std::string cur;
    for (size_t i = 0; i < dirPath.size(); i++) {
        char c = dirPath[i];
        cur += c;
        if ((c == '\\' || c == '/') && cur.size() > 3) {
            CreateDirectoryA(cur.c_str(), NULL);
        }
    }
    if (CreateDirectoryA(dirPath.c_str(), NULL) == 0) {
        DWORD err = GetLastError();
        if (err != ERROR_ALREADY_EXISTS) {
            DWORD attr = GetFileAttributesA(dirPath.c_str());
            return (attr != INVALID_FILE_ATTRIBUTES && (attr & FILE_ATTRIBUTE_DIRECTORY));
        }
    }
    return true;
}

static std::string MakeTimestampString() {
    SYSTEMTIME st;
    GetLocalTime(&st);
    char buf[32];
    sprintf(buf, "%04d%02d%02d_%02d%02d%02d",
            (int)st.wYear, (int)st.wMonth, (int)st.wDay,
            (int)st.wHour, (int)st.wMinute, (int)st.wSecond);
    return std::string(buf);
}

static bool LoadAndVerifySblHexFile32(const std::string& relPath,
                                      const std::string& expectedSha256,
                                      uint32_t minRamAddr,
                                      uint32_t maxRamAddr,
                                      std::vector<std::pair<uint32_t, std::vector<uint8_t>>>& outRecords,
                                      std::string& outSha256,
                                      std::string& outErr) {
    outRecords.clear();
    outSha256.clear();
    outErr.clear();

    std::string raw;
    std::string hexPath = ResolveWorkspaceRelativePath(relPath);
    if (!hexPath.empty()) {
        std::ifstream ifs(hexPath, std::ios::binary);
        if (!ifs.is_open()) {
            outErr = "SBL dosyasi acilamadi: " + hexPath;
            return false;
        }
        raw.assign((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        ifs.close();
    } else if (!GetEmbeddedSblHex(relPath, raw)) {
        outErr = "SBL dosyasi bulunamadi: " + relPath;
        return false;
    }
    if (raw.empty()) {
        outErr = "SBL dosyasi bos.";
        return false;
    }

    outSha256 = Sha256Hex((const uint8_t*)raw.data(), raw.size());
    std::string expUpper = expectedSha256;
    std::transform(expUpper.begin(), expUpper.end(), expUpper.begin(), [](unsigned char c){ return (char)std::toupper(c); });
    if (!expUpper.empty() && outSha256 != expUpper) {
        outErr = "SBL SHA-256 uyusmazligi! Beklenen: " + expUpper + ", Bulunan: " + outSha256;
        return false;
    }

    std::istringstream iss(raw);
    std::string line;
    bool sawEof = false;
    uint32_t extBase = 0;
    while (std::getline(iss, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t')) line.pop_back();
        if (line.empty()) continue;
        if (line[0] != ':' || line.size() < 11 || ((line.size() - 1) % 2) != 0) {
            outErr = "Intel HEX bicim hatasi.";
            return false;
        }
        std::vector<uint8_t> rec;
        for (size_t i = 1; i < line.size(); i += 2) {
            char hx[3] = { line[i], line[i + 1], 0 };
            char* endp = NULL;
            unsigned long v = strtoul(hx, &endp, 16);
            if (!endp || *endp != '\0') {
                outErr = "Intel HEX gecersiz karakter.";
                return false;
            }
            rec.push_back((uint8_t)v);
        }
        uint32_t sum = 0;
        for (uint8_t b : rec) sum += b;
        if ((sum & 0xFF) != 0 || rec.size() < 5) {
            outErr = "Intel HEX satir checksum hatasi.";
            return false;
        }
        uint8_t byteCount = rec[0];
        if (rec.size() != (size_t)byteCount + 5) {
            outErr = "Intel HEX satir uzunluk hatasi.";
            return false;
        }
        uint16_t addr = (uint16_t)(((uint16_t)rec[1] << 8) | rec[2]);
        uint8_t rtype = rec[3];
        if (rtype == 0x01) {
            sawEof = true;
            break;
        }
        if (rtype == 0x04) {
            if (byteCount != 2 || addr != 0) {
                outErr = "Gecersiz Intel HEX Extended Linear Address (04) kaydi.";
                return false;
            }
            extBase = (((uint32_t)rec[4] << 24) | ((uint32_t)rec[5] << 16));
            continue;
        }
        if (rtype != 0x00) {
            outErr = "Izin verilmeyen Intel HEX kayit turu.";
            return false;
        }
        if (byteCount > 0) {
            uint64_t fullStart = (uint64_t)extBase + (uint64_t)addr;
            uint64_t fullEnd = fullStart + (uint64_t)byteCount - 1ULL;
            if (fullStart < (uint64_t)minRamAddr || fullEnd > (uint64_t)maxRamAddr) {
                char msgBuf[128];
                sprintf(msgBuf, "SBL kaydi izin verilen RAM (0x%X..0x%X) sinirlari disinda.",
                        minRamAddr, maxRamAddr);
                outErr = msgBuf;
                return false;
            }
            std::vector<uint8_t> payload(rec.begin() + 4, rec.end() - 1);
            outRecords.push_back(std::make_pair((uint32_t)fullStart, payload));
        }
    }
    if (!sawEof || outRecords.empty()) {
        outErr = "SBL Intel HEX eksik veri veya EOF kaydi yok.";
        return false;
    }
    return true;
}

static bool LoadAndVerifySblHexFile(const std::string& relPath,
                                    const std::string& expectedSha256,
                                    std::vector<std::pair<uint16_t, std::vector<uint8_t>>>& outRecords,
                                    std::string& outSha256,
                                    std::string& outErr) {
    outRecords.clear();
    std::vector<std::pair<uint32_t, std::vector<uint8_t>>> recs32;
    if (!LoadAndVerifySblHexFile32(relPath, expectedSha256, 0x1400U, 0x3FFFU, recs32, outSha256, outErr)) {
        return false;
    }
    for (size_t i = 0; i < recs32.size(); i++) {
        outRecords.push_back(std::make_pair((uint16_t)(recs32[i].first & 0xFFFFU), recs32[i].second));
    }
    return true;
}

static bool LoadAndVerifyP1SblHex(std::vector<std::pair<uint16_t, std::vector<uint8_t>>>& outRecords,
                                   std::string& outSha256,
                                   std::string& outErr) {
    return LoadAndVerifySblHexFile(
        "tools\\cem_sbl_dumper\\sbl\\SBL_HC12S9X_CAN4_1400.hex",
        "17FA3FEEB404DB403B0D4E8DA32C6BA3D4FAC9904D0534A43D2400E276D51A14",
        outRecords, outSha256, outErr);
}

static bool LoadLocalP1BackupSector0(std::vector<uint8_t>& outSector1024,
                                     std::string& outSourcePath,
                                     std::string& outSourceDesc,
                                     std::string& outErr) {
    outSector1024.assign(1024, 0xFF);
    outSourcePath.clear();
    outSourceDesc.clear();
    outErr.clear();

    std::string bRoot = GetExeDir() + "\\backups";
    std::string flashPath;
    WIN32_FIND_DATAA fd1;
    HANDLE h1 = FindFirstFileA((bRoot + "\\*").c_str(), &fd1);
    if (h1 != INVALID_HANDLE_VALUE) {
        do {
            if ((fd1.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) && fd1.cFileName[0] != '.') {
                std::string sub1 = bRoot + "\\" + fd1.cFileName;
                WIN32_FIND_DATAA fd2;
                HANDLE h2 = FindFirstFileA((sub1 + "\\*").c_str(), &fd2);
                if (h2 != INVALID_HANDLE_VALUE) {
                    do {
                        if ((fd2.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) && fd2.cFileName[0] != '.') {
                            std::string sub2 = sub1 + "\\" + fd2.cFileName;
                            WIN32_FIND_DATAA fd3;
                            HANDLE h3 = FindFirstFileA((sub2 + "\\CEM_*_HS_0x50_FLASH.bin").c_str(), &fd3);
                            if (h3 != INVALID_HANDLE_VALUE) {
                                flashPath = sub2 + "\\" + fd3.cFileName;
                                FindClose(h3);
                                break;
                            }
                        }
                    } while (FindNextFileA(h2, &fd2) && flashPath.empty());
                    FindClose(h2);
                }
            }
        } while (FindNextFileA(h1, &fd1) && flashPath.empty());
        FindClose(h1);
    }

    if (!flashPath.empty()) {
        std::ifstream ifs(flashPath, std::ios::binary | std::ios::ate);
        if (ifs.is_open()) {
            std::streamoff sz = ifs.tellg();
            if (sz == 262144) {
                ifs.seekg(0x03C000, std::ios::beg);
                ifs.read((char*)outSector1024.data(), 1024);
                if (ifs.gcount() == 1024) {
                    outSourcePath = flashPath;
                    outSourceDesc = "Local CEM Flash Backup (0x03C000..0x03C3FF)";
                    return true;
                }
            }
        }
    }

    outErr = "No local P1 CEM Flash backup found under backups\\.";
    return false;
}

struct P1CarConfigByteMeta {
    size_t byteIdx;
    const char* nameEn;
    const char* nameTr;
    int cemDirectRefs;
    bool isCriticalHw;
    const char* linkedFeatureId;
};

static const P1CarConfigByteMeta P1_CARCONFIG_META[] = {
    { 0,  "CarConfig Parameter Byte Count", "CarConfig Veri Uzunlugu ($C100)", 1, true, "" },
    { 1,  "CarConfig Checksum", "CarConfig Checksum ($C101)", 1, true, "" },
    { 2,  "Car Type", "Arac Kasa Tipi", 19, true, "" },
    { 3,  "Doors", "Kapi Sayisi", 0, true, "" },
    { 4,  "Gearbox", "Sanziman Tipi", 3, true, "" },
    { 5,  "Gearbox Type", "Sanziman Varyanti", 15, true, "" },
    { 6,  "Tyre Circumference", "Lastik Yuvarlanma Cevresi", 2, true, "" },
    { 7,  "Brake System", "Fren Sistemi", 0, true, "" },
    { 8,  "Cruise Control", "Hiz Sabitleyici (Cruise Control)", 1, false, "CRUISE_CONTROL" },
    { 9,  "Speed Warning Device", "Yuksek Hiz Sesli Uyari (GCC)", 0, false, "SPEED_WARNING_BUZZER" },
    { 10, "Instrument Cluster Calibration", "Gosterge Kalibrasyon Sinifi", 2, true, "" },
    { 11, "Steering Position", "Direksiyon Yonu (LHD/RHD)", 6, true, "" },
    { 12, "Climate Unit", "Klima Unitesi (CCM)", 4, false, "" },
    { 13, "Additional Heater", "Ek Yakitli Isitici (Webasto)", 3, false, "" },
    { 14, "Extra Heater", "Elektrikli Ek Kabin Isitici (PTC)", 1, false, "" },
    { 15, "Light in Outer Mirrors (Puddle)", "Yan Ayna Alti Zemin Isigi (Puddle)", 0, false, "PUDDLE_LIGHTS" },
    { 16, "Safety Belt Reminder", "Emniyet Kemeri Uyarisi", 2, false, "SEATBELT_CHIME" },
    { 17, "Inside Rear View Mirror", "Otomatik Kararan Ic Dikiz Aynasi", 0, false, "" },
    { 19, "Rear View Mirrors (Fold/Power)", "Elektrikli Katlanir Yan Aynalar", 0, false, "MIRROR_FOLD" },
    { 20, "Memory Function", "Hafizali Koltuk / Ayna Fonksiyonu", 8, false, "" },
    { 21, "Fuel", "Yakit Turu (Dizel/Benzin)", 0, true, "" },
    { 22, "Central Locking Type", "Merkezi Kilit Sistemi Tipi", 0, false, "" },
    { 23, "Engine", "Motor Kodu / Hacmi", 21, true, "" },
    { 24, "Remote Key Frequency", "Kumanda RF Frekansi (434 MHz)", 0, true, "" },
    { 25, "Trip Computer", "Yol Bilgisayari (Trip Computer)", 0, false, "TRIP_COMPUTER" },
    { 26, "Automatic Locking", "Hiza Duyarli Otomatik Kapi Kilitleme", 0, false, "AUTO_LOCK" },
    { 27, "Lock/Alarm Ack Signal", "Kilit / Alarm Onay Sinyali", 0, false, "" },
    { 29, "Alarm", "Fabrika Sirenli Alarm Sistemi", 0, false, "ALARM_SIREN" },
    { 32, "Electrical Power / Charging Mgmt", "Akilli Sarj & Guc Yonetimi ($C120)", 54, true, "" },
    { 34, "Headlights Symmetry", "Far Isik Simetrisi (Sag/Sol Trafik)", 1, false, "" },
    { 35, "Automatic Dipped Headlight (DRL)", "Otomatik Gunduz Kisa Fari (DRL)", 2, false, "DRL_MODE" },
    { 36, "Headlamp Level Adjuster", "Far Yukseklik Ayar Motoru", 0, false, "" },
    { 37, "Fog Lights in Spoiler", "On Tampon Sis Farlari", 0, false, "FRONT_FOG_LIGHTS" },
    { 38, "CEM Lighting Option ($C126)", "CEM Aydinlatma Parametresi ($C126)", 1, false, "" },
    { 39, "Seat Heat Calibration", "Koltuk Isitma Kalibrasyonu", 1, false, "" },
    { 40, "Language", "Gosterge / Bilgi Ekrani Dili", 0, false, "" },
    { 41, "Fuel Tank Capacity", "Yakit Deposu Hacim Sinifi", 0, true, "" },
    { 42, "Child Lock", "Arka Cocuk Kilidi Yapilandirmasi", 0, false, "" },
    { 47, "Rain Sensor", "Yagmur Sensoru (RSM)", 4, false, "RAIN_SENSOR_MEM" },
    { 48, "Passive Entry/Go (Keyless)", "Anahtarsiz Giris & Calistirma (Keyless)", 5, false, "KEYLESS_DRIVE" },
    { 50, "CEM Body Parameter ($C132)", "CEM Govde Parametresi ($C132)", 1, false, "" },
    { 53, "Audio Equipment", "Ses Sistemi / Amfi Profili", 0, false, "" },
    { 56, "Subwoofer", "Bagaj Subwoofer Yetkisi", 0, false, "SUBWOOFER_ENABLE" },
    { 57, "Parking Assistance Rear", "Park Mesafe Sensoru (PAM)", 3, false, "PARK_ASSIST" },
    { 60, "CEM System Option ($C13C)", "CEM Sistem Secenegi ($C13C)", 3, false, "" },
    { 64, "CEM System Option ($C140)", "CEM Sistem Secenegi ($C140)", 3, false, "" },
    { 68, "TPMS", "Lastik Basinc Izleme (TPMS)", 0, false, "TPMS_MODE" },
    { 71, "CEM System Option ($C147)", "CEM Sistem Secenegi ($C147)", 4, false, "" },
    { 76, "Headlights Type", "Far Teknolojisi Tipi (Halojen/Xenon)", 29, false, "HEADLAMP_TYPE" },
    { 77, "Speed Limitation", "Hiz Sinirlandirici (Speed Limiter)", 0, false, "SPEED_LIMITER" },
    { 78, "CEM Lighting Option ($C14E)", "CEM Aydinlatma Secenegi ($C14E)", 2, false, "" },
    { 79, "Headlamp Washer", "Yuksek Basincli Far Yikama", 6, false, "HEADLAMP_WASHER" },
    { 80, "Unlock Setting", "Kapi Kilit Acma Davranisi (1/2 Kademe)", 0, false, "TWO_STEP_UNLOCK" },
    { 82, "Fog Light Function", "Sis Fari Calisma Fonksiyonu", 6, false, "" },
    { 85, "Service Interval", "Periyodik Servis Araligi (km/gun)", 0, false, "" },
    { 86, "Trailer Module", "Ceki Demiri Modulu (TRM)", 19, false, "TRAILER_MODULE" },
    { 87, "Steering Wheel Module", "Direksiyon Tus Modulu (SWM)", 0, false, "" },
    { 88, "Roof Hatch", "Sunroof / Tavan Donanimi", 0, false, "" },
    { 91, "Dimmed Dipped Headlights", "Kisilmis Gunduz Kisa Fari", 1, false, "" },
    { 96, "Sunroof Global Closing", "Kumandadan Sunroof Kapatma", 0, false, "GLOBAL_SUNROOF" },
    { 97, "Power Steering Type", "Direksiyon Pompa Tipi (EPS/EHPAS)", 3, true, "" },
    { 98, "Particle Filter For Diesel (DPF)", "Dizel Partikul Filtresi (DPF) & ADM", 5, true, "" },
    { 99, "Infotainment Theft Protection", "Medya / MOST Hirsizlik Korumasi", 0, false, "" },
    { 105, "CEM Extended Option ($C169)", "CEM Genisletilmis Parametre ($C169)", 4, false, "" },
    { 110, "CEM Extended Option ($C16E)", "CEM Genisletilmis Parametre ($C16E)", 2, false, "" },
    { 113, "CEM Extended Option ($C171)", "CEM Genisletilmis Parametre ($C171)", 8, false, "" },
    { 114, "CEM Extended Option ($C172)", "CEM Genisletilmis Parametre ($C172)", 1, false, "" },
    { 117, "CEM Extended Option ($C175)", "CEM Genisletilmis Parametre ($C175)", 4, false, "" }
};

static bool GetP1CarConfigMeta(size_t byteIdx, P1CarConfigByteMeta& outMeta) {
    static const size_t count = sizeof(P1_CARCONFIG_META) / sizeof(P1_CARCONFIG_META[0]);
    for (size_t i = 0; i < count; i++) {
        if (P1_CARCONFIG_META[i].byteIdx == byteIdx) {
            outMeta = P1_CARCONFIG_META[i];
            return true;
        }
    }
    outMeta.byteIdx = byteIdx;
    outMeta.nameEn = "Reserved / Unmapped Byte";
    outMeta.nameTr = "Rezerve / Tanimsiz Parametre";
    outMeta.cemDirectRefs = 0;
    outMeta.isCriticalHw = false;
    outMeta.linkedFeatureId = "";
    return false;
}

static std::string DescribeP1CarConfigValueTr(size_t byteIdx, uint8_t val) {
    switch (byteIdx) {
        case 0: return "Parametre Bayt Sayisi (" + std::to_string((int)val) + " bayt)";
        case 1: return "8-bit Toplam Checksum";
        case 2:
            if (val == 0x01) return "Volvo S40 II";
            if (val == 0x02) return "Volvo V50 / C30 (Varyant)";
            if (val == 0x03) return "Volvo V50";
            if (val == 0x04) return "Volvo C70 II";
            if (val == 0x05) return "Volvo C30";
            return "Kasa Tipi #" + std::to_string((int)val);
        case 3: return (val == 0x02) ? "5 Kapi" : ("Kapi Kodu #" + std::to_string((int)val));
        case 4:
        case 5: return (byteIdx == 4 && val == 0x09) ? "5 Ileri Manuel Sanziman" : ("Sanziman Kodu #" + std::to_string((int)val));
        case 6:
            if (val == 0x01) return "1905 mm";
            if (val == 0x02) return "1920 mm";
            if (val == 0x03) return "1935 mm";
            if (val == 0x04) return "1950 mm";
            if (val == 0x05) return "1965 mm";
            if (val == 0x06) return "1980 mm";
            if (val == 0x07) return "1995 mm (205/50 R17 / Standart)";
            if (val == 0x08) return "2010 mm (245/40 R18 Fabrika Payli)";
            if (val == 0x09) return "2025 mm (Ara Kalibrasyon)";
            if (val == 0x0A) return "2040 mm (245/40 R18 GPS Birebir)";
            if (val == 0x10) return "2165 mm";
            return "Lastik Sinifi #" + std::to_string((int)val);
        case 8: return (val <= 0x01) ? "Kapali" : ((val == 0x02) ? "Acik (Cruise Control)" : "Acik (ACC)");
        case 9: return (val <= 0x01) ? "Kapali" : "Acik (120 km/s Sesli Uyari)";
        case 11: return (val == 0x01) ? "Soldan Direksiyon (LHD)" : "Sagdan Direksiyon (RHD)";
        case 12: return (val == 0x03) ? "Otomatik Cift Bolgeli Klima (ECC)" : ((val <= 0x01) ? "Yok/Temel" : "Klima Tip #" + std::to_string((int)val));
        case 13:
        case 14: return (val <= 0x01) ? "Yok / Kapali" : "Ek Isitici Aktif";
        case 15: return (val <= 0x01) ? "Yok / Kapali" : "Acik (Ayna Alti Isik)";
        case 16: return (val <= 0x01) ? "Standart/Sessiz" : "Acik (Kemer Sesli Uyari)";
        case 17: return (val <= 0x01) ? "Manuel Ayna" : "Otomatik Kararan Ic Ayna";
        case 19: return (val <= 0x01) ? "Katlanir Ayna Kapali" : "Elektrikli Katlanir Ayna Acik";
        case 20: return (val <= 0x01) ? "Hafizali Koltuk Yok" : "Hafizali Koltuk Aktif";
        case 21: return (val == 0x02) ? "Dizel" : ((val == 0x01) ? "Benzin" : "Yakit #" + std::to_string((int)val));
        case 23: return (val == 0x29) ? "1.6D D4164T Turbo Dizel" : ("Motor Kodu 0x" + std::to_string((int)val));
        case 24: return (val == 0x33) ? "434 MHz Avrupa Kumanda" : ("RF Kod #" + std::to_string((int)val));
        case 25: return (val <= 0x01) ? "Kapali" : ("Acik (Yol Bilgisayari Tip-" + std::to_string((int)val) + ")");
        case 26: return (val <= 0x01) ? "Kapali" : "Acik (Hareket Halinde Otomatik Kilit)";
        case 29: return (val <= 0x01) ? "Yok / Kapali" : ((val == 0x02) ? "Fabrika Alarm Aktif" : "Alarm Tip-" + std::to_string((int)val));
        case 35:
            if (val == 0x01) return "0x01 ZERO/DIP - Park haric kisa far hep acik (Iskandinav DRL)";
            if (val == 0x02) return "0x02 STDLIGHT - Standart aydinlatma (Konum 0 kapali)";
            if (val == 0x03) return "0x03 ALL/DIP - Tum konumlarda kisa far acik";
            if (val == 0x04) return "0x04 DRL 0P - Konum 0 ve Park'ta ozel gunduz fari (DRL)";
            if (val == 0x05) return "0x05 DRL A - AUTO konumunda ozel gunduz fari (DRL)";
            if (val == 0x06) return "0x06 DRL DA - Tum konumlarda ozel DRL / gece kisa far";
            return "JC Mod 0x" + std::to_string((int)val);
        case 37: return (val <= 0x01) ? "Yok / Kapali" : "On Sis Fari Aktif";
        case 47: return (val <= 0x01) ? "Yok / Kapali" : "Yagmur Sensoru (RSM) Aktif";
        case 48: return (val <= 0x01) ? "Yok / Kapali" : "Keyless Entry/Go Aktif";
        case 56: return (val <= 0x01) ? "Subwoofer Yok" : "Fabrika Subwoofer Aktif";
        case 57: return (val <= 0x01) ? "Yok / Kapali" : ((val == 0x02) ? "Arka Park Sensoru (PAM) Aktif" : "On+Arka Park Sensoru");
        case 68: return (val <= 0x01) ? "TPMS Kapali" : ((val == 0x02) ? "Dolayli iTPMS" : "Dogrudan dTPMS");
        case 76:
            if (val <= 0x01) return "Halojen Tip-1";
            if (val == 0x02) return "Halojen / Mercek Tip-2";
            if (val == 0x03) return "Bi-Xenon";
            return "ABL Virajli Xenon / LED";
        case 77: return (val <= 0x01) ? "Hiz Siniri Yok" : ("Hiz Sinirlandirici Tip-" + std::to_string((int)val));
        case 79: return (val <= 0x01) ? "Far Yikama Yok/Kapali" : ("Far Yikama Acik (Tip-" + std::to_string((int)val) + ")");
        case 80: return (val <= 0x01) ? "Tek Basista Tum Kapilar Acilir" : "2 Kademeli (Once Surucu Kapisi)";
        case 85: return (val == 0x07) ? "10.000 km / 360 gun" : ("Servis Araligi #" + std::to_string((int)val));
        case 86: return (val <= 0x01) ? "Ceki Demiri (TRM) Yok" : "Ceki Demiri (TRM) Aktif";
        case 87: return (val <= 0x01) ? "Standart Kolon" : "Cok Fonksiyonlu Tuslu SWM";
        case 96: return (val <= 0x01) ? "Kapali" : "Kumandadan Sunroof Kapatma Acik";
        case 97: return (val == 0x02) ? "Elektro-Hidrolik EPS" : ("Direksiyon #" + std::to_string((int)val));
        case 98: return (val == 0x02) ? "DPF + ADM Katki Sistemi Aktif" : "DPF Yok / Tip-" + std::to_string((int)val);
        default:
            if (val == 0x00) return "Pasif / Bos (0x00)";
            if (val == 0x01) return "Tip-1 / Kapali (0x01)";
            if (val == 0x02) return "Tip-2 / Acik (0x02)";
            return "Ham Deger (" + std::to_string((int)val) + ")";
    }
}

static std::string DescribeP1CarConfigValueEn(size_t byteIdx, uint8_t val) {
    switch (byteIdx) {
        case 0: return "Parameter Byte Count (" + std::to_string((int)val) + " bytes)";
        case 1: return "8-bit Additive Checksum";
        case 2:
            if (val == 0x01) return "Volvo S40 II";
            if (val == 0x02) return "Volvo V50 / C30 (Variant)";
            if (val == 0x03) return "Volvo V50";
            if (val == 0x04) return "Volvo C70 II";
            if (val == 0x05) return "Volvo C30";
            return "Body Style #" + std::to_string((int)val);
        case 3: return (val == 0x02) ? "5-Door" : ("Door Code #" + std::to_string((int)val));
        case 4:
        case 5: return (byteIdx == 4 && val == 0x09) ? "5-Speed Manual Gearbox" : ("Gearbox Code #" + std::to_string((int)val));
        case 6:
            if (val == 0x01) return "1905 mm";
            if (val == 0x02) return "1920 mm";
            if (val == 0x03) return "1935 mm";
            if (val == 0x04) return "1950 mm";
            if (val == 0x05) return "1965 mm";
            if (val == 0x06) return "1980 mm";
            if (val == 0x07) return "1995 mm (205/50 R17 / Standard)";
            if (val == 0x08) return "2010 mm (245/40 R18 Factory Margin)";
            if (val == 0x09) return "2025 mm (Intermediate Calibration)";
            if (val == 0x0A) return "2040 mm (245/40 R18 Exact GPS)";
            if (val == 0x10) return "2165 mm";
            return "Tyre Class #" + std::to_string((int)val);
        case 8: return (val <= 0x01) ? "Off" : ((val == 0x02) ? "On (Cruise Control)" : "On (ACC)");
        case 9: return (val <= 0x01) ? "Off" : "On (120 km/h Audible Warning)";
        case 11: return (val == 0x01) ? "Left-Hand Drive (LHD)" : "Right-Hand Drive (RHD)";
        case 12: return (val == 0x03) ? "Dual-Zone Automatic Climate (ECC)" : ((val <= 0x01) ? "None / Basic" : "Climate Type #" + std::to_string((int)val));
        case 13:
        case 14: return (val <= 0x01) ? "None / Off" : "Auxiliary Heater Active";
        case 15: return (val <= 0x01) ? "None / Off" : "On (Puddle Lights)";
        case 16: return (val <= 0x01) ? "Standard / Silent" : "On (Seatbelt Chime)";
        case 17: return (val <= 0x01) ? "Manual Mirror" : "Auto-Dimming Interior Mirror";
        case 19: return (val <= 0x01) ? "Power Fold Mirrors Off" : "Power Fold Mirrors On";
        case 20: return (val <= 0x01) ? "No Memory Seat" : "Memory Seat Active";
        case 21: return (val == 0x02) ? "Diesel" : ((val == 0x01) ? "Petrol" : "Fuel #" + std::to_string((int)val));
        case 23: return (val == 0x29) ? "1.6D D4164T Turbo Diesel" : ("Engine Code 0x" + std::to_string((int)val));
        case 24: return (val == 0x33) ? "434 MHz Europe Remote" : ("RF Code #" + std::to_string((int)val));
        case 25: return (val <= 0x01) ? "Off" : ("On (Trip Computer Type-" + std::to_string((int)val) + ")");
        case 26: return (val <= 0x01) ? "Off" : "On (Auto-Lock While Driving)";
        case 29: return (val <= 0x01) ? "None / Off" : ((val == 0x02) ? "Factory Alarm Active" : "Alarm Type-" + std::to_string((int)val));
        case 35:
            if (val == 0x01) return "0x01 ZERO/DIP - Dipped beam except parking position";
            if (val == 0x02) return "0x02 STDLIGHT - Standard lighting (Pos 0 off)";
            if (val == 0x03) return "0x03 ALL/DIP - Dipped beam in every position";
            if (val == 0x04) return "0x04 DRL 0P - Dedicated DRL in positions 0 and P";
            if (val == 0x05) return "0x05 DRL A - Dedicated DRL in AUTO position";
            if (val == 0x06) return "0x06 DRL DA - Dedicated DRL or dipped beam in every position";
            return "JC Mode 0x" + std::to_string((int)val);
        case 37: return (val <= 0x01) ? "None / Off" : "Front Fog Lights Active";
        case 47: return (val <= 0x01) ? "None / Off" : "Rain Sensor (RSM) Active";
        case 48: return (val <= 0x01) ? "None / Off" : "Keyless Entry/Go Active";
        case 56: return (val <= 0x01) ? "No Subwoofer" : "Factory Subwoofer Active";
        case 57: return (val <= 0x01) ? "None / Off" : ((val == 0x02) ? "Rear Park Assist (PAM) Active" : "Front + Rear Park Assist");
        case 68: return (val <= 0x01) ? "TPMS Off" : ((val == 0x02) ? "Indirect iTPMS" : "Direct dTPMS");
        case 76:
            if (val <= 0x01) return "Halogen Type-1";
            if (val == 0x02) return "Halogen / Projector Type-2";
            if (val == 0x03) return "Bi-Xenon";
            return "ABL Bending Xenon / LED";
        case 77: return (val <= 0x01) ? "No Speed Limiter" : ("Speed Limiter Type-" + std::to_string((int)val));
        case 79: return (val <= 0x01) ? "Headlamp Washer None / Off" : ("Headlamp Washer On (Type-" + std::to_string((int)val) + ")");
        case 80: return (val <= 0x01) ? "Single Press Unlocks All Doors" : "Two-Step (Driver Door First)";
        case 85: return (val == 0x07) ? "10,000 km / 360 days" : ("Service Interval #" + std::to_string((int)val));
        case 86: return (val <= 0x01) ? "No Trailer Module (TRM)" : "Trailer Module (TRM) Active";
        case 87: return (val <= 0x01) ? "Standard Column" : "Multifunction SWM Controls";
        case 96: return (val <= 0x01) ? "Off" : "Remote Sunroof Close On";
        case 97: return (val == 0x02) ? "Electro-Hydraulic EPS" : ("Steering #" + std::to_string((int)val));
        case 98: return (val == 0x02) ? "DPF + ADM Additive System Active" : "No DPF / Type-" + std::to_string((int)val);
        default:
            if (val == 0x00) return "Inactive / Empty (0x00)";
            if (val == 0x01) return "Type-1 / Off (0x01)";
            if (val == 0x02) return "Type-2 / On (0x02)";
            return "Raw Value (" + std::to_string((int)val) + ")";
    }
}

struct P1FeatureBinding {
    const char* featureId;
    size_t byteIdx;
};

static const P1FeatureBinding P1_UI_FEATURE_BINDINGS[] = {
    { "CRUISE_CONTROL",       8 },
    { "SPEED_WARNING_BUZZER", 9 },
    { "PUDDLE_LIGHTS",        15 },
    { "SEATBELT_CHIME",       16 },
    { "MIRROR_FOLD",          19 },
    { "TRIP_COMPUTER",        25 },
    { "AUTO_LOCK",            26 },
    { "ALARM_SIREN",          29 },
    { "DRL_MODE",             35 },
    { "FRONT_FOG_LIGHTS",     37 },
    { "RAIN_SENSOR_MEM",      47 },
    { "KEYLESS_DRIVE",        48 },
    { "SUBWOOFER_ENABLE",     56 },
    { "PARK_ASSIST",          57 },
    { "TPMS_MODE",            68 },
    { "HEADLAMP_TYPE",        76 },
    { "SPEED_LIMITER",        77 },
    { "HEADLAMP_WASHER",      79 },
    { "TWO_STEP_UNLOCK",      80 },
    { "TRAILER_MODULE",       86 },
    { "GLOBAL_SUNROOF",       96 }
};

static int P1RawToUiValue(const std::string& feature, uint8_t raw) {
    if (feature == "DRL_MODE") {
        if (raw <= 0x01) return 0;
        if (raw >= 0x06) return 5;
        return (int)raw - 1;
    }
    if (feature == "CRUISE_CONTROL" || feature == "ALARM_SIREN" ||
        feature == "PARK_ASSIST" || feature == "TPMS_MODE" || feature == "TRAILER_MODULE") {
        if (raw <= 0x01) return 0;
        if (raw == 0x02) return 1;
        return 2;
    }
    if (feature == "HEADLAMP_TYPE") {
        if (raw <= 0x02) return 0;
        if (raw == 0x03) return 1;
        if (raw == 0x04) return 2;
        return 3;
    }
    if (feature == "SPEED_LIMITER") {
        if (raw <= 0x01) return 0;
        if (raw == 0x02) return 210;
        if (raw == 0x03) return 180;
        return 250;
    }
    if (feature == "HEADLAMP_WASHER") {
        if (raw <= 0x01) return 0;
        if (raw == 0x02) return 5;
        return 10;
    }
    // Standard 1-based boolean (0x01=Off->0, >=0x02=On->1)
    return (raw <= 0x01) ? 0 : 1;
}

static void SyncUiFeaturesFromP1CarConfig(const std::vector<uint8_t>& cc, std::map<std::string, int>& feat) {
    static const size_t n = sizeof(P1_UI_FEATURE_BINDINGS) / sizeof(P1_UI_FEATURE_BINDINGS[0]);
    for (size_t i = 0; i < n; i++) {
        size_t idx = P1_UI_FEATURE_BINDINGS[i].byteIdx;
        if (idx < cc.size()) {
            feat[P1_UI_FEATURE_BINDINGS[i].featureId] = P1RawToUiValue(P1_UI_FEATURE_BINDINGS[i].featureId, cc[idx]);
        }
    }
}

static bool MapUiFeatureToP1ByteUpdate(const std::string& feature, int uiVal, uint8_t curRaw,
                                       size_t& outByteIdx, uint8_t& outNewRaw) {
    static const size_t n = sizeof(P1_UI_FEATURE_BINDINGS) / sizeof(P1_UI_FEATURE_BINDINGS[0]);
    bool found = false;
    for (size_t i = 0; i < n; i++) {
        if (feature == P1_UI_FEATURE_BINDINGS[i].featureId) {
            outByteIdx = P1_UI_FEATURE_BINDINGS[i].byteIdx;
            found = true;
            break;
        }
    }
    if (!found) return false;

    // Preserve exact subtype when UI value is unchanged
    if (uiVal == P1RawToUiValue(feature, curRaw)) {
        outNewRaw = curRaw;
        return true;
    }

    if (feature == "DRL_MODE") {
        if (uiVal <= 0) outNewRaw = 0x01;
        else if (uiVal >= 5) outNewRaw = 0x06;
        else outNewRaw = (uint8_t)(uiVal + 1);
    } else if (feature == "CRUISE_CONTROL" || feature == "ALARM_SIREN" ||
               feature == "PARK_ASSIST" || feature == "TPMS_MODE" || feature == "TRAILER_MODULE") {
        if (uiVal <= 0) outNewRaw = 0x01;
        else if (uiVal == 1) outNewRaw = 0x02;
        else outNewRaw = 0x03;
    } else if (feature == "HEADLAMP_TYPE") {
        if (uiVal <= 0) outNewRaw = (curRaw == 0x01 || curRaw == 0x02) ? curRaw : 0x02;
        else if (uiVal == 1) outNewRaw = 0x03;
        else if (uiVal == 2) outNewRaw = 0x04;
        else outNewRaw = 0x05;
    } else if (feature == "SPEED_LIMITER") {
        if (uiVal <= 0) outNewRaw = 0x01;
        else if (uiVal == 180) outNewRaw = 0x03;
        else if (uiVal >= 240) outNewRaw = 0x04;
        else outNewRaw = 0x02;
    } else if (feature == "HEADLAMP_WASHER") {
        if (uiVal <= 0) outNewRaw = 0x01;
        else if (uiVal >= 8) outNewRaw = 0x03;
        else outNewRaw = 0x02;
    } else {
        outNewRaw = (uiVal <= 0) ? 0x01 : ((curRaw >= 0x02) ? curRaw : 0x02);
    }
    return true;
}

static bool ParseP1ByteUpdatesJson(const std::string& body,
                                   std::vector<std::pair<size_t, uint8_t>>& outUpdates,
                                   std::string& outErr) {
    outUpdates.clear();
    outErr.clear();
    size_t keyPos = body.find("\"updates\"");
    if (keyPos == std::string::npos) {
        outErr = "Eksik 'updates' alani.";
        return false;
    }
    size_t arrStart = body.find('[', keyPos);
    if (arrStart == std::string::npos) {
        outErr = "'updates' bir JSON dizisi olmalidir.";
        return false;
    }
    size_t arrEnd = body.find(']', arrStart);
    if (arrEnd == std::string::npos) {
        outErr = "'updates' JSON dizisi kapatilmamis.";
        return false;
    }

    size_t cur = arrStart + 1;
    std::map<size_t, uint8_t> merged;
    while (cur < arrEnd) {
        size_t objStart = body.find('{', cur);
        if (objStart == std::string::npos || objStart >= arrEnd) break;
        size_t objEnd = body.find('}', objStart);
        if (objEnd == std::string::npos || objEnd > arrEnd) {
            outErr = "Gecersiz 'updates' nesnesi.";
            return false;
        }
        std::string obj = body.substr(objStart, objEnd - objStart + 1);
        int bIdx = GetJsonInt(obj, "byte", -1);
        int bVal = GetJsonInt(obj, "val", -999);
        if (bVal == -999) bVal = GetJsonInt(obj, "value", -999);
        if (bIdx < 2 || bIdx >= 142) {
            outErr = "Gecersiz P1 CarConfig bayt indeksi (yalnizca 2..141 degistirilebilir): " + std::to_string(bIdx);
            return false;
        }
        if (bVal < 0 || bVal > 255) {
            outErr = "Gecersiz bayt degeri (0..255 olmali): " + std::to_string(bVal);
            return false;
        }
        merged[(size_t)bIdx] = (uint8_t)bVal;
        cur = objEnd + 1;
    }

    if (merged.empty()) {
        outErr = "Uygulanacak en az bir CarConfig degisikligi belirtilmelidir.";
        return false;
    }
    for (std::map<size_t, uint8_t>::const_iterator it = merged.begin(); it != merged.end(); ++it) {
        outUpdates.push_back(std::make_pair(it->first, it->second));
    }
    return true;
}

static bool ValidateP1ByteUpdatesPolicy(const std::vector<std::pair<size_t, uint8_t>>& updates,
                                        bool allowCriticalHw,
                                        std::string& outErr) {
    outErr.clear();
    if (updates.empty()) {
        outErr = "Degistirilecek parametre yok.";
        return false;
    }
    for (size_t i = 0; i < updates.size(); i++) {
        size_t idx = updates[i].first;
        if (idx < 2 || idx >= 142) {
            outErr = "Bayt [" + std::to_string(idx) + "] baslik/checksum alanidir ve dogrudan duzenlenemez.";
            return false;
        }
        P1CarConfigByteMeta meta;
        GetP1CarConfigMeta(idx, meta);
        if (meta.isCriticalHw && !allowCriticalHw) {
            outErr = "CRITICAL_HW_LOCK: Bayt [" + std::to_string(idx) + "] (" + std::string(meta.nameTr) +
                     ") arac kimligi/motor/sanziman kritik ayaridir. Degistirmek icin kritik kilidi acin.";
            return false;
        }
    }
    return true;
}

static bool SaveBinaryFileExact(const std::string& path, const std::vector<uint8_t>& bytes, std::string& outErr) {
    outErr.clear();
    {
        std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
        if (!ofs.is_open()) {
            outErr = "Yedek dosyasi olusturulamadi: " + path;
            return false;
        }
        if (!bytes.empty()) {
            ofs.write((const char*)bytes.data(), (std::streamsize)bytes.size());
        }
        ofs.flush();
        if (!ofs.good()) {
            outErr = "Yedek dosyasi yazma hatasi: " + path;
            return false;
        }
    }
    std::ifstream check(path, std::ios::binary | std::ios::ate);
    if (!check.is_open() || (size_t)check.tellg() != bytes.size()) {
        outErr = "Yedek dosyasi boyut dogrulamasi basarisiz: " + path;
        return false;
    }
    return true;
}

struct P1SblCleanupGuard {
    unsigned long tempFilterId;
    bool progModeEntered;
    bool sblStarted;
    bool cleaned;

    P1SblCleanupGuard()
        : tempFilterId(0), progModeEntered(false), sblStarted(false), cleaned(false) {}

    void Begin() {
        if (g_vci.PassThruStopPeriodicMsg) {
            if (g_vci.channelHsCan && g_vci.periodicHsKeepId) {
                g_vci.PassThruStopPeriodicMsg(g_vci.channelHsCan, g_vci.periodicHsKeepId);
                g_vci.periodicHsKeepId = 0;
            }
            if (g_vci.hasMsCan && g_vci.channelMsCan && g_vci.periodicMsKeepId) {
                g_vci.PassThruStopPeriodicMsg(g_vci.channelMsCan, g_vci.periodicMsKeepId);
                g_vci.periodicMsKeepId = 0;
            }
            g_vci.keepAliveActive = false;
        }
        if (g_vci.PassThruStartMsgFilter && g_vci.channelHsCan) {
            PASSTHRU_MSG maskAll = {0}, patAll = {0};
            maskAll.ProtocolID = g_vci.hsProtocol;
            maskAll.TxFlags = CAN_29BIT_ID;
            maskAll.DataSize = 4;
            patAll.ProtocolID = g_vci.hsProtocol;
            patAll.TxFlags = CAN_29BIT_ID;
            patAll.DataSize = 4;
            g_vci.PassThruStartMsgFilter(g_vci.channelHsCan, PASS_FILTER, &maskAll, &patAll, NULL, &tempFilterId);
        }
    }

    void Cleanup() {
        if (cleaned) return;
        cleaned = true;
        if (g_vci.isConnected && !g_vci.isSimulator && g_vci.PassThruWriteMsgs && g_vci.channelHsCan) {
            if (progModeEntered) {
                if (sblStarted) {
                    const uint8_t exitSbl[8] = { 0x50, 0xC8, 0, 0, 0, 0, 0, 0 };
                    PASSTHRU_MSG m;
                    PackCanFrame(m, 0x000FFFFE, exitSbl, 8, g_vci.hsProtocol);
                    unsigned long n = 1;
                    g_vci.PassThruWriteMsgs(g_vci.channelHsCan, &m, &n, 100);
                    std::this_thread::sleep_for(std::chrono::milliseconds(300));
                }
                const uint8_t rst[8] = { 0xFF, 0xC8, 0, 0, 0, 0, 0, 0 };
                for (int k = 0; k < 25; k++) {
                    PASSTHRU_MSG mh;
                    PackCanFrame(mh, 0x000FFFFE, rst, 8, g_vci.hsProtocol);
                    unsigned long nh = 1;
                    g_vci.PassThruWriteMsgs(g_vci.channelHsCan, &mh, &nh, 100);
                    if (g_vci.hasMsCan && g_vci.channelMsCan) {
                        PASSTHRU_MSG mm;
                        PackCanFrame(mm, 0x000FFFFE, rst, 8, g_vci.msProtocol);
                        unsigned long nm = 1;
                        g_vci.PassThruWriteMsgs(g_vci.channelMsCan, &mm, &nm, 100);
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
            }
            if (tempFilterId != 0 && g_vci.PassThruStopMsgFilter) {
                g_vci.PassThruStopMsgFilter(g_vci.channelHsCan, tempFilterId);
                tempFilterId = 0;
            }
            if (progModeEntered) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1500));
            }
            DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
            if (g_vci.hasMsCan && g_vci.channelMsCan) {
                DrainRxBufferOnChannel_Locked(g_vci.channelMsCan);
            }
            StartD2KeepDiagSession_Locked();
        }
    }

    ~P1SblCleanupGuard() {
        Cleanup();
    }
};

static bool TxPblSblDiag_Locked(unsigned long chan, unsigned long proto, const uint8_t* data8) {
    if (!chan || !g_vci.PassThruWriteMsgs) return false;
    PASSTHRU_MSG m;
    PackCanFrame(m, 0x000FFFFE, data8, 8, proto);
    unsigned long n = 1;
    return g_vci.PassThruWriteMsgs(chan, &m, &n, 200) == STATUS_NOERROR;
}

template <typename PredFn>
static bool WaitPblSblFrameOnChan_Locked(unsigned long chan, PredFn pred, uint8_t* outData8, uint32_t& outCanId,
                                         int timeoutMs, std::string& outSeenSummary) {
    outSeenSummary.clear();
    if (!chan || !g_vci.PassThruReadMsgs) return false;
    std::vector<std::string> seenOther;
    auto start = std::chrono::steady_clock::now();
    while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count() < timeoutMs) {
        PASSTHRU_MSG rx[32];
        unsigned long numRx = 32;
        long st = g_vci.PassThruReadMsgs(chan, rx, &numRx, 35);
        if ((st == STATUS_NOERROR || st == 0x09) && numRx > 0) {
            for (unsigned long i = 0; i < numRx; i++) {
                if ((rx[i].RxStatus & 0x01UL) != 0) continue; // ignore TX echoes
                if (rx[i].DataSize != 12) continue;
                uint32_t rxId = ((uint32_t)rx[i].Data[0] << 24) | ((uint32_t)rx[i].Data[1] << 16) |
                                ((uint32_t)rx[i].Data[2] << 8) | (uint32_t)rx[i].Data[3];
                if (rxId == 0x000FFFFE) continue;
                const uint8_t* d = &rx[i].Data[4];
                if (pred(rxId, d)) {
                    memcpy(outData8, d, 8);
                    outCanId = rxId;
                    return true;
                }
                if (seenOther.size() < 6) {
                    char fbuf[64];
                    sprintf(fbuf, "0x%08X:%02X%02X%02X%02X", rxId, d[0], d[1], d[2], d[3]);
                    seenOther.push_back(fbuf);
                }
            }
        }
    }
    for (size_t i = 0; i < seenOther.size(); i++) {
        if (i > 0) outSeenSummary += ", ";
        outSeenSummary += seenOther[i];
    }
    return false;
}

template <typename PredFn>
static bool WaitPblSblFrame_Locked(PredFn pred, uint8_t* outData8, uint32_t& outCanId,
                                   int timeoutMs, std::string& outSeenSummary) {
    return WaitPblSblFrameOnChan_Locked(g_vci.channelHsCan, pred, outData8, outCanId, timeoutMs, outSeenSummary);
}

static bool ExecuteP1Sector0CarConfigWrite_Locked(const std::vector<uint8_t>& pinBytes,
                                                 const std::vector<std::pair<size_t, uint8_t>>& updates,
                                                 bool allowCriticalHw,
                                                 bool allowUnmeasuredVoltage,
                                                 std::vector<uint8_t>& outFinalCc142,
                                                 std::string& outJsonResp) {
    outFinalCc142.clear();

    if (!g_vci.isConnected || g_vci.isSimulator || !g_vci.channelHsCan) {
        outJsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Fiziksel CEM 0x50 bağlantısı gereklidir.\"}";
        return false;
    }
    if (pinBytes.size() != 6) {
        outJsonResp = "{\"success\":false,\"error\":\"SECURITY_ACCESS_DENIED: Geçerli 6-byte (12 hex karakter) CEM PIN kodu girilmelidir.\"}";
        return false;
    }
    std::string policyErr;
    if (!ValidateP1ByteUpdatesPolicy(updates, allowCriticalHw, policyErr)) {
        outJsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(policyErr) + "\"}";
        return false;
    }

    // Measure battery voltage directly from J2534 hardware
    double volt = ReadHardwareBatteryVoltage_Locked();
    if (volt > 0.0 && volt < 12.2) {
        std::ostringstream ss;
        ss << "{\"success\":false,\"error\":\"VOLTAGE_SAFETY_LOCK: Ölçülen akü voltajı "
           << std::fixed << std::setprecision(1) << volt
           << "V (< 12.2V). Flash silme/yazma güvenlik gereği durduruldu.\"}";
        outJsonResp = ss.str();
        return false;
    }
    if (volt <= 0.0 && !allowUnmeasuredVoltage) {
        outJsonResp = "{\"success\":false,\"errorCode\":\"VOLTAGE_UNMEASURED\",\"error\":\"Adaptör Pin-16 akü voltajı ölçemedi (0.0V / Teensy VBATT yok). Harici akü şarj cihazı (>=12.5V) bağlıysa onayla devam edin.\"}";
        return false;
    }

    // Pre-verify SBL binary and backup directory before touching CAN bus
    std::vector<std::pair<uint16_t, std::vector<uint8_t>>> sblRecords;
    std::string sblSha256, sblErr;
    if (!LoadAndVerifyP1SblHex(sblRecords, sblSha256, sblErr)) {
        outJsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(sblErr) + "\"}";
        return false;
    }

    std::string backupDir = GetExeDir() + "\\backups\\cem_sector0_backups";
    if (!EnsureDirectoryRecursive(backupDir)) {
        outJsonResp = "{\"success\":false,\"error\":\"Yedek klasörü oluşturulamadı: " + EscapeJson(backupDir) + "\"}";
        return false;
    }

    // Step 4: Read Normal-Mode D2 0xB9 0xFC & 0xB9 0xFB baseline
    SendD2KeepAliveBurst_Locked();
    std::vector<uint8_t> rxB9FC, rxB9FB;
    if (!SendReceiveD2_Locked(false, 0x50, { 0xB9, 0xFC }, rxB9FC, 800) ||
        rxB9FC.size() < 145 || rxB9FC[1] != 0xF9 || rxB9FC[2] != 0xFC) {
        if (g_vci.hasMsCan) {
            std::vector<uint8_t> rxPjb;
            if (SendReceiveD2_Locked(true, 0x4F, { 0xB9, 0xFC }, rxPjb, 500) &&
                rxPjb.size() == 145 && rxPjb[1] == 0xF9 && rxPjb[2] == 0xFC) {
                LatchReadOnlySession_Locked("PJB_0x4F_MS_CAN");
                outJsonResp = "{\"success\":false,\"errorCode\":\"READ_ONLY_VARIANT_LOCK\",\"readOnlySession\":true,\"readOnlyReason\":\"PJB_0x4F_MS_CAN\",\"error\":\"READ_ONLY_VARIANT_LOCK: MY2011-2012 PJB 0x4F (MS-CAN) algılandı. Bu varyantın PBL/RAM-SBL yazma protokolü henüz canlı doğrulanmadığı için oturum salt-okunur kilitlendi.\"}";
                return false;
            }
        }
        outJsonResp = "{\"success\":false,\"error\":\"Normal modda CEM 0x50 üzerinden CarConfig (0xB9 0xFC) okunamadı. Kontak Konum II açık olmalıdır.\"}";
        return false;
    }
    std::vector<uint8_t> liveB9FC(rxB9FC.begin() + 3, rxB9FC.begin() + 145);
    if (liveB9FC[0] != 0x8C || CalculateP1CarConfigChecksum(liveB9FC.data()) != liveB9FC[1]) {
        outJsonResp = "{\"success\":false,\"error\":\"CEM'den okunan canlı CarConfig (0xB9 0xFC) başlık/checksum doğrulamasını geçemedi.\"}";
        return false;
    }

    if (!SendReceiveD2_Locked(false, 0x50, { 0xB9, 0xFB }, rxB9FB, 800) ||
        rxB9FB.size() < 35 || rxB9FB[1] != 0xF9 || rxB9FB[2] != 0xFB) {
        outJsonResp = "{\"success\":false,\"error\":\"Normal modda CEM 0x50 üzerinden VehicleInfo (0xB9 0xFB) okunamadı.\"}";
        return false;
    }
    std::vector<uint8_t> liveB9FB(rxB9FB.begin() + 3, rxB9FB.end());

    // Step 5: RAII Cleanup Guard + Pass-All 29-bit Filter
    P1SblCleanupGuard cleanupGuard;
    cleanupGuard.Begin();

    auto failAbort = [&](const std::string& msg) -> bool {
        cleanupGuard.Cleanup();
        outJsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(msg) + "\"}";
        return false;
    };

    // Step 6: Enter ProgMode (0xFF 0x86 on HS + MS every 5ms for 5000ms)
    cleanupGuard.progModeEntered = true;
    DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
    if (g_vci.hasMsCan && g_vci.channelMsCan) DrainRxBufferOnChannel_Locked(g_vci.channelMsCan);

    const uint8_t progReq[8] = { 0xFF, 0x86, 0, 0, 0, 0, 0, 0 };
    int txOk = 0;
    auto progEnd = std::chrono::steady_clock::now() + std::chrono::milliseconds(5000);
    while (std::chrono::steady_clock::now() < progEnd) {
        auto tickStart = std::chrono::steady_clock::now();
        if (TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, progReq)) txOk++;
        if (g_vci.hasMsCan && g_vci.channelMsCan) {
            TxPblSblDiag_Locked(g_vci.channelMsCan, g_vci.msProtocol, progReq);
        }
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - tickStart).count();
        if (elapsed < 5) std::this_thread::sleep_for(std::chrono::milliseconds(5 - elapsed));
    }
    if (txOk == 0) {
        return failAbort("Programlama modu (0xFF 0x86) CAN iletimi başarısız oldu.");
    }

    // Wait 250ms bus silence (max 5000ms)
    auto quietStart = std::chrono::steady_clock::now();
    auto silenceDeadline = quietStart + std::chrono::milliseconds(5000);
    while (std::chrono::steady_clock::now() < silenceDeadline) {
        PASSTHRU_MSG rx[32];
        unsigned long n = 32;
        bool gotOtherTraffic = false;
        if (g_vci.PassThruReadMsgs(g_vci.channelHsCan, rx, &n, 20) == STATUS_NOERROR && n > 0) {
            for (unsigned long i = 0; i < n; i++) {
                if ((rx[i].RxStatus & 0x01UL) == 0) {
                    gotOtherTraffic = true;
                    break;
                }
            }
        }
        if (gotOtherTraffic) quietStart = std::chrono::steady_clock::now();
        else if (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - quietStart).count() >= 250) {
            break;
        }
    }
    DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);

    // Step 7: PBL Handshake -> get_hw_no (0x88 -> 0x8E), start_pbl (0xC0 -> 0xC6), unlock_pin (0xBE -> 0xB9)
    uint8_t rsp[8] = {0};
    uint32_t rspCid = 0;
    std::string seenSummary;

    const uint8_t hwReq[8] = { 0x50, 0x88, 0, 0, 0, 0, 0, 0 };
    DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
    if (!TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, hwReq) ||
        !WaitPblSblFrame_Locked([](uint32_t, const uint8_t* d){ return d[0] == 0x50 && d[1] == 0x8E; }, rsp, rspCid, 2000, seenSummary)) {
        return failAbort("CEM 0x50 PBL donanım kimliği (0x88 -> 0x8E) yanıt vermedi" + (seenSummary.empty() ? "." : (" [" + seenSummary + "].")));
    }
    char hwBuf[16];
    sprintf(hwBuf, "%02X%02X%02X%02X%02X%02X", rsp[2], rsp[3], rsp[4], rsp[5], rsp[6], rsp[7]);
    std::string hwNo(hwBuf);
    if (hwNo != "000031254749" && hwNo != "000031296881" && hwNo != "000031327215") {
        return failAbort("Desteklenmeyen P1 CEM donanım numarası (" + hwNo + "). Yalnızca doğrulanmış P1 CEM donanımları desteklenir.");
    }

    const uint8_t pblStartReq[8] = { 0x50, 0xC0, 0, 0, 0, 0, 0, 0 };
    DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
    if (!TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, pblStartReq) ||
        !WaitPblSblFrame_Locked([](uint32_t, const uint8_t* d){ return d[0] == 0x50 && d[1] == 0xC6; }, rsp, rspCid, 2000, seenSummary)) {
        return failAbort("CEM 0x50 PBL başlatılamadı (0xC0 -> 0xC6).");
    }

    uint8_t pinReq[8] = { 0x50, 0xBE, pinBytes[0], pinBytes[1], pinBytes[2], pinBytes[3], pinBytes[4], pinBytes[5] };
    DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
    if (!TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, pinReq) ||
        !WaitPblSblFrame_Locked([](uint32_t, const uint8_t* d){ return d[0] == 0x50 && d[1] == 0xB9; }, rsp, rspCid, 2000, seenSummary)) {
        return failAbort("CEM 0x50 PBL PIN doğrulama yanıtı alınamadı (0xBE -> 0xB9).");
    }
    if (rsp[2] != 0x00) {
        return failAbort("SECURITY_ACCESS_DENIED: CEM 0x50 PBL PIN kodunu reddetti (0xB9 != 0x00). İşlem RAM-SBL yüklenmeden güvenle iptal edildi.");
    }

    auto jumpAddr = [&](uint16_t addr16) -> bool {
        uint8_t req[8] = { 0x50, 0x9C, 0x00, 0x00, (uint8_t)((addr16 >> 8) & 0xFF), (uint8_t)(addr16 & 0xFF), 0, 0 };
        DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
        return TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, req) &&
               WaitPblSblFrame_Locked([](uint32_t, const uint8_t* d){ return d[0] == 0x50 && d[1] == 0x9C; }, rsp, rspCid, 2000, seenSummary);
    };

    auto getChecksum = [&](uint16_t endAddr16, uint8_t& outCks) -> bool {
        uint8_t req[8] = { 0x50, 0xB4, 0x00, 0x00, (uint8_t)((endAddr16 >> 8) & 0xFF), (uint8_t)(endAddr16 & 0xFF), 0, 0 };
        if (!TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, req)) return false;
        if (!WaitPblSblFrame_Locked([](uint32_t, const uint8_t* d){ return d[0] == 0x50 && d[1] == 0xB1; }, rsp, rspCid, 2500, seenSummary)) return false;
        outCks = rsp[2];
        return true;
    };

    // Step 8: Upload verified SBL to RAM 0x1400 with per-record 0xB4 checksum verification
    if (!jumpAddr(0x1400)) {
        return failAbort("SBL başlangıç adresine (0x1400) geçilemedi.");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    for (size_t r = 0; r < sblRecords.size(); r++) {
        uint16_t recAddr = sblRecords[r].first;
        const std::vector<uint8_t>& recData = sblRecords[r].second;
        if (!jumpAddr(recAddr)) {
            return failAbort("SBL RAM adres ayarı başarısız (" + std::to_string(r + 1) + ").");
        }
        uint8_t cks = 0;
        for (size_t pos = 0; pos < recData.size(); pos += 6) {
            size_t len = ((recData.size() - pos) < 6) ? (recData.size() - pos) : 6;
            for (size_t k = 0; k < len; k++) cks = PblAddChecksum(cks, recData[pos + k]);
            uint8_t fr[8] = { 0x50, (uint8_t)((len == 6) ? 0xAE : (0xA8 + len)), 0, 0, 0, 0, 0, 0 };
            for (size_t k = 0; k < len; k++) fr[2 + k] = recData[pos + k];
            if (!TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, fr)) {
                return failAbort("SBL RAM aktarım hatası.");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(6));
        }
        DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
        uint16_t endAddr = (uint16_t)((recAddr + recData.size()) & 0xFFFFU);
        uint8_t ecuCks = 0;
        if (!getChecksum(endAddr, ecuCks) || ecuCks != cks) {
            return failAbort("SBL yükleme checksum hatası (kayıt " + std::to_string(r + 1) + ").");
        }
    }
    if (!jumpAddr(0x1400)) {
        return failAbort("SBL çalıştırma adresi (0x1400) ayarlanamadı.");
    }

    // Step 9: Start & Configure SBL with exact 8 MHz FCLKDIV=0x2B (181.8 kHz)
    const uint8_t sblGo[8] = { 0x50, 0xA0, 0, 0, 0, 0, 0, 0 };
    DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
    if (!TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, sblGo) ||
        !WaitPblSblFrame_Locked([](uint32_t, const uint8_t* d){ return d[0] == 0x50 && d[1] == 0xA0; }, rsp, rspCid, 2000, seenSummary)) {
        return failAbort("RAM-SBL başlatma komutu (0xA0) yanıt vermedi.");
    }
    if (!WaitPblSblFrame_Locked([](uint32_t, const uint8_t* d){ return d[0] == 0xFF && d[1] == 0xAF && d[2] == 0x01; }, rsp, rspCid, 5000, seenSummary)) {
        return failAbort("RAM-SBL canlılık bildirimi (0xFF 0xAF 0x01) alınamadı.");
    }
    cleanupGuard.sblStarted = true;
    uint16_t partId = (uint16_t)(((uint16_t)rsp[3] << 8) | rsp[4]);
    if (partId != 0xC001 && partId != 0xC411) {
        return failAbort("Beklenmeyen MCU PartID: 0x" + std::to_string(partId) + ".");
    }

    // Configure 8 MHz Flash clock divider (0x2B -> 181.8 kHz, within 150..200 kHz spec)
    const uint8_t cfgReq[8] = { 0x50, 0xCC, 0x2B, 0x2B, 0, 0, 0, 0 };
    DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
    if (!TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, cfgReq) ||
        !WaitPblSblFrame_Locked([](uint32_t, const uint8_t* d){ return d[0] == 0x50 && d[1] == 0xAF && d[2] == 0x02; }, rsp, rspCid, 3000, seenSummary)) {
        return failAbort("SBL FCLKDIV/FPROT yapılandırma yanıtı (0xCC -> 0xAF 0x02) alınamadı.");
    }
    uint8_t fclkdiv = rsp[4];
    uint8_t fprot = rsp[6];
    if (fprot != 0xFF || (fclkdiv & 0x80) == 0 || (fclkdiv & 0x3F) < 0x13 || (fclkdiv & 0x3F) > 0x2F) {
        char dbg[96];
        sprintf(dbg, "Güvensiz Flash yapılandırması (FPROT=0x%02X, FCLKDIV=0x%02X); yazma iptal edildi.", fprot, fclkdiv);
        return failAbort(dbg);
    }

    // Helper: read 1024-byte PPAGE 0xFF Sector 0 (0x8000..0x83FF) with checksum check
    auto readSector0 = [&](std::vector<uint8_t>& out1024, std::string& errOut) -> bool {
        const size_t kLen = 1024;
        const size_t expectedPkts = (kLen + 4) / 5; // 205
        for (int attempt = 0; attempt < 3; attempt++) {
            out1024.assign(kLen, 0xFF);
            std::vector<bool> seen(expectedPkts, false);
            size_t seenCount = 0;
            DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
            const uint8_t d0Req[8] = { 0x50, 0xD0, 0x00, 0xFF, 0x80, 0x00, 0x04, 0x00 };
            if (!TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, d0Req)) continue;

            bool pktErr = false;
            auto pktDeadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(4000);
            while (seenCount < expectedPkts && std::chrono::steady_clock::now() < pktDeadline) {
                PASSTHRU_MSG rx[32];
                unsigned long numRx = 32;
                long st = g_vci.PassThruReadMsgs(g_vci.channelHsCan, rx, &numRx, 35);
                if ((st == STATUS_NOERROR || st == 0x09) && numRx > 0) {
                    for (unsigned long i = 0; i < numRx; i++) {
                        if ((rx[i].RxStatus & 0x01UL) != 0 || rx[i].DataSize != 12) continue;
                        uint32_t rxId = ((uint32_t)rx[i].Data[0] << 24) | ((uint32_t)rx[i].Data[1] << 16) |
                                        ((uint32_t)rx[i].Data[2] << 8) | (uint32_t)rx[i].Data[3];
                        if (rxId == 0x000FFFFE) continue;
                        const uint8_t* d = &rx[i].Data[4];
                        if (d[0] >= 0xA9 && d[0] <= 0xAD) {
                            size_t rxlen = (size_t)(d[0] - 0xA8);
                            size_t pktNo = ((size_t)d[1] << 8) | d[2];
                            size_t off = pktNo * 5;
                            if (pktNo >= expectedPkts || off + rxlen > kLen) {
                                pktErr = true;
                                break;
                            }
                            memcpy(&out1024[off], &d[3], rxlen);
                            if (!seen[pktNo]) {
                                seen[pktNo] = true;
                                seenCount++;
                            }
                            pktDeadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
                        }
                    }
                    if (pktErr) break;
                }
            }
            if (pktErr || seenCount != expectedPkts) continue;
            uint32_t calcSum = 0;
            for (size_t i = 0; i < kLen; i++) calcSum += out1024[i];
            uint8_t sblCks = 0;
            if (getChecksum(0x8400, sblCks) && ((calcSum & 0xFF) == sblCks)) {
                return true;
            }
        }
        errOut = "PPAGE 0xFF Sektör 0 (0x8000..0x83FF) okuma / checksum doğrulaması başarısız oldu.";
        return false;
    };

    // Step 10: Read live 1 KB Sector 0 & cross-verify against live Normal-Mode B9FC + B9FB + unused FF guards
    std::vector<uint8_t> origSector;
    std::string ioErr;
    if (!readSector0(origSector, ioErr)) {
        return failAbort(ioErr);
    }
    if (memcmp(&origSector[0x0100], liveB9FC.data(), 142) != 0) {
        return failAbort("Sektör 0 ($C100) içeriği canlı CarConfig (0xB9 0xFC) ile birebir eşleşmiyor! Güvenlik gereği yazma iptal edildi.");
    }
    size_t cmpViLen = (liveB9FB.size() < 64) ? liveB9FB.size() : 64;
    if (memcmp(&origSector[0x0000], liveB9FB.data(), cmpViLen) != 0) {
        return failAbort("Sektör 0 ($C000) içeriği canlı VehicleInfo (0xB9 0xFB) ile eşleşmiyor! Güvenlik gereği yazma iptal edildi.");
    }
    for (size_t i = 0x018E; i < 0x0200; i++) {
        if (origSector[i] != 0xFF) {
            return failAbort("Sektör 0 beklenen boşluk alanında (0x018E..0x01FF) 0xFF dışı veri tespit edildi; yazma iptal edildi.");
        }
    }
    for (size_t i = 0x0240; i < 0x0400; i++) {
        if (origSector[i] != 0xFF) {
            return failAbort("Sektör 0 beklenen boşluk alanında (0x0240..0x03FF) 0xFF dışı veri tespit edildi; yazma iptal edildi.");
        }
    }

    // Step 11: Mandatory pre-erase disk backup of exact 1024-byte Sector 0
    std::string ts = MakeTimestampString();
    std::string beforePath = backupDir + "\\CEM_" + hwNo + "_Sector0_03C000_" + ts + "_BEFORE.bin";
    if (!SaveBinaryFileExact(beforePath, origSector, ioErr)) {
        return failAbort(ioErr);
    }
    std::string beforeSha256 = Sha256Hex(origSector.data(), origSector.size());

    // Step 12: Construct modified 1024-byte Sector 0 & recompute 8-bit Byte[1] checksum
    std::vector<uint8_t> newSector = origSector;
    uint8_t oldChecksum = origSector[0x0101];
    std::vector<std::string> appliedDiffsJson;
    for (size_t i = 0; i < updates.size(); i++) {
        size_t bIdx = updates[i].first;
        uint8_t newVal = updates[i].second;
        uint8_t oldVal = origSector[0x0100 + bIdx];
        if (oldVal != newVal) {
            newSector[0x0100 + bIdx] = newVal;
            P1CarConfigByteMeta meta;
            GetP1CarConfigMeta(bIdx, meta);
            char oHex[8], nHex[8];
            sprintf(oHex, "0x%02X", oldVal);
            sprintf(nHex, "0x%02X", newVal);
            std::ostringstream ds;
            ds << "{\"byte\":" << bIdx << ",\"nameTr\":\"" << EscapeJson(meta.nameTr)
               << "\",\"oldHex\":\"" << oHex << "\",\"newHex\":\"" << nHex
               << "\",\"oldVal\":" << (int)oldVal << ",\"newVal\":" << (int)newVal << "}";
            appliedDiffsJson.push_back(ds.str());
        }
    }
    if (appliedDiffsJson.empty()) {
        cleanupGuard.Cleanup();
        outFinalCc142.assign(origSector.begin() + 0x0100, origSector.begin() + 0x018E);
        char cksBuf[8]; sprintf(cksBuf, "0x%02X", oldChecksum);
        std::ostringstream ss;
        ss << "{\"success\":true,\"noOp\":true,\"hwNo\":\"" << hwNo << "\",\"partId\":\"0x"
           << std::hex << std::uppercase << partId << std::dec << "\","
           << "\"oldChecksumHex\":\"" << cksBuf << "\",\"newChecksumHex\":\"" << cksBuf << "\","
           << "\"beforeSha256\":\"" << beforeSha256 << "\",\"afterSha256\":\"" << beforeSha256 << "\","
           << "\"backupPath\":\"" << EscapeJson(beforePath) << "\",\"diffs\":[],"
           << "\"livePostVerify\":true,"
           << "\"steps\":[\"Secili ayarlar zaten CEM ile ayni; Flash silme/yazma yapilmadi.\"],"
           << "\"message\":\"Secili degerler mevcut CEM yapılandırmasıyla zaten aynı.\"}";
        outJsonResp = ss.str();
        return true;
    }

    uint8_t newChecksum = CalculateP1CarConfigChecksum(&newSector[0x0100]);
    newSector[0x0101] = newChecksum;

    // Verify strict byte isolation: ONLY 0x0101..0x018D may differ
    if (memcmp(&newSector[0x0000], &origSector[0x0000], 0x0101) != 0 ||
        memcmp(&newSector[0x018E], &origSector[0x018E], 1024 - 0x018E) != 0) {
        return failAbort("Sektör izolasyon doğrulaması başarısız (VehicleInfo/kalibrasyon alanı etkilendi); yazma iptal edildi.");
    }

    // Step 13: Erase Sector 0 (0xF8) + Word Program non-FFFF pairs (0xDA) + Readback Verify (+ Automatic Rollback on Error)
    auto programAndVerifySector = [&](const std::vector<uint8_t>& target1024,
                                      std::vector<uint8_t>& outReadback,
                                      int& outWordsWritten,
                                      std::string& outStageErr) -> bool {
        outStageErr.clear();
        outWordsWritten = 0;

        // Note: SBL responds to 0xF8 and 0xDA using even CAN ID 0x00000000; pass-all 29-bit filter is active.
        const uint8_t eraseReq[8] = { 0x50, 0xF8, 0x00, 0xFF, 0x80, 0x00, 0x00, 0x00 };
        DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
        if (!TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, eraseReq) ||
            !WaitPblSblFrame_Locked([](uint32_t, const uint8_t* d){ return d[0] == 0x50 && d[1] == 0xF9; }, rsp, rspCid, 3500, seenSummary)) {
            outStageErr = "Sektör silme (0xF8 -> 0xF9) zaman aşımına uğradı" + (seenSummary.empty() ? "." : (" [" + seenSummary + "]."));
            return false;
        }
        if (rsp[2] != 0x00) {
            char eb[96];
            sprintf(eb, "Sektör silme hata kodu döndürdü: 0x%02X (FCLKDIV=0x%02X).", rsp[2], rsp[4]);
            outStageErr = eb;
            return false;
        }

        for (size_t off = 0; off < 1024; off += 2) {
            uint8_t b0 = target1024[off];
            uint8_t b1 = target1024[off + 1];
            if (b0 == 0xFF && b1 == 0xFF) continue;
            uint16_t addr = (uint16_t)(0x8000U + off);
            const uint8_t progWord[8] = {
                0x50, 0xDA, 0x00, 0xFF,
                (uint8_t)((addr >> 8) & 0xFF), (uint8_t)(addr & 0xFF),
                b0, b1
            };
            if (!TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, progWord) ||
                !WaitPblSblFrame_Locked([](uint32_t, const uint8_t* d){ return d[0] == 0x50 && d[1] == 0xDB; }, rsp, rspCid, 1000, seenSummary)) {
                char eb[96];
                sprintf(eb, "Kelime yazma (0xDA @0x%04X) yanıt vermedi.", addr);
                outStageErr = eb;
                return false;
            }
            if (rsp[2] != 0x00) {
                char eb[96];
                sprintf(eb, "Kelime yazma (0xDA @0x%04X) hata verdi: 0x%02X.", addr, rsp[2]);
                outStageErr = eb;
                return false;
            }
            outWordsWritten++;
        }

        if (!readSector0(outReadback, outStageErr)) {
            return false;
        }
        if (outReadback != target1024) {
            outStageErr = "Yazma sonrası 1024-bayt Flash geri okuma doğrulaması uyuşmuyor!";
            return false;
        }
        return true;
    };

    std::vector<uint8_t> readbackSector;
    int wordsProgrammed = 0;
    std::string progErr;
    if (!programAndVerifySector(newSector, readbackSector, wordsProgrammed, progErr)) {
        // Attempt immediate in-RAM SBL rollback to origSector while CEM is still in SBL
        std::vector<uint8_t> rollbackSector;
        int rbWords = 0;
        std::string rbErr;
        bool rbOk = programAndVerifySector(origSector, rollbackSector, rbWords, rbErr);
        return failAbort(progErr + (rbOk ? " [OTOMATIK GERI YUKLEME BASARILI: Orijinal Sektör 0 eksiksiz geri yüklendi!]"
                                         : (" [GERI YUKLEME HATASI: " + rbErr + " - Yedek dosyası: " + beforePath + "]")));
    }

    std::string verifiedPath = backupDir + "\\CEM_" + hwNo + "_Sector0_03C000_" + ts + "_VERIFIED.bin";
    SaveBinaryFileExact(verifiedPath, readbackSector, ioErr);
    std::string afterSha256 = Sha256Hex(readbackSector.data(), readbackSector.size());

    // Step 14: Cleanly exit SBL -> Reset ECU -> Restore filters/keepalive -> Read Live 0xB9 0xFC to verify
    cleanupGuard.Cleanup();

    bool livePostVerify = false;
    std::vector<uint8_t> postRx;
    for (int retry = 0; retry < 3; retry++) {
        SendD2KeepAliveBurst_Locked();
        if (SendReceiveD2_Locked(false, 0x50, { 0xB9, 0xFC }, postRx, 800) &&
            postRx.size() >= 145 && postRx[1] == 0xF9 && postRx[2] == 0xFC) {
            livePostVerify = (memcmp(&postRx[3], &newSector[0x0100], 142) == 0);
            if (livePostVerify) break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(350));
    }

    outFinalCc142.assign(readbackSector.begin() + 0x0100, readbackSector.begin() + 0x018E);

    char oldCksBuf[8], newCksBuf[8], fclkBuf[8];
    sprintf(oldCksBuf, "0x%02X", oldChecksum);
    sprintf(newCksBuf, "0x%02X", newChecksum);
    sprintf(fclkBuf, "0x%02X", fclkdiv);

    std::ostringstream ss;
    ss << "{\"success\":true,\"hwNo\":\"" << hwNo << "\",\"partId\":\"0x"
       << std::hex << std::uppercase << partId << std::dec << "\","
       << "\"voltage\":" << std::fixed << std::setprecision(1) << volt << ","
       << "\"fclkdiv\":\"" << fclkBuf << "\","
       << "\"oldChecksumHex\":\"" << oldCksBuf << "\","
       << "\"newChecksumHex\":\"" << newCksBuf << "\","
       << "\"wordsProgrammed\":" << wordsProgrammed << ","
       << "\"beforeSha256\":\"" << beforeSha256 << "\","
       << "\"afterSha256\":\"" << afterSha256 << "\","
       << "\"backupPath\":\"" << EscapeJson(beforePath) << "\","
       << "\"verifiedPath\":\"" << EscapeJson(verifiedPath) << "\","
       << "\"livePostVerify\":" << (livePostVerify ? "true" : "false") << ","
       << "\"diffs\":[";
    for (size_t i = 0; i < appliedDiffsJson.size(); i++) {
        if (i > 0) ss << ",";
        ss << appliedDiffsJson[i];
    }
    ss << "],\"steps\":[";
    ss << "\"1. Önkoşul: Akü " << ((volt > 0.0) ? (std::to_string(volt).substr(0, 4) + "V") : "Kullanıcı Onaylı (>12.5V)") << " · RAM-SBL SHA-256 doğrulandı\",";
    ss << "\"2. Normal modda mevcut D2 0xB9 0xFC (142 B) ve 0xB9 0xFB okundu\",";
    ss << "\"3. CAN ağı Programlama Moduna alındı (0xFF 0x86) · HW=" << hwNo << " · PIN (0xBE -> 0xB9 0x00) açıldı\",";
    ss << "\"4. RAM-SBL 0x1400 adresine yüklendi ve FCLKDIV=" << fclkBuf << ", FPROT=0xFF doğrulandı\",";
    ss << "\"5. Canlı 1 KB Sektör 0 ($C000..$C3FF) okunup diske yedeklendi (_BEFORE.bin)\",";
    ss << "\"6. Sektör 0 silindi (0xF8), " << wordsProgrammed << " kelime programlandı (0xDA), 8-bit Checksum " << oldCksBuf << " -> " << newCksBuf << "\",";
    ss << "\"7. 1024-bayt Flash geri okuma ve yeniden başlatma sonrası canlı 0xB9 0xFC " << (livePostVerify ? "BİREBİR DOĞRULANDI" : "YENİDEN OTURUM BEKLENİYOR") << "\"";
    ss << "],\"message\":\"Volvo P1 CEM CarConfig (PPAGE 0xFF Sektör 0) başarıyla güncellendi ve doğrulandı.\"}";
    outJsonResp = ss.str();
    return true;
}

// ============================================================================
// Generalized RAM-SBL Memory Engine (DIM 0x51, CEM 0x50 HS-CAN, CEML 0x40 MS-CAN)
// Author: Ayem Kaan Yildirim · https://kaanyildirim.com/ · https://github.com/AyemKaan/volvo-passthru-cem
// ============================================================================

struct SblMemRegion {
    uint8_t pageStart;
    uint16_t addrStart;
    int pageCount;
    uint16_t pageSize;
};

struct SblChipProfile {
    std::string name;
    size_t flashTotalSize;
    std::vector<SblMemRegion> flashRegions;
    size_t eepromTotalSize;
    std::vector<SblMemRegion> eepromRegions;
    bool allowFlashWrite;
    size_t pblProtectedTailBytes;
};

struct SblEcuTargetSpec {
    std::string key;
    std::string fileTag;
    std::string displayName;
    uint8_t ecuId;
    bool useMsCan;
    bool needsPin;
    bool useUploadCks;
    uint16_t startAddr;
    uint8_t writeClkDiv;
    std::string sblRelPath;
    std::string sblSha256;
};

struct SblHwProfile {
    std::string targetKey;
    std::string hwNo;
    std::string chipName;
    std::vector<uint16_t> expectedPartIds;
};

struct SblChangedSector {
    uint8_t pageNum;
    uint16_t addr;
    size_t flatOffset;
    uint16_t size;
};

struct SblBackupFileEntry {
    std::string relPath;
    std::string name;
    size_t size;
    std::string modified;
    uint64_t sortTime;
};

static std::vector<uint8_t> ParseHexPinBytes(const std::string& pinCode) {
    std::vector<uint8_t> pinBytes;
    std::string cleanPin;
    for (size_t i = 0; i < pinCode.size(); i++) {
        char c = pinCode[i];
        if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f')) cleanPin += c;
    }
    for (size_t i = 0; i + 1 < cleanPin.size(); i += 2) {
        pinBytes.push_back((uint8_t)strtoul(cleanPin.substr(i, 2).c_str(), NULL, 16));
    }
    return pinBytes;
}

static bool GetSblTargetSpec(const std::string& key, SblEcuTargetSpec& outSpec) {
    if (key == "dim") {
        outSpec = {
            "dim", "DIM_0x51", "DIM (0x51 · MS-CAN)", 0x51, true, false, false, 0x3000, 0x27,
            "tools\\cem_sbl_dumper\\sbl\\SBL_HC12S_CAN0_3000.hex",
            "977516DAA73CAB4DC84394A1798F564752C67E2E4A0CDE5E022CB14C81B61EDB"
        };
        return true;
    }
    if (key == "cem_hs") {
        outSpec = {
            "cem_hs", "CEM_HS_0x50", "CEM (0x50 · HS-CAN)", 0x50, false, true, true, 0x1400, 0x2B,
            "tools\\cem_sbl_dumper\\sbl\\SBL_HC12S9X_CAN4_1400.hex",
            "17FA3FEEB404DB403B0D4E8DA32C6BA3D4FAC9904D0534A43D2400E276D51A14"
        };
        return true;
    }
    if (key == "cem_ls") {
        outSpec = {
            "cem_ls", "CEML_LS_0x40", "CEML (0x40 · MS-CAN)", 0x40, true, false, false, 0x1400, 0x13,
            "tools\\cem_sbl_dumper\\sbl\\SBL_HC12S9X_CAN0_1400.hex",
            "4FA6515CEDBF6D245255EAE185F50CE245FD4841D381BDF1CAEB1A6E6D34F256"
        };
        return true;
    }
    if (key == "ecm_hs") {
        outSpec = {
            "ecm_hs", "ECM_EDC16_0x11", "ECM (0x7A/0x11 · HS-CAN · EDC16C34)", 0x11, false, false, true, 0x0000, 0x00,
            "sbl_rw\\SBL_MPC562_EDC16_RW_7FC000.hex",
            "158837B27742AB96E4E49972B01C209449FC72A504CEE7FDC7338717E76ADBC8"
        };
        return true;
    }
    return false;
}

static bool GetSblChipProfile(const std::string& chipName, SblChipProfile& outChip) {
    if (chipName == "MC9S12XDT256") {
        outChip.name = "MC9S12XDT256";
        outChip.flashTotalSize = 262144;
        outChip.flashRegions = { { 0xE0, 0x8000, 8, 16384 }, { 0xF8, 0x8000, 8, 16384 } };
        outChip.eepromTotalSize = 4096;
        outChip.eepromRegions = { { 0xFC, 0x0800, 3, 1024 }, { 0xFF, 0x0C00, 1, 1024 } };
        outChip.allowFlashWrite = true;
        outChip.pblProtectedTailBytes = 2048;
        return true;
    }
    if (chipName == "MC9S12XDT384") {
        outChip.name = "MC9S12XDT384";
        outChip.flashTotalSize = 393216;
        outChip.flashRegions = { { 0xE0, 0x8000, 8, 16384 }, { 0xF0, 0x8000, 16, 16384 } };
        outChip.eepromTotalSize = 4096;
        outChip.eepromRegions = { { 0xFC, 0x0800, 3, 1024 }, { 0xFF, 0x0C00, 1, 1024 } };
        outChip.allowFlashWrite = true;
        outChip.pblProtectedTailBytes = 2048;
        return true;
    }
    if (chipName == "MC9S12HZ256") {
        outChip.name = "MC9S12HZ256";
        outChip.flashTotalSize = 262144;
        outChip.flashRegions = { { 0x30, 0x8000, 16, 16384 } };
        outChip.eepromTotalSize = 2048;
        outChip.eepromRegions = { { 0x00, 0x0800, 1, 2048 } };
        outChip.allowFlashWrite = true;
        outChip.pblProtectedTailBytes = 2048;
        return true;
    }
    if (chipName == "MC9S12DG128B") {
        outChip.name = "MC9S12DG128B";
        outChip.flashTotalSize = 131072;
        outChip.flashRegions = { { 0x38, 0x8000, 8, 16384 } };
        outChip.eepromTotalSize = 2048;
        outChip.eepromRegions = { { 0x00, 0x0400, 1, 2048 } };
        outChip.allowFlashWrite = false;
        outChip.pblProtectedTailBytes = 2048;
        return true;
    }
    if (chipName == "MPC562_EDC16C34") {
        outChip.name = "MPC562_EDC16C34";
        outChip.flashTotalSize = 2097152;
        outChip.flashRegions = { { 0x00, 0x0000, 128, 16384 } };
        outChip.eepromTotalSize = 0;
        outChip.eepromRegions.clear();
        outChip.allowFlashWrite = true;
        outChip.pblProtectedTailBytes = 0;
        return true;
    }
    return false;
}

static bool LookupSblHwProfile(const std::string& targetKey, const std::string& hwNoRaw, SblHwProfile& outProf) {
    std::string hw = hwNoRaw;
    std::transform(hw.begin(), hw.end(), hw.begin(), [](unsigned char c){ return (char)std::toupper(c); });
    static const SblHwProfile kTable[] = {
        { "cem_hs", "000031254749", "MC9S12XDT256", { 0xC001, 0xC411 } },
        { "cem_ls", "000031254749", "MC9S12XDT256", { 0xC001, 0xC411 } },
        { "cem_hs", "000031296881", "MC9S12XDT256", { 0xC001, 0xC411 } },
        { "cem_ls", "000031296881", "MC9S12XDT384", { 0xC411, 0xC001 } },
        { "cem_hs", "000031327215", "MC9S12XDT384", { 0xC411 } },
        { "cem_ls", "000031327215", "MC9S12XDT384", { 0xC411 } },
        { "dim",    "000031296236", "MC9S12HZ256",  { 0x1403 } },
        { "dim",    "000031296228", "MC9S12HZ256",  { 0x1403 } },
        { "dim",    "000031296237", "MC9S12HZ256",  { 0x1403 } },
        { "dim",    "000030669187", "MC9S12DG128B", { 0x0100 } },
        { "ecm_hs", "000031211076", "MPC562_EDC16C34", { 0x3520, 0x3521, 0x3522, 0x3530 } }
    };
    for (size_t i = 0; i < sizeof(kTable) / sizeof(kTable[0]); i++) {
        if (kTable[i].targetKey == targetKey && kTable[i].hwNo == hw) {
            outProf = kTable[i];
            return true;
        }
    }
    if (targetKey == "ecm_hs" && hw.size() == 12 && hw != "000000000000") {
        bool allHex = true;
        for (size_t i = 0; i < hw.size(); i++) {
            if (!std::isxdigit((unsigned char)hw[i])) { allHex = false; break; }
        }
        if (allHex) {
            outProf = { "ecm_hs", hw, "MPC562_EDC16C34", { 0x3520, 0x3521, 0x3522, 0x3530, 0x3610, 0x3620 } };
            return true;
        }
    }
    return false;
}

static std::vector<SblMemRegion> GetChipRegions(const SblChipProfile& chip, bool isFlash, size_t& outTotalSize) {
    outTotalSize = isFlash ? chip.flashTotalSize : chip.eepromTotalSize;
    return isFlash ? chip.flashRegions : chip.eepromRegions;
}

static bool PlanSblDiffWrite(const SblChipProfile& chip,
                             bool isFlash,
                             const std::vector<uint8_t>& origData,
                             const std::vector<uint8_t>& uploadedData,
                             std::vector<uint8_t>& outEffectiveTarget,
                             std::vector<SblChangedSector>& outChangedSectors,
                             size_t& outPblDiffBytes,
                             std::string& outErr) {
    outEffectiveTarget.clear();
    outChangedSectors.clear();
    outPblDiffBytes = 0;
    outErr.clear();

    size_t expectedSize = 0;
    std::vector<SblMemRegion> regions = GetChipRegions(chip, isFlash, expectedSize);
    if (origData.size() != expectedSize) {
        outErr = "Mevcut ECU bellek boyutu beklenenle eşleşmiyor (" + std::to_string(origData.size()) + " != " + std::to_string(expectedSize) + ").";
        return false;
    }
    if (uploadedData.size() != expectedSize) {
        outErr = "Yüklenen dosya boyutu hedef çip (" + chip.name + ") için uygun değil: beklenen " +
                 std::to_string(expectedSize) + " bayt, dosya " + std::to_string(uploadedData.size()) + " bayt.";
        return false;
    }
    if (isFlash && !chip.allowFlashWrite) {
        outErr = "Bu MCU (" + chip.name + ") için SBL Flash yazma güvenlik gereği kilitlidir (512B donanım sektörü / 1024B SBL uyumsuzluğu); yalnızca okuma ve EEPROM yazma desteklenir.";
        return false;
    }
    if (isFlash) {
        if (expectedSize < 0xF1) {
            outErr = "Geçersiz Flash boyutu.";
            return false;
        }
        uint8_t fsec = uploadedData[expectedSize - 0xF1];
        if (fsec != 0xFE) {
            char hx[8]; sprintf(hx, "0x%02X", fsec);
            outErr = "GÜVENLİK KİLİDİ: Yüklenen Flash imajında FSEC (0xFF0F) = " + std::string(hx) +
                     " (!= 0xFE). MCU'yu kilitlememek için yazma reddedildi.";
            return false;
        }
    }

    outEffectiveTarget = uploadedData;
    if (isFlash && chip.pblProtectedTailBytes > 0 && expectedSize >= chip.pblProtectedTailBytes) {
        size_t tailStart = expectedSize - chip.pblProtectedTailBytes;
        for (size_t i = tailStart; i < expectedSize; i++) {
            if (outEffectiveTarget[i] != origData[i]) {
                outPblDiffBytes++;
                outEffectiveTarget[i] = origData[i];
            }
        }
    }

    const uint16_t sectorSize = isFlash ? 1024 : 4;
    size_t flatOffset = 0;
    for (size_t r = 0; r < regions.size(); r++) {
        const SblMemRegion& reg = regions[r];
        for (int p = 0; p < reg.pageCount; p++) {
            uint8_t pageNum = (uint8_t)(reg.pageStart + p);
            for (uint16_t off = 0; off < reg.pageSize; off += sectorSize) {
                bool differs = false;
                for (uint16_t b = 0; b < sectorSize; b++) {
                    if (origData[flatOffset + off + b] != outEffectiveTarget[flatOffset + off + b]) {
                        differs = true;
                        break;
                    }
                }
                if (differs) {
                    outChangedSectors.push_back({ pageNum, (uint16_t)(reg.addrStart + off), flatOffset + off, sectorSize });
                }
            }
            flatOffset += reg.pageSize;
        }
    }

    return true;
}

static uint16_t ReadBE16(const std::vector<uint8_t>& d, size_t off) {
    return (uint16_t)(((uint16_t)d[off] << 8) | d[off + 1]);
}

static void WriteBE16(std::vector<uint8_t>& d, size_t off, uint16_t v) {
    d[off] = (uint8_t)((v >> 8) & 0xFFU);
    d[off + 1] = (uint8_t)(v & 0xFFU);
}

static uint16_t CalcCrc16Ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; i++) {
        crc ^= ((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static bool VerifyEdc16BlockSum32Be(const uint8_t* buf, size_t totalLen, size_t startOff, size_t endOffInclusive) {
    if (!buf || endOffInclusive >= totalLen || startOff > endOffInclusive) return false;
    if (((endOffInclusive - startOff + 1) % 4) != 0) return false;
    uint32_t sum = 0xFADECAFEU;
    for (size_t off = startOff; off + 3 <= endOffInclusive; off += 4) {
        uint32_t w = ((uint32_t)buf[off] << 24) | ((uint32_t)buf[off + 1] << 16) |
                     ((uint32_t)buf[off + 2] << 8) | (uint32_t)buf[off + 3];
        sum += w;
    }
    return sum == 0xCAFEAFFEU;
}

struct Edc16ImageInfo {
    bool isValidEdc16 = false;
    bool is2Mb = false;
    bool isCal256k = false;
    bool codeCksValid = false;
    bool calCksValid = false;
    std::string bootSw = "";
    std::string appSw = "";
    std::string hwNo = "";
    std::string boschBanner = "";
};

static std::string FindBosch1037SwString(const std::vector<uint8_t>& d, size_t startOff, size_t endOff) {
    if (endOff > d.size()) endOff = d.size();
    for (size_t i = startOff; i + 10 <= endOff; i++) {
        if (d[i] == '1' && d[i + 1] == '0' && d[i + 2] == '3' && d[i + 3] == '7') {
            bool digitsOk = true;
            for (size_t k = 4; k < 10; k++) {
                if (d[i + k] < '0' || d[i + k] > '9') { digitsOk = false; break; }
            }
            if (!digitsOk) continue;
            size_t len = 10;
            while (len < 20 && i + len < endOff) {
                uint8_t c = d[i + len];
                if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_' || c == '-') {
                    len++;
                } else {
                    break;
                }
            }
            return std::string((const char*)&d[i], len);
        }
    }
    return "";
}

static bool HasAsciiTokenRange(const std::vector<uint8_t>& d, size_t startOff, size_t endOff, const char* tok) {
    size_t tlen = strlen(tok);
    if (endOff > d.size()) endOff = d.size();
    if (tlen == 0 || endOff < startOff + tlen) return false;
    for (size_t i = startOff; i + tlen <= endOff; i++) {
        if (memcmp(&d[i], tok, tlen) == 0) return true;
    }
    return false;
}

static Edc16ImageInfo AnalyzeEdc16FlashImage(const std::vector<uint8_t>& data) {
    Edc16ImageInfo info;
    if (data.size() == 2097152) {
        info.is2Mb = true;
        info.codeCksValid = VerifyEdc16BlockSum32Be(data.data(), data.size(), 0x040000, 0x0FFFFF);
        info.calCksValid = VerifyEdc16BlockSum32Be(data.data(), data.size(), 0x1C0000, 0x1FDFFF);
        info.bootSw = FindBosch1037SwString(data, 0x000000, 0x040000);
        info.appSw = FindBosch1037SwString(data, 0x040000, 0x200000);
        bool hasBanner = HasAsciiTokenRange(data, 0x000000, 0x040000, "BOSCH EDC16") ||
                         HasAsciiTokenRange(data, 0x000000, 0x040000, "EDC16C34");
        if (hasBanner) info.boschBanner = "BOSCH EDC16C34";

        // Volvo P1 EDC16C34 stores 6-byte BCD part number at 0x03FF40..0x03FF45
        bool bcdOk = true;
        bool nonZero = false;
        for (size_t i = 0; i < 6; i++) {
            uint8_t b = data[0x03FF40 + i];
            if ((b >> 4) > 9 || (b & 0x0F) > 9) { bcdOk = false; break; }
            if (b != 0) nonZero = true;
        }
        if (bcdOk && nonZero) {
            char hb[16];
            sprintf(hb, "%02X%02X%02X%02X%02X%02X",
                    data[0x03FF40], data[0x03FF41], data[0x03FF42],
                    data[0x03FF43], data[0x03FF44], data[0x03FF45]);
            info.hwNo = hb;
        }
        info.isValidEdc16 = (info.codeCksValid && info.calCksValid) || hasBanner || (!info.appSw.empty());
    } else if (data.size() == 262144) {
        info.isCal256k = true;
        info.calCksValid = VerifyEdc16BlockSum32Be(data.data(), data.size(), 0x000000, 0x03DFFF);
        info.appSw = FindBosch1037SwString(data, 0x000000, 0x040000);
        bool hasEdcStr = HasAsciiTokenRange(data, 0x000000, 0x040000, "EDC16");
        info.isValidEdc16 = info.calCksValid && (!info.appSw.empty() || hasEdcStr);
    }
    return info;
}

static bool HasEdc16Cal256kSignature(const std::vector<uint8_t>& data) {
    if (data.size() != 262144) return false;
    Edc16ImageInfo info = AnalyzeEdc16FlashImage(data);
    return info.isValidEdc16;
}

static uint16_t CalculateP1CemHsRomChecksum(const std::vector<uint8_t>& flash256k) {
    if (flash256k.size() != 262144) return 0;
    uint32_t sum = 0;
    for (size_t i = 0; i < 0x20000; i++) sum += flash256k[i];
    for (size_t i = 0x3C400; i < 0x3F7FE; i++) sum += flash256k[i];
    return (uint16_t)(sum & 0xFFFFU);
}

static bool HasP1CemHsRomChecksumCode(const std::vector<uint8_t>& flashData) {
    if (flashData.size() != 262144) return false;
    for (size_t i = 0; i + 4 <= flashData.size(); i++) {
        if (flashData[i] == 0xB3 && flashData[i + 1] == 0xF7 &&
            flashData[i + 2] == 0xFE && flashData[i + 3] == 0x27) {
            return true;
        }
    }
    return false;
}

static bool HasP1CemCarConfigHeader(const std::vector<uint8_t>& flashData) {
    if (flashData.size() < 0x4000) return false;
    size_t ccOff = flashData.size() - 0x3F00;
    if (ccOff + 142 > flashData.size() || flashData[ccOff] != 0x8C) return false;
    for (size_t i = 2; i < 142; i++) {
        uint8_t b = flashData[ccOff + i];
        if (b != 0x00 && b != 0xFF) return true;
    }
    return false;
}

static bool HasP1CemCarConfigSignature(const std::vector<uint8_t>& flashData) {
    if (flashData.size() < 0x4000) return false;
    size_t ccOff = flashData.size() - 0x3F00;
    if (ccOff + 142 > flashData.size()) return false;
    return flashData[ccOff] == 0x8C && CalculateP1CarConfigChecksum(&flashData[ccOff]) == flashData[ccOff + 1];
}

struct SblChecksumReport {
    bool hasCarConfig = false;
    bool carConfigValid = true;
    size_t ccOff = 0;
    uint8_t ccStored = 0;
    uint8_t ccCalc = 0;

    bool hasRomChecksum = false;
    bool romValid = true;
    bool romBaselineVerified = false;
    uint16_t romStored = 0;
    uint16_t romCalc = 0;
};

static void AnalyzeSblImageChecksums(const std::string& targetKey,
                                     bool isFlash,
                                     const std::vector<uint8_t>& data,
                                     const std::vector<uint8_t>* optBaseline,
                                     SblChecksumReport& outRep) {
    outRep = SblChecksumReport();
    if (targetKey != "cem_hs" || !isFlash) return;
    if (data.size() != 262144 && data.size() != 393216) return;

    size_t ccOff = data.size() - 0x3F00;
    bool ccAllowed = HasP1CemCarConfigHeader(data);
    if (optBaseline != NULL) {
        ccAllowed = ccAllowed && (optBaseline->size() == data.size()) &&
                    (*optBaseline)[ccOff] == 0x8C &&
                    (CalculateP1CarConfigChecksum(&(*optBaseline)[ccOff]) == (*optBaseline)[ccOff + 1]);
    }
    if (ccAllowed) {
        outRep.hasCarConfig = true;
        outRep.ccOff = ccOff;
        outRep.ccStored = data[ccOff + 1];
        outRep.ccCalc = CalculateP1CarConfigChecksum(&data[ccOff]);
        outRep.carConfigValid = (outRep.ccStored == outRep.ccCalc);
    }

    if (data.size() == 262144) {
        bool romAllowed = false;
        if (optBaseline != NULL) {
            if (optBaseline->size() == 262144 && HasP1CemHsRomChecksumCode(*optBaseline) &&
                CalculateP1CemHsRomChecksum(*optBaseline) == ReadBE16(*optBaseline, 0x3F7FE)) {
                outRep.romBaselineVerified = true;
                romAllowed = true;
            }
        } else {
            if (HasP1CemCarConfigHeader(data) && HasP1CemHsRomChecksumCode(data)) {
                romAllowed = true;
            }
        }
        if (romAllowed) {
            outRep.hasRomChecksum = true;
            outRep.romStored = ReadBE16(data, 0x3F7FE);
            outRep.romCalc = CalculateP1CemHsRomChecksum(data);
            outRep.romValid = (outRep.romStored == outRep.romCalc);
        }
    }
}

static bool ApplyVerifiedSblChecksums(const std::string& targetKey,
                                      bool isFlash,
                                      std::vector<uint8_t>& data,
                                      const std::vector<uint8_t>* optBaseline,
                                      SblChecksumReport& outBeforeRep,
                                      std::vector<std::string>& outActions) {
    outActions.clear();
    AnalyzeSblImageChecksums(targetKey, isFlash, data, optBaseline, outBeforeRep);
    bool changed = false;

    if (outBeforeRep.hasCarConfig && !outBeforeRep.carConfigValid) {
        char buf[128];
        sprintf(buf, "P1 CarConfig $C101 checksum guncellendi: 0x%02X -> 0x%02X",
                outBeforeRep.ccStored, outBeforeRep.ccCalc);
        data[outBeforeRep.ccOff + 1] = outBeforeRep.ccCalc;
        outActions.push_back(buf);
        changed = true;
    }
    if (outBeforeRep.hasRomChecksum && !outBeforeRep.romValid) {
        char buf[128];
        sprintf(buf, "CEM HS Ana Flash $F7FE checksum guncellendi: 0x%04X -> 0x%04X%s",
                outBeforeRep.romStored, outBeforeRep.romCalc,
                outBeforeRep.romBaselineVerified ? " (BEFORE.bin dogrulamali)" : "");
        WriteBE16(data, 0x3F7FE, outBeforeRep.romCalc);
        outActions.push_back(buf);
        changed = true;
    }
    return changed;
}

static bool AnalyzeP1DimOdometerImage(const std::vector<uint8_t>& raw,
                                      std::string& outChipName,
                                      uint32_t& outKm,
                                      uint16_t& outMinRaw,
                                      uint16_t& outMaxRaw) {
    outChipName.clear();
    outKm = 0;
    outMinRaw = 0;
    outMaxRaw = 0;
    if (raw.size() != 2048 && raw.size() != 4096) return false;
    for (size_t i = 0; i < 0x0100; i++) {
        if (raw[i] != 0xFF) return false;
    }
    for (size_t i = 0x02CC; i < 0x02D0; i++) {
        if (raw[i] != 0xFF) return false;
    }

    uint16_t minRaw = 0xFFFF;
    uint16_t maxRaw = 0;
    uint32_t sum = 0;
    for (size_t i = 0; i < 51; i++) {
        size_t off = 0x0200 + i * 4;
        if (raw[off] != 0x00 || raw[off + 1] != 0x00) return false;
        uint16_t value = (uint16_t)(((uint16_t)raw[off + 2] << 8) | raw[off + 3]);
        if (value < minRaw) minRaw = value;
        if (value > maxRaw) maxRaw = value;
        sum += value;
    }
    if ((uint32_t)maxRaw - (uint32_t)minRaw > 1) return false;

    char hwBuf[16];
    sprintf(hwBuf, "%02X%02X%02X%02X%02X%02X",
            raw[0x07E0], raw[0x07E1], raw[0x07E2],
            raw[0x07E3], raw[0x07E4], raw[0x07E5]);
    SblHwProfile profile;
    if (!LookupSblHwProfile("dim", hwBuf, profile)) return false;

    outChipName = profile.chipName;
    outKm = 4U * (sum + 51U);
    outMinRaw = minRaw;
    outMaxRaw = maxRaw;
    return true;
}

static bool ValidateSblDryRunImage(const std::string& targetKey,
                                   const std::string& memKind,
                                   const std::vector<uint8_t>& data,
                                   const std::string& fileName,
                                   std::string& outJson) {
    SblEcuTargetSpec spec;
    if (!GetSblTargetSpec(targetKey, spec)) {
        outJson = "{\"success\":false,\"error\":\"Geçersiz hedef ECU: " + EscapeJson(targetKey) + "\"}";
        return false;
    }
    if (targetKey == "ecm_hs") {
        if (memKind != "flash" && memKind != "cal") {
            outJson = "{\"success\":false,\"readOnly\":true,\"errorCode\":\"READ_ONLY_ECU\",\"error\":\"ECM (EDC16C34) için OBD üzerinden 95640 EEPROM işlemi yapılmaz; bellek türü 'flash' (2.0 MB) veya 'cal' (256 KB) olmalıdır.\"}";
            return false;
        }
    } else if (memKind != "eeprom" && memKind != "flash") {
        outJson = "{\"success\":false,\"error\":\"Yazma önizlemesi için bellek türü 'eeprom' veya 'flash' olmalıdır.\"}";
        return false;
    }
    bool isFlash = (memKind == "flash" || memKind == "cal");

    std::string fnUpper = fileName;
    std::transform(fnUpper.begin(), fnUpper.end(), fnUpper.begin(), [](unsigned char c){ return (char)std::toupper(c); });

    if (!fileName.empty()) {
        if (targetKey != "ecm_hs" &&
            (fnUpper.find("ECM_") != std::string::npos || fnUpper.find("EDC16") != std::string::npos ||
             fnUpper.find("CAL256K") != std::string::npos ||
             (fnUpper.size() >= 4 && fnUpper.compare(fnUpper.size() - 4, 4, ".FLS") == 0))) {
            outJson = "{\"success\":false,\"error\":\"CROSS_ECU_GUARD: Dosya adı/uzantısı ECM (EDC16C34) içeriyor fakat hedef ECU olarak '" + EscapeJson(targetKey) + "' seçili.\"}";
            return false;
        }
        if (targetKey == "ecm_hs" &&
            (fnUpper.find("DIM_") != std::string::npos || fnUpper.find("_DIM") != std::string::npos || fnUpper.find("0X51") != std::string::npos ||
             fnUpper.find("CEM_") != std::string::npos || fnUpper.find("CEML") != std::string::npos ||
             fnUpper.find("0X50") != std::string::npos || fnUpper.find("0X40") != std::string::npos)) {
            outJson = "{\"success\":false,\"error\":\"CROSS_ECU_GUARD: Dosya adı DIM/CEM içeriyor fakat hedef ECU olarak ECM (0x7A/0x11) seçili.\"}";
            return false;
        }
        if (targetKey == "dim" && fnUpper.find("CEM") != std::string::npos) {
            outJson = "{\"success\":false,\"error\":\"CROSS_ECU_GUARD: Dosya adı CEM içeriyor fakat hedef ECU olarak DIM (0x51) seçili.\"}";
            return false;
        }
        if ((targetKey == "cem_hs" || targetKey == "cem_ls") &&
            (fnUpper.find("DIM_") != std::string::npos || fnUpper.find("_DIM") != std::string::npos || fnUpper.find("0X51") != std::string::npos)) {
            outJson = "{\"success\":false,\"error\":\"CROSS_ECU_GUARD: Dosya adı DIM içeriyor fakat hedef ECU olarak CEM/CEML seçili.\"}";
            return false;
        }
        if (targetKey == "cem_hs" && (fnUpper.find("CEML") != std::string::npos || fnUpper.find("LS_0X40") != std::string::npos)) {
            outJson = "{\"success\":false,\"error\":\"CROSS_ECU_GUARD: Dosya adı CEML (0x40) içeriyor fakat hedef ECU olarak CEM HS (0x50) seçili.\"}";
            return false;
        }
        if (targetKey == "cem_ls" && (fnUpper.find("HS_0X50") != std::string::npos || fnUpper.find("CEM_HS") != std::string::npos)) {
            outJson = "{\"success\":false,\"error\":\"CROSS_ECU_GUARD: Dosya adı CEM HS (0x50) içeriyor fakat hedef ECU olarak CEML (0x40) seçili.\"}";
            return false;
        }
    }

    if (targetKey != "ecm_hs" && memKind == "flash" && HasEdc16Cal256kSignature(data)) {
        outJson = "{\"success\":false,\"error\":\"CROSS_ECU_GUARD: Bu 256 KB imaj Volvo Bosch EDC16C34 kalibrasyon bloğudur (0xCAFEAFFE/1037); DIM/CEM/CEML hedefine yazılamaz!\"}";
        return false;
    }

    if (targetKey == "ecm_hs") {
        size_t expSz = (memKind == "cal") ? 262144U : 2097152U;
        if (data.size() != expSz) {
            outJson = "{\"success\":false,\"errorCode\":\"SIZE_MISMATCH\",\"error\":\"Dosya boyutu uyumsuz (" +
                      std::to_string(data.size()) + " B). ECM (EDC16C34) " + memKind + " için beklenen: " + std::to_string(expSz) + " B.\"}";
            return false;
        }
        if (HasP1CemCarConfigHeader(data) || HasP1CemHsRomChecksumCode(data)) {
            outJson = "{\"success\":false,\"error\":\"CROSS_ECU_GUARD: Bu dosya P1 CEM HS imajıdır; ECM hedefine ait değildir!\"}";
            return false;
        }
        Edc16ImageInfo ei = AnalyzeEdc16FlashImage(data);
        std::string sha256 = Sha256Hex(data.data(), data.size());
        std::string swLabel = !ei.appSw.empty() ? ei.appSw : (!ei.bootSw.empty() ? ei.bootSw : "Bilinmeyen SW");
        std::string cksSummary = (memKind == "cal")
            ? std::string("Cal CS=") + (ei.calCksValid ? "GEÇERLİ (0xCAFEAFFE)" : "HATALI")
            : (std::string("Code CS=") + (ei.codeCksValid ? "GEÇERLİ" : "HATALI") +
               ", Cal CS=" + (ei.calCksValid ? "GEÇERLİ" : "HATALI"));
        if (!ei.isValidEdc16) {
            outJson = "{\"success\":false,\"errorCode\":\"INVALID_EDC16_IMAGE\",\"error\":\"Geçerli Bosch EDC16C34 imza/yazılım bloğu (1037...) bulunamadı.\"}";
            return false;
        }
        bool cksOk = (memKind == "cal") ? ei.calCksValid : (ei.codeCksValid && ei.calCksValid);
        if (!cksOk) {
            std::ostringstream cs;
            cs << "{\"success\":false,\"errorCode\":\"CHECKSUM_MISMATCH\""
               << ",\"target\":\"ecm_hs\",\"memKind\":\"" << EscapeJson(memKind)
               << "\",\"edc16Valid\":true"
               << ",\"edc16CodeCksValid\":" << (ei.codeCksValid ? "true" : "false")
               << ",\"edc16CalCksValid\":" << (ei.calCksValid ? "true" : "false")
               << ",\"error\":\"CHECKSUM_MISMATCH: Bosch EDC16C34 32-bit toplam doğrulaması başarısız (" << EscapeJson(cksSummary) << ").\"}";
            outJson = cs.str();
            return false;
        }
        std::ostringstream es;
        es << "{\"success\":true,\"dryRun\":true,\"readOnly\":false"
           << ",\"allowFlashWrite\":true"
           << ",\"bootLockedBytes\":262144,\"bootLockedRange\":\"0x000000..0x03FFFF\""
           << ",\"target\":\"ecm_hs\",\"memKind\":\"" << EscapeJson(memKind)
           << "\",\"fileName\":\"" << EscapeJson(fileName)
           << "\",\"size\":" << data.size()
           << ",\"sha256\":\"" << sha256
           << "\",\"matchedChips\":\"MPC562_EDC16C34\""
           << ",\"edc16Valid\":true"
           << ",\"edc16CodeCksValid\":" << (ei.codeCksValid ? "true" : "false")
           << ",\"edc16CalCksValid\":" << (ei.calCksValid ? "true" : "false")
           << ",\"edc16BootSw\":\"" << EscapeJson(ei.bootSw)
           << "\",\"edc16AppSw\":\"" << EscapeJson(ei.appSw)
           << "\",\"edc16Sw\":\"" << EscapeJson(swLabel)
           << "\",\"hwNo\":\"" << EscapeJson(ei.hwNo)
           << "\",\"checksumOk\":true"
           << ",\"checksumSummary\":\"Bosch EDC16 (" << EscapeJson(cksSummary) << ")\""
           << ",\"message\":\"Bosch EDC16C34 imajı doğrulandı · SW: " << EscapeJson(swLabel)
           << " · Checksum (" << EscapeJson(cksSummary) << ") · BOOT+CBOOT (0x000000..0x03FFFF) kilitli korumada.\"}";
        outJson = es.str();
        return true;
    }

    std::vector<std::string> candidateChips;
    if (targetKey == "dim") {
        candidateChips = { "MC9S12HZ256", "MC9S12DG128B" };
    } else {
        candidateChips = { "MC9S12XDT256", "MC9S12XDT384" };
    }

    std::vector<std::string> matchedChips;
    bool writableChipMatched = false;
    bool blockedChipMatched = false;
    for (size_t i = 0; i < candidateChips.size(); i++) {
        SblChipProfile cp;
        if (!GetSblChipProfile(candidateChips[i], cp)) continue;
        size_t expSz = isFlash ? cp.flashTotalSize : cp.eepromTotalSize;
        if (data.size() == expSz) {
            matchedChips.push_back(cp.name);
            if (!isFlash || cp.allowFlashWrite) writableChipMatched = true;
            else blockedChipMatched = true;
        }
    }

    if (matchedChips.empty()) {
        std::string expDesc = (targetKey == "dim")
            ? (isFlash ? "262144 B (MC9S12HZ256)" : "2048 B")
            : (isFlash ? "262144 B (XDT256) veya 393216 B (XDT384)" : "4096 B");
        outJson = "{\"success\":false,\"error\":\"Dosya boyutu uyumsuz (" + std::to_string(data.size()) +
                  " bayt). " + EscapeJson(spec.displayName) + " " + memKind + " için beklenen: " + expDesc + ".\"}";
        return false;
    }
    if (isFlash && !writableChipMatched && blockedChipMatched) {
        outJson = "{\"success\":false,\"error\":\"MC9S12DG128B (131072 B) Flash yazma güvenlik gereği SBL üzerinden kilitlidir; yalnızca okuma ve EEPROM yazma desteklenir.\"}";
        return false;
    }

    if (isFlash) {
        bool hasCemCcHeader = HasP1CemCarConfigHeader(data);
        bool hasCemRomCode = HasP1CemHsRomChecksumCode(data);
        if (targetKey == "cem_hs" && !hasCemCcHeader) {
            outJson = "{\"success\":false,\"error\":\"CROSS_ECU_GUARD: Bu Flash dosyasında P1 CEM 0x50 CarConfig ($C100=0x8C) imzası bulunamadı; yanlış ECU (DIM/CEML) imajı olabilir!\"}";
            return false;
        }
        if ((targetKey == "dim" || targetKey == "cem_ls") && (hasCemCcHeader || hasCemRomCode)) {
            outJson = "{\"success\":false,\"error\":\"CROSS_ECU_GUARD: Bu dosya P1 CEM HS (0x50) Flash imajıdır ($C100/ROM imzası tespit edildi); DIM/CEML hedefine yazılamaz!\"}";
            return false;
        }
    }

    std::string fsecHex = "";
    if (isFlash) {
        uint8_t fsec = data[data.size() - 0xF1];
        char fbuf[8]; sprintf(fbuf, "0x%02X", fsec);
        fsecHex = fbuf;
        if (fsec != 0xFE) {
            outJson = "{\"success\":false,\"error\":\"GÜVENLİK KİLİDİ: Flash imajında FSEC (0xFF0F) = " + fsecHex +
                      " (!= 0xFE). MCU kilitlenme riskine karşı dosya reddedildi.\"}";
            return false;
        }
    }

    SblChecksumReport cksRep;
    AnalyzeSblImageChecksums(targetKey, isFlash, data, NULL, cksRep);
    std::string ccCksHex = "";
    std::string romCksHex = "";
    if (cksRep.hasCarConfig) {
        char b[8]; sprintf(b, "0x%02X", cksRep.ccStored);
        ccCksHex = b;
    }
    if (cksRep.hasRomChecksum) {
        char b[12]; sprintf(b, "0x%04X", cksRep.romStored);
        romCksHex = b;
    }
    if ((cksRep.hasCarConfig && !cksRep.carConfigValid) || (cksRep.hasRomChecksum && !cksRep.romValid)) {
        std::vector<std::string> probs;
        char ccs[8] = "--", ccc[8] = "--", rs[12] = "--", rc[12] = "--";
        if (cksRep.hasCarConfig) {
            sprintf(ccs, "0x%02X", cksRep.ccStored);
            sprintf(ccc, "0x%02X", cksRep.ccCalc);
            if (!cksRep.carConfigValid) probs.push_back("CarConfig $C101 (" + std::string(ccs) + " != " + std::string(ccc) + ")");
        }
        if (cksRep.hasRomChecksum) {
            sprintf(rs, "0x%04X", cksRep.romStored);
            sprintf(rc, "0x%04X", cksRep.romCalc);
            if (!cksRep.romValid) probs.push_back("Ana Flash $F7FE (" + std::string(rs) + " != " + std::string(rc) + ")");
        }
        std::string probText;
        for (size_t i = 0; i < probs.size(); i++) {
            if (i > 0) probText += " ve ";
            probText += probs[i];
        }
        std::ostringstream es;
        es << "{\"success\":false,\"errorCode\":\"CHECKSUM_MISMATCH\",\"canAutoFixChecksum\":true"
           << ",\"carConfigValid\":" << (cksRep.carConfigValid ? "true" : "false")
           << ",\"carConfigStoredHex\":\"" << ccs << "\",\"carConfigCalcHex\":\"" << ccc << "\""
           << ",\"romValid\":" << (cksRep.romValid ? "true" : "false")
           << ",\"romStoredHex\":\"" << rs << "\",\"romCalcHex\":\"" << rc << "\""
           << ",\"error\":\"CHECKSUM UYUMSUZLUĞU: " << EscapeJson(probText)
           << ". Lütfen 'CEM Checksum Düzelt' butonuna tıklayın (veya yazarken otomatik düzeltmeyi açık bırakın).\"}";
        outJson = es.str();
        return false;
    }

    std::string dimHwTag = "";
    bool dimOdometerOk = false;
    uint32_t dimOdometerKm = 0;
    uint16_t dimOdometerMinRaw = 0, dimOdometerMaxRaw = 0;
    if (targetKey == "dim" && !isFlash && data.size() >= 0x07E6) {
        char hbuf[16];
        sprintf(hbuf, "%02X%02X%02X%02X%02X%02X",
                data[0x07E0], data[0x07E1], data[0x07E2], data[0x07E3], data[0x07E4], data[0x07E5]);
        dimHwTag = hbuf;
        std::string dimChip;
        dimOdometerOk = AnalyzeP1DimOdometerImage(data, dimChip, dimOdometerKm, dimOdometerMinRaw, dimOdometerMaxRaw);
    }

    size_t nonFfBytes = 0;
    for (size_t i = 0; i < data.size(); i++) {
        if (data[i] != 0xFF) nonFfBytes++;
    }
    std::string sha256 = Sha256Hex(data.data(), data.size());
    std::string chipsJoined;
    for (size_t i = 0; i < matchedChips.size(); i++) {
        if (i > 0) chipsJoined += " / ";
        chipsJoined += matchedChips[i];
    }

    std::ostringstream ss;
    ss << "{\"success\":true,\"dryRun\":true,\"target\":\"" << EscapeJson(targetKey)
       << "\",\"memKind\":\"" << memKind
       << "\",\"fileName\":\"" << EscapeJson(fileName)
       << "\",\"size\":" << data.size()
       << ",\"nonFfBytes\":" << nonFfBytes
       << ",\"sha256\":\"" << sha256
       << "\",\"matchedChips\":\"" << EscapeJson(chipsJoined)
       << "\",\"fsecHex\":\"" << EscapeJson(fsecHex)
       << "\",\"carConfigCksHex\":\"" << EscapeJson(ccCksHex)
       << "\",\"romCksHex\":\"" << EscapeJson(romCksHex)
       << "\",\"dimHwTag\":\"" << EscapeJson(dimHwTag)
       << "\",\"dimOdometerValid\":" << (dimOdometerOk ? "true" : "false")
       << ",\"dimOdometerKm\":" << dimOdometerKm
       << ",\"dimOdometerMinRaw\":" << dimOdometerMinRaw
       << ",\"dimOdometerMaxRaw\":" << dimOdometerMaxRaw
       << ",\"dimOdometerRecords\":" << (dimOdometerOk ? 51 : 0)
       << ",\"pblProtectedBytes\":" << (isFlash ? 2048 : 0)
       << ",\"message\":\"Dosya ön doğrulaması başarılı (" << EscapeJson(chipsJoined) << ").\"}";
    outJson = ss.str();
    return true;
}

static std::string GetBackupsRootDir() {
    std::string p = GetExeDir() + "\\backups";
    DWORD attr = GetFileAttributesA(p.c_str());
    if (attr != INVALID_FILE_ATTRIBUTES && (attr & FILE_ATTRIBUTE_DIRECTORY)) return p;
    return p;
}

static void ScanBackupsDirRecursive(const std::string& baseDir,
                                    const std::string& relPrefix,
                                    int depth,
                                    std::vector<SblBackupFileEntry>& outList) {
    if (depth > 3 || outList.size() >= 250) return;
    WIN32_FIND_DATAA fd;
    HANDLE hFind = FindFirstFileA((baseDir + "\\*").c_str(), &fd);
    if (hFind == INVALID_HANDLE_VALUE) return;
    do {
        if (strcmp(fd.cFileName, ".") == 0 || strcmp(fd.cFileName, "..") == 0) continue;
        std::string childRel = relPrefix.empty() ? std::string(fd.cFileName) : (relPrefix + "/" + fd.cFileName);
        std::string childFull = baseDir + "\\" + fd.cFileName;
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) {
            ScanBackupsDirRecursive(childFull, childRel, depth + 1, outList);
        } else {
            std::string fnLower = fd.cFileName;
            std::transform(fnLower.begin(), fnLower.end(), fnLower.begin(), [](unsigned char c){ return (char)std::tolower(c); });
            if (fnLower.size() > 4 &&
                (fnLower.compare(fnLower.size() - 4, 4, ".bin") == 0 ||
                 fnLower.compare(fnLower.size() - 4, 4, ".fls") == 0)) {
                FILETIME localFt;
                SYSTEMTIME st;
                char modBuf[32] = "--";
                if (FileTimeToLocalFileTime(&fd.ftLastWriteTime, &localFt) && FileTimeToSystemTime(&localFt, &st)) {
                    sprintf(modBuf, "%04d-%02d-%02d %02d:%02d:%02d",
                            (int)st.wYear, (int)st.wMonth, (int)st.wDay,
                            (int)st.wHour, (int)st.wMinute, (int)st.wSecond);
                }
                uint64_t sortTime = (((uint64_t)fd.ftLastWriteTime.dwHighDateTime) << 32) | (uint64_t)fd.ftLastWriteTime.dwLowDateTime;
                size_t fsize = (size_t)fd.nFileSizeLow;
                outList.push_back({ childRel, fd.cFileName, fsize, modBuf, sortTime });
                if (outList.size() >= 250) break;
            }
        }
    } while (FindNextFileA(hFind, &fd));
    FindClose(hFind);
}

static bool ValidateBackupRelPath(const std::string& rawInput,
                                  std::string& outNormRel,
                                  std::string& outFullPath,
                                  std::string& outErr) {
    outNormRel.clear();
    outFullPath.clear();
    outErr.clear();

    std::string s = UnescapeJsonString(rawInput);
    if (s.empty()) {
        outErr = "Dosya yolu boş.";
        return false;
    }
    for (size_t i = 0; i < s.size(); i++) {
        unsigned char c = (unsigned char)s[i];
        if (c < 0x20 || c == ':' || c == '*' || c == '?' || c == '"' || c == '<' || c == '>' || c == '|') {
            outErr = "Geçersiz dosya yolu karakteri.";
            return false;
        }
        if (s[i] == '\\') s[i] = '/';
    }
    if (s[0] == '/' || s.back() == '/') {
        outErr = "Göreli yol '/' ile başlayamaz veya bitemez.";
        return false;
    }
    std::vector<std::string> parts;
    size_t start = 0;
    while (start <= s.size()) {
        size_t slash = s.find('/', start);
        std::string seg = (slash == std::string::npos) ? s.substr(start) : s.substr(start, slash - start);
        if (seg.empty() || seg == "." || seg == "..") {
            outErr = "Yol geçişi (path traversal) engellendi.";
            return false;
        }
        parts.push_back(seg);
        if (slash == std::string::npos) break;
        start = slash + 1;
    }
    std::string lastLower = parts.back();
    std::transform(lastLower.begin(), lastLower.end(), lastLower.begin(), [](unsigned char c){ return (char)std::tolower(c); });
    if (lastLower.size() <= 4 ||
        (lastLower.compare(lastLower.size() - 4, 4, ".bin") != 0 &&
         lastLower.compare(lastLower.size() - 4, 4, ".fls") != 0)) {
        outErr = "Yalnızca .bin veya .fls dosyaları okunabilir.";
        return false;
    }

    std::string winRel;
    for (size_t i = 0; i < parts.size(); i++) {
        if (i > 0) { outNormRel += "/"; winRel += "\\"; }
        outNormRel += parts[i];
        winRel += parts[i];
    }
    outFullPath = GetBackupsRootDir() + "\\" + winRel;
    DWORD attr = GetFileAttributesA(outFullPath.c_str());
    if (attr == INVALID_FILE_ATTRIBUTES || (attr & FILE_ATTRIBUTE_DIRECTORY)) {
        outErr = "Yedek dosyası bulunamadı: " + outNormRel;
        return false;
    }
    return true;
}

struct HexMemSegment {
    uint32_t addr;
    std::vector<uint8_t> data;
};

struct ResolvedExternalEcuImage {
    bool valid = false;
    bool isPartialP1CarConfig = false;
    std::string imageKind = "";    // "eeprom_2k", "eeprom_4k", "flash_128k", "flash_256k", "flash_384k", "sector0_1k", "carconfig_142b"
    std::string format = "";       // "RAW_BIN", "INTEL_HEX", "MOTOROLA_SREC"
    std::string addressing = "";   // "RAW", "LINEAR", "GLOBAL", "PAGED"
    std::string targetKey = "";    // "dim", "cem_hs", "cem_ls"
    std::string memKind = "";      // "eeprom", "flash"
    std::string chipName = "";
    std::vector<uint8_t> flatData;
    size_t sourcePayloadBytes = 0;
    size_t mappedBytes = 0;
    bool hasP1CarConfig = false;
    std::string error = "";
};

static std::string ToUpperAscii(const std::string& s) {
    std::string r = s;
    std::transform(r.begin(), r.end(), r.begin(), [](unsigned char c) { return (char)std::toupper(c); });
    return r;
}

static bool IsValidReferenceFilter(const std::string& value) {
    if (value.size() > 256 || value.find('\\') != std::string::npos ||
        value.find('\xFF') != std::string::npos || value.find('"') != std::string::npos) return false;
    for (unsigned char c : value) if (c < 0x20 || c == 0x7F) return false;
    return true;
}

static std::string TrimReferenceFilter(const std::string& value) {
    size_t first = 0;
    while (first < value.size() && std::isspace((unsigned char)value[first])) first++;
    size_t last = value.size();
    while (last > first && std::isspace((unsigned char)value[last - 1])) last--;
    return value.substr(first, last - first);
}

static std::string NormalizeDtcSearchCode(const std::string& value) {
    std::string trimmed = TrimReferenceFilter(value);
    std::string upper = ToUpperAscii(trimmed);
    std::string out;
    bool dtcPrefix = upper.compare(0, 3, "DTC") == 0;
    bool pendingSpace = false;
    for (char c : upper) {
        if (std::isspace((unsigned char)c)) {
            if (dtcPrefix) pendingSpace = true;
            continue;
        }
        if (dtcPrefix && pendingSpace && !out.empty() && out.back() != ' ') out += ' ';
        pendingSpace = false;
        out += c;
    }
    return out;
}

static bool IsPlaceholderDtcDescription(const std::string& text) {
    std::string upper = ToUpperAscii(text);
    return text.find("Arıza Teşhis Kodu") != std::string::npos ||
           upper.find("DIAGNOSTIC TROUBLE CODE") != std::string::npos;
}

struct ResolvedDtcReference {
    bool found = false;
    std::string code;
    std::string module;
    std::string descTr;
    std::string descEn;
    std::string ref;
    std::string source;
    std::vector<const VolvoServiceDtcVariant*> matches;
};

static ResolvedDtcReference ResolveDtcReference(const std::string& rawCode, const std::string& rawModule = "") {
    ResolvedDtcReference result;
    result.code = NormalizeDtcSearchCode(rawCode);
    result.module = ToUpperAscii(TrimReferenceFilter(rawModule));
    const VolvoServiceDtcGroup* selected = NULL;
    bool codeExistsInService = false;
    for (size_t i = 0; i < VOLVO_SERVICE_DTC_GROUP_COUNT; i++) {
        const VolvoServiceDtcGroup& group = VOLVO_SERVICE_DTC_GROUPS[i];
        if (result.code != group.code) continue;
        codeExistsInService = true;
        if (result.module.empty() || result.module == group.module) {
            selected = &group;
            break;
        }
    }
    if (selected) {
        result.found = true;
        result.code = selected->code;
        result.module = selected->module;
        result.source = "SERVICE_REFERENCE";
        for (size_t i = 0; i < selected->variantCount; i++) {
            const VolvoServiceDtcVariant& variant = VOLVO_SERVICE_DTC_VARIANTS[selected->firstVariant + i];
            result.matches.push_back(&variant);
        }
        if (!result.matches.empty()) {
            result.descTr = result.matches[0]->titleTr;
            result.descEn = result.matches[0]->titleEn;
            result.ref = result.matches[0]->vcc;
        }
        return result;
    }
    if (codeExistsInService) return result;

    for (size_t i = 0; i < VOLVO_FULL_DTC_COUNT; i++) {
        const VolvoDtcRecord& record = VOLVO_FULL_DTC_TABLE[i];
        if (result.code != record.code || (!result.module.empty() && result.module != record.module)) continue;
        bool placeholderTr = IsPlaceholderDtcDescription(record.descTr);
        bool placeholderEn = IsPlaceholderDtcDescription(record.descEn);
        if (placeholderTr && placeholderEn) continue;
        result.found = true;
        result.code = record.code;
        result.module = record.module;
        result.descTr = placeholderTr ? record.descEn : record.descTr;
        result.descEn = placeholderEn ? record.descTr : record.descEn;
        result.ref = record.ref;
        result.source = "LEGACY_CATALOG";
        return result;
    }
    return result;
}

static std::string BuildDtcReferenceJson(const ResolvedDtcReference& reference) {
    std::ostringstream ss;
    ss << "{\"success\":true,\"found\":" << (reference.found ? "true" : "false")
       << ",\"code\":\"" << EscapeJson(reference.code) << "\""
       << ",\"module\":\"" << EscapeJson(reference.module) << "\""
       << ",\"descTr\":\"" << EscapeJson(reference.found ? reference.descTr : "Belirtilen kod ve modül için doğrulanmış açıklama bulunamadı.") << "\""
       << ",\"descEn\":\"" << EscapeJson(reference.found ? reference.descEn : "No verified description was found for the specified code and module.") << "\""
       << ",\"ref\":\"" << EscapeJson(reference.ref) << "\""
       << ",\"source\":\"" << EscapeJson(reference.found ? reference.source : "NONE") << "\""
       << ",\"matchCount\":" << reference.matches.size() << ",\"matches\":[";
    for (size_t i = 0; i < reference.matches.size(); i++) {
        const VolvoServiceDtcVariant& variant = *reference.matches[i];
        if (i) ss << ",";
        ss << "{\"code\":\"" << EscapeJson(variant.code) << "\""
           << ",\"module\":\"" << EscapeJson(variant.module) << "\""
           << ",\"vcc\":\"" << EscapeJson(variant.vcc) << "\""
           << ",\"titleTr\":\"" << EscapeJson(variant.titleTr) << "\""
           << ",\"titleEn\":\"" << EscapeJson(variant.titleEn) << "\""
           << ",\"documentVccs\":\"" << EscapeJson(variant.documentVccs) << "\"}";
    }
    ss << "]}";
    return ss.str();
}

static std::string BuildDtcLookupResponse(const std::string& body) {
    std::string rawCode = GetJsonString(body, "code");
    std::string rawModule = GetJsonString(body, "module");
    if (!IsValidReferenceFilter(rawCode) || !IsValidReferenceFilter(rawModule) || rawCode.empty()) {
        return "{\"success\":false,\"found\":false,\"errorCode\":\"INVALID_FILTER\",\"error\":\"DTC kodu veya modül filtresi geçersiz.\"}";
    }
    return BuildDtcReferenceJson(ResolveDtcReference(rawCode, rawModule));
}

static std::vector<std::string> SplitReferenceTokens(const char* packed) {
    std::vector<std::string> tokens;
    std::string value = packed ? packed : "";
    size_t start = 0;
    while (start <= value.size()) {
        size_t end = value.find('|', start);
        std::string token = value.substr(start, end == std::string::npos ? std::string::npos : end - start);
        if (!token.empty()) tokens.push_back(token);
        if (end == std::string::npos) break;
        start = end + 1;
    }
    return tokens;
}

static bool HasReferenceToken(const char* packed, const std::string& wanted) {
    std::vector<std::string> tokens = SplitReferenceTokens(packed);
    return std::find(tokens.begin(), tokens.end(), wanted) != tokens.end();
}

static bool ContainsReferenceText(const char* text, const std::string& upperQuery) {
    return text && ToUpperAscii(text).find(upperQuery) != std::string::npos;
}

static void AppendServiceReferenceJson(std::ostringstream& ss, const VolvoServiceReference& service) {
    ss << "{\"vcc\":\"" << EscapeJson(service.vcc) << "\""
       << ",\"documentVcc\":\"" << EscapeJson(service.documentVcc) << "\""
       << ",\"titleTr\":\"" << EscapeJson(service.titleTr) << "\""
       << ",\"titleEn\":\"" << EscapeJson(service.titleEn) << "\""
       << ",\"detailTr\":\"" << EscapeJson(service.detailTr) << "\""
       << ",\"detailEn\":\"" << EscapeJson(service.detailEn) << "\""
       << ",\"detailLanguageTr\":\"" << EscapeJson(service.detailLanguageTr) << "\""
       << ",\"detailLanguageEn\":\"" << EscapeJson(service.detailLanguageEn) << "\""
       << ",\"kind\":\"" << EscapeJson(service.kind) << "\""
       << ",\"qualifier\":" << service.qualifier
       << ",\"modules\":[";
    std::vector<std::string> modules = SplitReferenceTokens(service.modules);
    for (size_t i = 0; i < modules.size(); i++) {
        if (i) ss << ",";
        ss << "\"" << EscapeJson(modules[i]) << "\"";
    }
    ss << "],\"profileSummary\":\"" << EscapeJson(service.profileSummary) << "\""
       << ",\"profileCount\":" << service.profileCount
       << ",\"unresolvedProfileCount\":" << service.unresolvedProfileCount
       << ",\"referenceOnly\":true}";
}

static std::string BuildServiceReferenceResponse(const std::string& body) {
    std::string rawQuery = GetJsonString(body, "query");
    std::string rawModule = GetJsonString(body, "module");
    std::string rawProfile = GetJsonString(body, "profile");
    if (!IsValidReferenceFilter(rawQuery) || !IsValidReferenceFilter(rawModule) || !IsValidReferenceFilter(rawProfile)) {
        return "{\"success\":false,\"errorCode\":\"INVALID_FILTER\",\"error\":\"Servis arama filtrelerinden biri geçersiz.\"}";
    }
    std::string query = ToUpperAscii(TrimReferenceFilter(rawQuery));
    std::string module = ToUpperAscii(TrimReferenceFilter(rawModule));
    std::string profile = TrimReferenceFilter(rawProfile);
    std::string profileUpper = ToUpperAscii(profile);
    std::string profileLower = profile;
    std::transform(profileLower.begin(), profileLower.end(), profileLower.begin(), [](unsigned char c) { return (char)std::tolower(c); });
    int qualifier = GetJsonInt(body, "qualifier", -1);
    int limit = GetJsonInt(body, "limit", 30);
    if (limit <= 0) limit = 30;
    if (limit > 100) limit = 100;

    std::vector<const VolvoServiceReference*> matches;
    std::set<std::string> moduleSet;
    std::set<int> qualifierSet;
    for (size_t i = 0; i < VOLVO_SERVICE_REFERENCE_COUNT; i++) {
        const VolvoServiceReference& service = VOLVO_SERVICE_REFERENCES[i];
        std::vector<std::string> serviceModules = SplitReferenceTokens(service.modules);
        moduleSet.insert(serviceModules.begin(), serviceModules.end());
        qualifierSet.insert(service.qualifier);
        if (!module.empty() && !HasReferenceToken(service.modules, module)) continue;
        if (qualifier >= 0 && service.qualifier != qualifier) continue;
        if (!query.empty() && !ContainsReferenceText(service.vcc, query) &&
            !ContainsReferenceText(service.documentVcc, query) &&
            !ContainsReferenceText(service.titleTr, query) && !ContainsReferenceText(service.titleEn, query) &&
            !ContainsReferenceText(service.detailTr, query) && !ContainsReferenceText(service.detailEn, query) &&
            !ContainsReferenceText(service.profileSummary, query)) continue;
        if (!profile.empty()) {
            bool profileMatch = false;
            bool isHexProfile = profileLower.size() == 16 &&
                profileLower.find_first_not_of("0123456789abcdef") == std::string::npos;
            if (isHexProfile) profileMatch = HasReferenceToken(service.profileIds, profileLower);
            if (!profileMatch) profileMatch = HasReferenceToken(service.modelIds, profile) ||
                ContainsReferenceText(service.profileSummary, profileUpper);
            if (!profileMatch) {
                for (size_t m = 0; m < VOLVO_SERVICE_MODEL_COUNT; m++) {
                    if (ContainsReferenceText(VOLVO_SERVICE_MODELS[m].description, profileUpper) &&
                        HasReferenceToken(service.modelIds, VOLVO_SERVICE_MODELS[m].id)) {
                        profileMatch = true;
                        break;
                    }
                }
            }
            if (!profileMatch) continue;
        }
        matches.push_back(&service);
    }

    std::ostringstream ss;
    size_t returned = (std::min)(matches.size(), (size_t)limit);
    ss << "{\"success\":true,\"source\":\"SERVICE_REFERENCE\",\"referenceOnly\":true"
       << ",\"total\":" << matches.size() << ",\"returned\":" << returned
       << ",\"services\":[";
    for (size_t i = 0; i < returned; i++) {
        if (i) ss << ",";
        AppendServiceReferenceJson(ss, *matches[i]);
    }
    ss << "],\"models\":[";
    for (size_t i = 0; i < VOLVO_SERVICE_MODEL_COUNT; i++) {
        if (i) ss << ",";
        ss << "{\"id\":\"" << EscapeJson(VOLVO_SERVICE_MODELS[i].id) << "\",\"description\":\"" << EscapeJson(VOLVO_SERVICE_MODELS[i].description) << "\"}";
    }
    ss << "],\"modules\":[";
    size_t moduleIndex = 0;
    for (const std::string& name : moduleSet) {
        if (moduleIndex++) ss << ",";
        ss << "\"" << EscapeJson(name) << "\"";
    }
    ss << "],\"qualifiers\":[";
    size_t qualifierIndex = 0;
    for (int q : qualifierSet) {
        if (qualifierIndex++) ss << ",";
        ss << q;
    }
    ss << "]}";
    return ss.str();
}

static bool IsServiceReferenceRoutine(const std::string& rawRoutine) {
    std::string routine = ToUpperAscii(TrimReferenceFilter(rawRoutine));
    if (routine.compare(0, 4, "REF:") == 0) routine = routine.substr(4);
    if (routine.compare(0, 4, "VCC-") != 0) return false;
    size_t dash = routine.find('-', 4);
    if (dash == std::string::npos || dash == 4 || dash + 1 >= routine.size()) return false;
    for (size_t i = 4; i < dash; i++) if (!std::isdigit((unsigned char)routine[i])) return false;
    for (size_t i = dash + 1; i < routine.size(); i++) if (!std::isdigit((unsigned char)routine[i])) return false;
    return true;
}

static std::string BuildServiceReferenceOnlyResponse(const std::string& rawRoutine) {
    std::string routine = ToUpperAscii(TrimReferenceFilter(rawRoutine));
    if (routine.compare(0, 4, "REF:") == 0) routine = routine.substr(4);
    return "{\"success\":false,\"errorCode\":\"REFERENCE_ONLY\",\"referenceOnly\":true,"
           "\"source\":\"SERVICE_REFERENCE\",\"vcc\":\"" + EscapeJson(routine) + "\","
           "\"error\":\"REFERENCE_ONLY: Servis/kalibrasyon kaydı yalnızca çevrimdışı referanstır; CAN komutu gönderilmedi.\"}";
}

static bool SelectReferenceText(const std::string& tr, const std::string& en,
                                const std::string& trLanguage, const std::string& enLanguage,
                                bool preferTr, std::string& text, std::string& language, bool& fallback) {
    const std::string& primary = preferTr ? tr : en;
    const std::string& secondary = preferTr ? en : tr;
    const std::string& primaryLanguage = preferTr ? trLanguage : enLanguage;
    const std::string& secondaryLanguage = preferTr ? enLanguage : trLanguage;
    if (!primary.empty()) {
        text = primary;
        language = primaryLanguage.empty() ? (preferTr ? "tr-TR" : "en-GB") : primaryLanguage;
        fallback = false;
        return true;
    }
    if (!secondary.empty()) {
        text = secondary;
        language = secondaryLanguage.empty() ? (preferTr ? "en-GB" : "tr-TR") : secondaryLanguage;
        fallback = true;
        return true;
    }
    text.clear(); language.clear(); fallback = false;
    return false;
}

static bool HasAsciiTextExt(const std::string& fileName, std::string& outKindHint) {
    outKindHint.clear();
    std::string u = ToUpperAscii(fileName);
    size_t dot = u.find_last_of('.');
    if (dot == std::string::npos) return false;
    std::string ext = u.substr(dot);
    if (ext == ".HEX" || ext == ".IHX") {
        outKindHint = "INTEL_HEX";
        return true;
    }
    if (ext == ".S19" || ext == ".S28" || ext == ".S37" || ext == ".MOT" || ext == ".SX" || ext == ".SREC") {
        outKindHint = "MOTOROLA_SREC";
        return true;
    }
    return false;
}

static std::string DetectExternalImageFormat(const std::vector<uint8_t>& raw, const std::string& fileName) {
    if (raw.empty()) return "RAW_BIN";
    size_t i = 0;
    if (raw.size() >= 3 && raw[0] == 0xEF && raw[1] == 0xBB && raw[2] == 0xBF) i = 3;

    size_t probeEnd = (raw.size() < 512) ? raw.size() : (size_t)512;
    bool hasNulOrCtrl = false;
    for (size_t k = i; k < probeEnd; k++) {
        uint8_t c = raw[k];
        if (c == 0) { hasNulOrCtrl = true; break; }
        if (c < 0x09 || (c > 0x0D && c < 0x20) || c > 0x7E) {
            hasNulOrCtrl = true;
            break;
        }
    }
    if (hasNulOrCtrl) return "RAW_BIN";

    while (i < raw.size() && (raw[i] == ' ' || raw[i] == '\t' || raw[i] == '\r' || raw[i] == '\n')) i++;
    if (i >= raw.size()) {
        std::string hint;
        return HasAsciiTextExt(fileName, hint) ? hint : "RAW_BIN";
    }

    if (raw[i] == ':') {
        size_t hexCount = 0;
        for (size_t k = i + 1; k < raw.size() && raw[k] != '\r' && raw[k] != '\n'; k++) {
            if (!std::isxdigit((unsigned char)raw[k])) { hexCount = 0; break; }
            hexCount++;
        }
        if (hexCount >= 8) return "INTEL_HEX";
    }
    if ((raw[i] == 'S' || raw[i] == 's') && i + 5 < raw.size() && raw[i + 1] >= '0' && raw[i + 1] <= '9') {
        bool okHex = true;
        for (size_t k = i + 2; k < i + 6; k++) {
            if (!std::isxdigit((unsigned char)raw[k])) { okHex = false; break; }
        }
        if (okHex) return "MOTOROLA_SREC";
    }

    std::string extHint;
    if (HasAsciiTextExt(fileName, extHint)) return extHint;
    return "RAW_BIN";
}

static bool AppendHexSegmentCoalesced(std::vector<HexMemSegment>& segs,
                                      uint32_t addr,
                                      const uint8_t* ptr,
                                      size_t len) {
    if (len == 0) return true;
    if (len - 1 > 0xFFFFFFFFUL - addr) return false;
    if (!segs.empty()) {
        HexMemSegment& back = segs.back();
        if (back.data.size() <= 0xFFFFFFFFUL - back.addr) {
            uint32_t backEnd = back.addr + (uint32_t)back.data.size();
            if (backEnd == addr && back.data.size() < 65536) {
                back.data.insert(back.data.end(), ptr, ptr + len);
                return true;
            }
        }
    }
    segs.push_back({ addr, std::vector<uint8_t>(ptr, ptr + len) });
    return true;
}

static bool ParseIntelHexSegments(const std::vector<uint8_t>& raw,
                                  std::vector<HexMemSegment>& outSegs,
                                  std::string& outErr) {
    outSegs.clear();
    outErr.clear();
    size_t startOff = (raw.size() >= 3 && raw[0] == 0xEF && raw[1] == 0xBB && raw[2] == 0xBF) ? 3 : 0;
    std::string text((const char*)raw.data() + startOff, raw.size() - startOff);
    std::istringstream iss(text);
    std::string line;
    uint32_t baseAddr = 0;
    bool sawEof = false;
    size_t lineNo = 0;

    while (std::getline(iss, line)) {
        lineNo++;
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t')) line.pop_back();
        size_t lead = 0;
        while (lead < line.size() && (line[lead] == ' ' || line[lead] == '\t')) lead++;
        if (lead > 0) line.erase(0, lead);
        if (line.empty()) continue;

        if (sawEof) {
            outErr = "Intel HEX EOF (:00000001FF) kaydından sonra beklenmeyen veri (satır " + std::to_string(lineNo) + ").";
            return false;
        }
        if (line[0] != ':' || line.size() < 11 || ((line.size() - 1) % 2) != 0) {
            outErr = "Intel HEX biçim hatası (satır " + std::to_string(lineNo) + ").";
            return false;
        }

        std::vector<uint8_t> rec;
        rec.reserve((line.size() - 1) / 2);
        uint32_t sum = 0;
        for (size_t i = 1; i < line.size(); i += 2) {
            if (!std::isxdigit((unsigned char)line[i]) || !std::isxdigit((unsigned char)line[i + 1])) {
                outErr = "Intel HEX geçersiz karakter (satır " + std::to_string(lineNo) + ").";
                return false;
            }
            char hx[3] = { line[i], line[i + 1], 0 };
            uint8_t b = (uint8_t)strtoul(hx, NULL, 16);
            rec.push_back(b);
            sum += b;
        }
        if ((sum & 0xFFU) != 0 || rec.size() < 5) {
            outErr = "Intel HEX satır checksum hatası (satır " + std::to_string(lineNo) + ").";
            return false;
        }
        uint8_t bc = rec[0];
        if (rec.size() != (size_t)bc + 5) {
            outErr = "Intel HEX bayt uzunluğu uyumsuz (satır " + std::to_string(lineNo) + ").";
            return false;
        }
        uint16_t addr16 = (uint16_t)(((uint16_t)rec[1] << 8) | rec[2]);
        uint8_t rtype = rec[3];
        if (rtype == 0x00) {
            if (baseAddr > 0xFFFFFFFFUL - (uint32_t)addr16) {
                outErr = "Intel HEX 32-bit adres taşması (satır " + std::to_string(lineNo) + ").";
                return false;
            }
            if (!AppendHexSegmentCoalesced(outSegs, baseAddr + (uint32_t)addr16, rec.data() + 4, bc)) {
                outErr = "Intel HEX segment adres taşması.";
                return false;
            }
        } else if (rtype == 0x01) {
            if (bc != 0) {
                outErr = "Intel HEX geçersiz EOF uzunluğu (satır " + std::to_string(lineNo) + ").";
                return false;
            }
            sawEof = true;
        } else if (rtype == 0x02) {
            if (bc != 2) {
                outErr = "Intel HEX 02 kayıt uzunluğu 2 olmalıdır (satır " + std::to_string(lineNo) + ").";
                return false;
            }
            baseAddr = ((((uint32_t)rec[4] << 8) | rec[5]) << 4);
        } else if (rtype == 0x04) {
            if (bc != 2) {
                outErr = "Intel HEX 04 kayıt uzunluğu 2 olmalıdır (satır " + std::to_string(lineNo) + ").";
                return false;
            }
            baseAddr = ((((uint32_t)rec[4] << 8) | rec[5]) << 16);
        } else if (rtype == 0x03 || rtype == 0x05) {
            if (bc != 4) {
                outErr = "Intel HEX başlangıç adresi kayıt uzunluğu 4 olmalıdır (satır " + std::to_string(lineNo) + ").";
                return false;
            }
        } else {
            outErr = "Desteklenmeyen Intel HEX kayıt türü (satır " + std::to_string(lineNo) + ").";
            return false;
        }
    }

    if (!sawEof || outSegs.empty()) {
        outErr = "Intel HEX dosyası eksik (EOF kaydı yok veya veri boş).";
        return false;
    }
    return true;
}

static bool ParseMotorolaSrecSegments(const std::vector<uint8_t>& raw,
                                      std::vector<HexMemSegment>& outSegs,
                                      std::string& outErr) {
    outSegs.clear();
    outErr.clear();
    size_t startOff = (raw.size() >= 3 && raw[0] == 0xEF && raw[1] == 0xBB && raw[2] == 0xBF) ? 3 : 0;
    std::string text((const char*)raw.data() + startOff, raw.size() - startOff);
    std::istringstream iss(text);
    std::string line;
    size_t lineNo = 0;

    while (std::getline(iss, line)) {
        lineNo++;
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t')) line.pop_back();
        size_t lead = 0;
        while (lead < line.size() && (line[lead] == ' ' || line[lead] == '\t')) lead++;
        if (lead > 0) line.erase(0, lead);
        if (line.empty()) continue;

        if (line.size() < 10 || (line[0] != 'S' && line[0] != 's') ||
            line[1] < '0' || line[1] > '9' || ((line.size() - 2) % 2) != 0) {
            outErr = "Motorola S-Record biçim hatası (satır " + std::to_string(lineNo) + ").";
            return false;
        }

        std::vector<uint8_t> bytes;
        bytes.reserve((line.size() - 2) / 2);
        uint32_t sum = 0;
        for (size_t i = 2; i < line.size(); i += 2) {
            if (!std::isxdigit((unsigned char)line[i]) || !std::isxdigit((unsigned char)line[i + 1])) {
                outErr = "Motorola S-Record geçersiz karakter (satır " + std::to_string(lineNo) + ").";
                return false;
            }
            char hx[3] = { line[i], line[i + 1], 0 };
            uint8_t b = (uint8_t)strtoul(hx, NULL, 16);
            bytes.push_back(b);
            sum += b;
        }
        if ((sum & 0xFFU) != 0xFFU || bytes.size() < 4) {
            outErr = "Motorola S-Record satır checksum hatası (satır " + std::to_string(lineNo) + ").";
            return false;
        }
        uint8_t countByte = bytes[0];
        if (bytes.size() != (size_t)countByte + 1) {
            outErr = "Motorola S-Record bayt sayısı uyumsuz (satır " + std::to_string(lineNo) + ").";
            return false;
        }

        char rt = line[1];
        if (rt == '0') {
            if (countByte < 3) {
                outErr = "Motorola S0 başlık kaydı geçersiz (satır " + std::to_string(lineNo) + ").";
                return false;
            }
        } else if (rt == '1' || rt == '2' || rt == '3') {
            size_t addrBytes = (rt == '1') ? 2 : (rt == '2' ? 3 : 4);
            if (countByte < addrBytes + 1) {
                outErr = "Motorola S-Record veri uzunluğu geçersiz (satır " + std::to_string(lineNo) + ").";
                return false;
            }
            uint32_t addr = 0;
            for (size_t a = 0; a < addrBytes; a++) {
                addr = (addr << 8) | bytes[1 + a];
            }
            size_t dataLen = (size_t)countByte - addrBytes - 1;
            if (!AppendHexSegmentCoalesced(outSegs, addr, bytes.data() + 1 + addrBytes, dataLen)) {
                outErr = "Motorola S-Record segment adres taşması.";
                return false;
            }
        } else if (rt == '5' || rt == '9') {
            if (countByte != 3) {
                outErr = "Motorola S5/S9 kayıt uzunluğu geçersiz (satır " + std::to_string(lineNo) + ").";
                return false;
            }
        } else if (rt == '6' || rt == '8') {
            if (countByte != 4) {
                outErr = "Motorola S6/S8 kayıt uzunluğu geçersiz (satır " + std::to_string(lineNo) + ").";
                return false;
            }
        } else if (rt == '7') {
            if (countByte != 5) {
                outErr = "Motorola S7 kayıt uzunluğu geçersiz (satır " + std::to_string(lineNo) + ").";
                return false;
            }
        } else {
            outErr = "Desteklenmeyen Motorola S-Record türü S" + std::string(1, rt) + " (satır " + std::to_string(lineNo) + ").";
            return false;
        }
    }

    if (outSegs.empty()) {
        outErr = "Motorola S-Record dosyasında veri kaydı (S1/S2/S3) bulunamadı.";
        return false;
    }
    return true;
}

template <typename MapFn>
static int TryMapSegmentsWithPass(size_t totalSize,
                                  const std::vector<HexMemSegment>& segs,
                                  MapFn mapAddr,
                                  std::vector<uint8_t>& outFlat,
                                  size_t& outMappedBytes,
                                  std::string& outErr) {
    // Returns 1 on success, 0 on out-of-range (try next addressing mode), -1 on fatal conflict
    outFlat.assign(totalSize, 0xFF);
    std::vector<uint8_t> seen(totalSize, 0);
    outMappedBytes = 0;

    for (size_t s = 0; s < segs.size(); s++) {
        const HexMemSegment& seg = segs[s];
        for (size_t i = 0; i < seg.data.size(); i++) {
            uint32_t addr = seg.addr + (uint32_t)i;
            size_t flatOff = 0;
            if (!mapAddr(addr, flatOff) || flatOff >= totalSize) {
                char abuf[16];
                sprintf(abuf, "0x%06X", (unsigned)addr);
                outErr = "Adres hedef çip aralığı dışında: " + std::string(abuf);
                return 0;
            }
            if (seen[flatOff]) {
                if (outFlat[flatOff] != seg.data[i]) {
                    char abuf[16];
                    sprintf(abuf, "0x%06X", (unsigned)addr);
                    outErr = "Aynı bellek adresine çakışan veri yazımı: " + std::string(abuf);
                    return -1;
                }
            } else {
                outFlat[flatOff] = seg.data[i];
                seen[flatOff] = 1;
                outMappedBytes++;
            }
        }
    }
    return 1;
}

static bool MapSegmentsToChipImage(const SblChipProfile& chip,
                                   bool isFlash,
                                   const std::vector<HexMemSegment>& segs,
                                   std::vector<uint8_t>& outFlat,
                                   std::string& outAddrMode,
                                   size_t& outMappedBytes,
                                   std::string& outErr) {
    outFlat.clear();
    outAddrMode.clear();
    outMappedBytes = 0;
    outErr.clear();
    if (segs.empty()) {
        outErr = "Segment listesi boş.";
        return false;
    }

    size_t totalSize = 0;
    std::vector<SblMemRegion> regions = GetChipRegions(chip, isFlash, totalSize);
    if (totalSize == 0 || regions.empty()) {
        outErr = "Geçersiz çip bellek profili.";
        return false;
    }

    struct PageSpan { uint8_t pageNum; uint32_t globalStart; uint16_t pageSize; size_t flatOff; };
    std::vector<PageSpan> flashPages;
    if (isFlash) {
        size_t foff = 0;
        for (size_t r = 0; r < regions.size(); r++) {
            const SblMemRegion& reg = regions[r];
            for (int p = 0; p < reg.pageCount; p++) {
                uint8_t pNum = (uint8_t)(reg.pageStart + p);
                uint32_t gStart = (reg.pageStart >= 0x80)
                    ? (0x400000U + (uint32_t)pNum * 0x4000U)
                    : ((uint32_t)pNum * 0x4000U);
                flashPages.push_back({ pNum, gStart, reg.pageSize, foff });
                foff += reg.pageSize;
            }
        }
    }

    std::string lastErr;
    // Pass 1: LINEAR (0 .. totalSize - 1)
    int rc = TryMapSegmentsWithPass(totalSize, segs,
        [totalSize](uint32_t addr, size_t& outOff) -> bool {
            if ((size_t)addr < totalSize) { outOff = (size_t)addr; return true; }
            return false;
        }, outFlat, outMappedBytes, lastErr);
    if (rc == 1) { outAddrMode = "LINEAR"; return true; }
    if (rc < 0) { outErr = lastErr; return false; }

    if (chip.name == "MPC562_EDC16C34") {
        outErr = lastErr.empty()
            ? "MPC562_EDC16C34 Flash doğrusal adres aralığı (0x000000..0x1FFFFF) ile eşleşmedi."
            : (chip.name + ": " + lastErr);
        return false;
    }

    // Pass 2: GLOBAL
    if (isFlash) {
        rc = TryMapSegmentsWithPass(totalSize, segs,
            [&flashPages](uint32_t addr, size_t& outOff) -> bool {
                for (size_t k = 0; k < flashPages.size(); k++) {
                    if (addr >= flashPages[k].globalStart &&
                        addr < flashPages[k].globalStart + flashPages[k].pageSize) {
                        outOff = flashPages[k].flatOff + (size_t)(addr - flashPages[k].globalStart);
                        return true;
                    }
                }
                return false;
            }, outFlat, outMappedBytes, lastErr);
        if (rc == 1) { outAddrMode = "GLOBAL"; return true; }
        if (rc < 0) { outErr = lastErr; return false; }
    } else {
        if (chip.name == "MC9S12XDT256" || chip.name == "MC9S12XDT384") {
            rc = TryMapSegmentsWithPass(totalSize, segs,
                [](uint32_t addr, size_t& outOff) -> bool {
                    if (addr >= 0x13F000U && addr <= 0x13FFFFU) {
                        outOff = (size_t)(addr - 0x13F000U);
                        return true;
                    }
                    return false;
                }, outFlat, outMappedBytes, lastErr);
            if (rc == 1) { outAddrMode = "GLOBAL"; return true; }
            if (rc < 0) { outErr = lastErr; return false; }

            rc = TryMapSegmentsWithPass(totalSize, segs,
                [totalSize](uint32_t addr, size_t& outOff) -> bool {
                    if (addr >= 0x0800U && addr < 0x0800U + totalSize) {
                        outOff = (size_t)(addr - 0x0800U);
                        return true;
                    }
                    return false;
                }, outFlat, outMappedBytes, lastErr);
            if (rc == 1) { outAddrMode = "GLOBAL"; return true; }
            if (rc < 0) { outErr = lastErr; return false; }
        } else {
            uint32_t eBase = regions[0].addrStart;
            rc = TryMapSegmentsWithPass(totalSize, segs,
                [eBase, totalSize](uint32_t addr, size_t& outOff) -> bool {
                    if (addr >= eBase && addr < eBase + totalSize) {
                        outOff = (size_t)(addr - eBase);
                        return true;
                    }
                    return false;
                }, outFlat, outMappedBytes, lastErr);
            if (rc == 1) { outAddrMode = "GLOBAL"; return true; }
            if (rc < 0) { outErr = lastErr; return false; }
        }
    }

    // Pass 3: PAGED (24-bit CodeWarrior/BDM (page << 16) | windowAddr)
    if (isFlash) {
        rc = TryMapSegmentsWithPass(totalSize, segs,
            [&flashPages, totalSize](uint32_t addr, size_t& outOff) -> bool {
                if ((addr >> 24) != 0) return false;
                uint8_t page = (uint8_t)((addr >> 16) & 0xFFU);
                uint16_t win = (uint16_t)(addr & 0xFFFFU);
                if (win >= 0x8000U && win <= 0xBFFFU) {
                    for (size_t k = 0; k < flashPages.size(); k++) {
                        if (flashPages[k].pageNum == page) {
                            outOff = flashPages[k].flatOff + (size_t)(win - 0x8000U);
                            return true;
                        }
                    }
                }
                if (page == 0 && totalSize >= 32768) {
                    if (win >= 0x4000U && win <= 0x7FFFU) {
                        outOff = (totalSize - 32768) + (size_t)(win - 0x4000U);
                        return true;
                    }
                    if (win >= 0xC000U && win <= 0xFFFFU) {
                        outOff = (totalSize - 16384) + (size_t)(win - 0xC000U);
                        return true;
                    }
                }
                return false;
            }, outFlat, outMappedBytes, lastErr);
        if (rc == 1) { outAddrMode = "PAGED"; return true; }
        if (rc < 0) { outErr = lastErr; return false; }
    } else if (chip.name == "MC9S12XDT256" || chip.name == "MC9S12XDT384") {
        rc = TryMapSegmentsWithPass(totalSize, segs,
            [](uint32_t addr, size_t& outOff) -> bool {
                if ((addr >> 24) != 0) return false;
                uint8_t page = (uint8_t)((addr >> 16) & 0xFFU);
                uint16_t win = (uint16_t)(addr & 0xFFFFU);
                if ((page == 0xFC || page == 0xFD || page == 0xFE) && win >= 0x0800U && win <= 0x0BFFU) {
                    outOff = (size_t)(page - 0xFCU) * 1024U + (size_t)(win - 0x0800U);
                    return true;
                }
                if (page == 0xFF && win >= 0x0C00U && win <= 0x0FFFU) {
                    outOff = 3072U + (size_t)(win - 0x0C00U);
                    return true;
                }
                if (page == 0xFF && win >= 0x0800U && win <= 0x0BFFU) {
                    outOff = 3072U + (size_t)(win - 0x0800U);
                    return true;
                }
                if (page == 0 && win >= 0x0C00U && win <= 0x0FFFU) {
                    outOff = 3072U + (size_t)(win - 0x0C00U);
                    return true;
                }
                return false;
            }, outFlat, outMappedBytes, lastErr);
        if (rc == 1) { outAddrMode = "PAGED"; return true; }
        if (rc < 0) { outErr = lastErr; return false; }
    }

    outErr = lastErr.empty()
        ? (chip.name + " " + (isFlash ? "Flash" : "EEPROM") + " bellek haritası ile eşleşmedi.")
        : (chip.name + " (" + (isFlash ? "Flash" : "EEPROM") + "): " + lastErr);
    return false;
}

static std::string InferTargetFrom256kOr384kFlash(const std::vector<uint8_t>& flashData,
                                                 const std::string& fileNameUpper,
                                                 const std::string& preferredTarget,
                                                 bool allowDim256) {
    bool isLsName = (fileNameUpper.find("CEML") != std::string::npos || fileNameUpper.find("LS_0X40") != std::string::npos || fileNameUpper.find("0X40") != std::string::npos);
    bool isDimName = allowDim256 && (fileNameUpper.find("DIM_") != std::string::npos || fileNameUpper.find("_DIM") != std::string::npos || fileNameUpper.find("0X51") != std::string::npos);
    bool isHsName = (fileNameUpper.find("CEM_HS") != std::string::npos || fileNameUpper.find("HS_0X50") != std::string::npos || fileNameUpper.find("0X50") != std::string::npos);

    if (HasP1CemCarConfigSignature(flashData) || HasP1CemCarConfigHeader(flashData) || HasP1CemHsRomChecksumCode(flashData)) {
        return "cem_hs";
    }
    if (isDimName) return "dim";
    if (isLsName) return "cem_ls";
    if (isHsName) return "cem_hs";
    if (preferredTarget == "dim" && allowDim256) return "dim";
    if (preferredTarget == "cem_ls") return "cem_ls";
    return allowDim256 ? "dim" : "cem_ls";
}

static std::string InferEepromCemTarget(const std::string& fileNameUpper, const std::string& preferredTarget) {
    if (fileNameUpper.find("CEML") != std::string::npos || fileNameUpper.find("LS_0X40") != std::string::npos || fileNameUpper.find("0X40") != std::string::npos) {
        return "cem_ls";
    }
    if (fileNameUpper.find("CEM_HS") != std::string::npos || fileNameUpper.find("HS_0X50") != std::string::npos || fileNameUpper.find("0X50") != std::string::npos) {
        return "cem_hs";
    }
    return (preferredTarget == "cem_ls") ? "cem_ls" : "cem_hs";
}

static bool LooksLikeP1DimUpaImage(const std::vector<uint8_t>& raw, std::string& outChipName) {
    if (raw.size() != 4096) return false;
    uint32_t km = 0;
    uint16_t minRaw = 0, maxRaw = 0;
    return AnalyzeP1DimOdometerImage(raw, outChipName, km, minRaw, maxRaw);
}

static bool ResolveExternalEcuImage(const std::vector<uint8_t>& raw,
                                    const std::string& fileName,
                                    const std::string& requestedTarget,
                                    const std::string& preferredTarget,
                                    const std::string& requestedMemKind,
                                    ResolvedExternalEcuImage& outRes) {
    outRes = ResolvedExternalEcuImage();
    if (raw.empty()) {
        outRes.error = "Dosya boş.";
        return false;
    }

    std::string fnUpper = ToUpperAscii(fileName);
    outRes.format = DetectExternalImageFormat(raw, fileName);

    std::string normTarget = requestedTarget.empty() ? "auto" : requestedTarget;
    std::string normPref = (preferredTarget == "dim" || preferredTarget == "cem_hs" || preferredTarget == "cem_ls" || preferredTarget == "ecm_hs") ? preferredTarget : "dim";
    std::string normMem = (requestedMemKind == "all" || requestedMemKind.empty()) ? "auto" : requestedMemKind;

    if (outRes.format == "RAW_BIN") {
        outRes.addressing = "RAW";
        outRes.sourcePayloadBytes = raw.size();
        outRes.mappedBytes = raw.size();

        if (raw.size() == 2097152) {
            if (normTarget != "auto" && normTarget != "ecm_hs") {
                outRes.error = "2097152 B (2.0 MB) Flash boyutu yalnızca ECM (Bosch EDC16C34) içindir; seçilen hedef '" + normTarget + "' desteklemez.";
                return false;
            }
            if (normMem != "auto" && normMem != "flash") {
                outRes.error = "2097152 B boyutu ECM Tam Flash (2.0 MB) içindir.";
                return false;
            }
            outRes.valid = true;
            outRes.imageKind = "flash_2048k";
            outRes.targetKey = "ecm_hs";
            outRes.memKind = "flash";
            outRes.chipName = "MPC562_EDC16C34";
            outRes.flatData = raw;
            return true;
        }

        if (raw.size() == 142 && raw[0] == 0x8C) {
            outRes.valid = true;
            outRes.isPartialP1CarConfig = true;
            outRes.imageKind = "carconfig_142b";
            outRes.targetKey = "cem_hs";
            outRes.memKind = "flash";
            outRes.chipName = "MC9S12XDT256";
            outRes.flatData = raw;
            outRes.hasP1CarConfig = true;
            return true;
        }
        if (raw.size() == 1024 && raw[0x0100] == 0x8C) {
            outRes.valid = true;
            outRes.isPartialP1CarConfig = true;
            outRes.imageKind = "sector0_1k";
            outRes.targetKey = "cem_hs";
            outRes.memKind = "flash";
            outRes.chipName = "MC9S12XDT256";
            outRes.flatData = raw;
            outRes.hasP1CarConfig = true;
            return true;
        }
        if (raw.size() == 2048) {
            if (normTarget != "auto" && normTarget != "dim") {
                outRes.error = "2048 B EEPROM boyutu yalnızca DIM (0x51) içindir; seçilen hedef (" + normTarget + ") 4096 B bekler.";
                return false;
            }
            if (normMem != "auto" && normMem != "eeprom") {
                outRes.error = "2048 B boyutu EEPROM içindir; Flash olarak seçilemez.";
                return false;
            }
            outRes.valid = true;
            outRes.imageKind = "eeprom_2k";
            outRes.targetKey = "dim";
            outRes.memKind = "eeprom";
            outRes.chipName = "MC9S12HZ256 / MC9S12DG128B";
            outRes.flatData = raw;
            return true;
        }
        std::string dimUpaChip;
        if (raw.size() == 4096 && LooksLikeP1DimUpaImage(raw, dimUpaChip)) {
            if (normTarget == "cem_hs" || normTarget == "cem_ls") {
                outRes.error = "CROSS_ECU_GUARD: Bu 4096 B dosya P1 DIM (0x51) UPA EEPROM dökümüdür (DIM etiketi 0x07E0 + 51 km sayacı doğrulandı); CEM/CEML hedefine yazılamaz.";
                return false;
            }
            if (normMem != "auto" && normMem != "eeprom") {
                outRes.error = "4096 B UPA DIM dökümü EEPROM içindir; Flash olarak seçilemez.";
                return false;
            }
            outRes.valid = true;
            outRes.imageKind = "eeprom_2k";
            outRes.targetKey = "dim";
            outRes.memKind = "eeprom";
            outRes.chipName = dimUpaChip;
            outRes.flatData.assign(raw.begin(), raw.begin() + 2048);
            outRes.mappedBytes = 2048;
            return true;
        }
        if (raw.size() == 4096) {
            if (normTarget == "dim") {
                outRes.error = "4096 B EEPROM boyutu CEM/CEML içindir; DIM (0x51) 2048 B bekler.";
                return false;
            }
            if (normMem != "auto" && normMem != "eeprom") {
                outRes.error = "4096 B boyutu EEPROM içindir; Flash olarak seçilemez.";
                return false;
            }
            outRes.valid = true;
            outRes.imageKind = "eeprom_4k";
            outRes.targetKey = (normTarget == "cem_hs" || normTarget == "cem_ls") ? normTarget : InferEepromCemTarget(fnUpper, normPref);
            outRes.memKind = "eeprom";
            outRes.chipName = "MC9S12XDT256 / MC9S12XDT384";
            outRes.flatData = raw;
            return true;
        }
        if (raw.size() == 131072) {
            if (normTarget != "auto" && normTarget != "dim") {
                outRes.error = "131072 B (128 KB) Flash boyutu yalnızca eski DIM (MC9S12DG128B) içindir.";
                return false;
            }
            if (normMem != "auto" && normMem != "flash") {
                outRes.error = "131072 B boyutu Flash içindir; EEPROM olarak seçilemez.";
                return false;
            }
            outRes.valid = true;
            outRes.imageKind = "flash_128k";
            outRes.targetKey = "dim";
            outRes.memKind = "flash";
            outRes.chipName = "MC9S12DG128B";
            outRes.flatData = raw;
            return true;
        }
        if (raw.size() == 262144) {
            bool isEcmCal = (normTarget == "ecm_hs") ||
                            (normTarget == "auto" &&
                             (HasEdc16Cal256kSignature(raw) ||
                              fnUpper.find("ECM") != std::string::npos ||
                              fnUpper.find("EDC16") != std::string::npos ||
                              fnUpper.find("CAL256K") != std::string::npos));
            if (isEcmCal) {
                if (normMem != "auto" && normMem != "cal" && normMem != "flash") {
                    outRes.error = "262144 B (256 KB) ECM Kalibrasyon boyutu EEPROM olamaz.";
                    return false;
                }
                outRes.valid = true;
                outRes.imageKind = "cal_256k";
                outRes.targetKey = "ecm_hs";
                outRes.memKind = "cal";
                outRes.chipName = "MPC562_EDC16C34";
                outRes.flatData = raw;
                return true;
            }
            if (normMem != "auto" && normMem != "flash") {
                outRes.error = "262144 B (256 KB) boyutu Flash içindir; EEPROM olarak seçilemez.";
                return false;
            }
            outRes.valid = true;
            outRes.imageKind = "flash_256k";
            outRes.targetKey = (normTarget == "dim" || normTarget == "cem_hs" || normTarget == "cem_ls")
                ? normTarget
                : InferTargetFrom256kOr384kFlash(raw, fnUpper, normPref, true);
            outRes.memKind = "flash";
            outRes.chipName = (outRes.targetKey == "dim") ? "MC9S12HZ256" : "MC9S12XDT256";
            outRes.hasP1CarConfig = HasP1CemCarConfigHeader(raw);
            outRes.flatData = raw;
            return true;
        }
        if (raw.size() == 393216) {
            if (normTarget == "dim") {
                outRes.error = "393216 B (384 KB) Flash boyutu CEM/CEML (MC9S12XDT384) içindir; DIM içindir değildir.";
                return false;
            }
            if (normMem != "auto" && normMem != "flash") {
                outRes.error = "393216 B (384 KB) boyutu Flash içindir; EEPROM olarak seçilemez.";
                return false;
            }
            outRes.valid = true;
            outRes.imageKind = "flash_384k";
            outRes.targetKey = (normTarget == "cem_hs" || normTarget == "cem_ls")
                ? normTarget
                : InferTargetFrom256kOr384kFlash(raw, fnUpper, normPref, false);
            outRes.memKind = "flash";
            outRes.chipName = "MC9S12XDT384";
            outRes.hasP1CarConfig = HasP1CemCarConfigHeader(raw);
            outRes.flatData = raw;
            return true;
        }

        outRes.error = "Desteklenmeyen ham dosya boyutu (" + std::to_string(raw.size()) +
                       " bayt). Geçerli boyutlar: 2048 B (DIM EEPROM), 4096 B (CEM EEPROM), 131072/262144/393216 B (DIM/CEM Flash), 2097152 B (ECM 2MB Flash)" +
                       ((normTarget == "auto") ? " veya 1024/142 B (Tab 5 P1 CarConfig)." : ".");
        return false;
    }

    // Parse Intel HEX or Motorola S-Record into memory segments
    std::vector<HexMemSegment> segs;
    std::string parseErr;
    bool parsedOk = (outRes.format == "INTEL_HEX")
        ? ParseIntelHexSegments(raw, segs, parseErr)
        : ParseMotorolaSrecSegments(raw, segs, parseErr);
    if (!parsedOk) {
        outRes.error = parseErr;
        return false;
    }

    uint32_t minAddr = 0xFFFFFFFFUL, maxAddr = 0;
    size_t payloadTotal = 0;
    bool hasXdt384MidPages = false;
    bool hasHz256LowPages = false;
    bool hasPagedHighE0 = false;
    bool hasPagedHigh30 = false;
    bool hasPagedEeFcFf = false;
    bool hasGlobal78_7F = false;
    bool hasGlobal0C_0F = false;
    bool hasGlobal13F = false;
    for (size_t i = 0; i < segs.size(); i++) {
        uint32_t sStart = segs[i].addr;
        uint32_t sEnd = segs[i].addr + (uint32_t)segs[i].data.size() - 1U;
        if (sStart < minAddr) minAddr = sStart;
        if (sEnd > maxAddr) maxAddr = sEnd;
        payloadTotal += segs[i].data.size();

        uint8_t hi16 = (uint8_t)((sStart >> 16) & 0xFFU);
        uint16_t lo16 = (uint16_t)(sStart & 0xFFFFU);
        if (sStart >= 0x13F000U && sEnd <= 0x13FFFFU) hasGlobal13F = true;
        if (sStart >= 0x780000U && sEnd <= 0x7FFFFFU) {
            hasGlobal78_7F = true;
            if ((sStart >= 0x7A0000U && sStart <= 0x7DFFFFU) || (sEnd >= 0x7A0000U && sEnd <= 0x7DFFFFU)) {
                hasXdt384MidPages = true;
            }
        }
        if (sStart >= 0x0C0000U && sEnd <= 0x0FFFFFU) {
            hasGlobal0C_0F = true;
            if (sStart < 0x0E0000U) hasHz256LowPages = true;
        }
        if ((sStart >> 24) == 0 && hi16 >= 0xE0U && hi16 <= 0xFFU && lo16 >= 0x4000U) {
            hasPagedHighE0 = true;
            if (hi16 >= 0xE8U && hi16 <= 0xF7U) hasXdt384MidPages = true;
        }
        if ((sStart >> 24) == 0 && hi16 >= 0xFCU && hi16 <= 0xFFU && lo16 >= 0x0800U && lo16 <= 0x0FFFU) {
            hasPagedEeFcFf = true;
        }
        if ((sStart >> 24) == 0 && hi16 >= 0x30U && hi16 <= 0x3FU && lo16 >= 0x4000U) {
            hasPagedHigh30 = true;
            if (hi16 < 0x38U) hasHz256LowPages = true;
        }
    }
    outRes.sourcePayloadBytes = payloadTotal;

    struct Cand { std::string target; std::string chip; bool isFlash; std::string imageKind; };
    std::vector<Cand> cands;

    bool allowEep = (normMem == "auto" || normMem == "eeprom");
    bool allowFls = (normMem == "auto" || normMem == "flash");
    bool prefer384 = hasXdt384MidPages || fnUpper.find("384") != std::string::npos || fnUpper.find("XDT384") != std::string::npos;
    bool preferDg128 = (!hasHz256LowPages) &&
        (fnUpper.find("DG128") != std::string::npos || fnUpper.find("30669187") != std::string::npos ||
         (maxAddr > 4096U && maxAddr < 131072U && !hasGlobal0C_0F && !hasPagedHigh30));
    bool hasEdc16Linear = (normTarget == "ecm_hs") ||
                          (maxAddr > 0x13FFFFU && maxAddr <= 0x1FFFFFU && !hasGlobal78_7F && !hasPagedHighE0 && !hasPagedHigh30);

    if (normTarget == "auto" && normMem == "auto") {
        if (hasEdc16Linear) {
            cands.push_back({ "ecm_hs", "MPC562_EDC16C34", true, "flash_2048k" });
        } else if (hasGlobal13F || hasPagedEeFcFf) {
            cands.push_back({ InferEepromCemTarget(fnUpper, normPref), "MC9S12XDT256", false, "eeprom_4k" });
        } else if (hasGlobal78_7F || hasPagedHighE0) {
            if (prefer384) cands.push_back({ normPref == "cem_ls" ? "cem_ls" : "cem_hs", "MC9S12XDT384", true, "flash_384k" });
            else cands.push_back({ normPref == "cem_ls" ? "cem_ls" : "cem_hs", "MC9S12XDT256", true, "flash_256k" });
        } else if (hasGlobal0C_0F || hasPagedHigh30) {
            if (preferDg128) cands.push_back({ "dim", "MC9S12DG128B", true, "flash_128k" });
            else cands.push_back({ "dim", "MC9S12HZ256", true, "flash_256k" });
        } else if (minAddr == 0x0400U && maxAddr <= 0x0BFFU && maxAddr >= 0x0800U) {
            cands.push_back({ "dim", "MC9S12DG128B", false, "eeprom_2k" });
        } else if (minAddr >= 0x0800U && maxAddr <= 0x0FFFU && fnUpper.find("CEM") == std::string::npos) {
            cands.push_back({ "dim", "MC9S12HZ256", false, "eeprom_2k" });
        } else if (minAddr == 0x0800U && maxAddr <= 0x17FFU) {
            cands.push_back({ InferEepromCemTarget(fnUpper, normPref), "MC9S12XDT256", false, "eeprom_4k" });
        } else if (maxAddr < 2048U) {
            cands.push_back({ "dim", "MC9S12HZ256", false, "eeprom_2k" });
        } else if (maxAddr < 4096U) {
            cands.push_back({ InferEepromCemTarget(fnUpper, normPref), "MC9S12XDT256", false, "eeprom_4k" });
        } else if (maxAddr < 131072U && !prefer384 && fnUpper.find("HZ256") == std::string::npos && fnUpper.find("CEM") == std::string::npos) {
            cands.push_back({ "dim", "MC9S12DG128B", true, "flash_128k" });
        } else if (maxAddr < 262144U && !prefer384) {
            cands.push_back({ normPref == "dim" ? "dim" : (normPref == "cem_ls" ? "cem_ls" : "cem_hs"),
                              (normPref == "dim" ? "MC9S12HZ256" : "MC9S12XDT256"), true, "flash_256k" });
        } else if (maxAddr < 393216U) {
            cands.push_back({ normPref == "cem_ls" ? "cem_ls" : "cem_hs", "MC9S12XDT384", true, "flash_384k" });
        }
    } else {
        if (normTarget == "auto" || normTarget == "dim") {
            if (allowEep) {
                cands.push_back({ "dim", "MC9S12HZ256", false, "eeprom_2k" });
                cands.push_back({ "dim", "MC9S12DG128B", false, "eeprom_2k" });
            }
            if (allowFls) {
                if (preferDg128) {
                    cands.push_back({ "dim", "MC9S12DG128B", true, "flash_128k" });
                    cands.push_back({ "dim", "MC9S12HZ256", true, "flash_256k" });
                } else {
                    cands.push_back({ "dim", "MC9S12HZ256", true, "flash_256k" });
                    cands.push_back({ "dim", "MC9S12DG128B", true, "flash_128k" });
                }
            }
        }
        if (normTarget == "auto" || normTarget == "cem_hs" || normTarget == "cem_ls") {
            std::string cTgt = (normTarget == "cem_hs" || normTarget == "cem_ls") ? normTarget : InferEepromCemTarget(fnUpper, normPref);
            if (allowEep) cands.push_back({ cTgt, "MC9S12XDT256", false, "eeprom_4k" });
            if (allowFls) {
                if (prefer384) {
                    cands.push_back({ cTgt, "MC9S12XDT384", true, "flash_384k" });
                    cands.push_back({ cTgt, "MC9S12XDT256", true, "flash_256k" });
                } else {
                    cands.push_back({ cTgt, "MC9S12XDT256", true, "flash_256k" });
                    cands.push_back({ cTgt, "MC9S12XDT384", true, "flash_384k" });
                }
            }
        }
        if ((normTarget == "auto" || normTarget == "ecm_hs") && allowFls) {
            cands.push_back({ "ecm_hs", "MPC562_EDC16C34", true, "flash_2048k" });
        }
    }

    std::string lastMapErr;
    for (size_t i = 0; i < cands.size(); i++) {
        SblChipProfile cp;
        if (!GetSblChipProfile(cands[i].chip, cp)) continue;
        std::vector<uint8_t> flat;
        std::string addrMode, mapErr;
        size_t mappedCnt = 0;
        if (MapSegmentsToChipImage(cp, cands[i].isFlash, segs, flat, addrMode, mappedCnt, mapErr)) {
            outRes.valid = true;
            outRes.imageKind = cands[i].imageKind;
            outRes.addressing = addrMode;
            outRes.memKind = cands[i].isFlash ? "flash" : "eeprom";
            outRes.chipName = cands[i].chip;
            outRes.flatData = flat;
            outRes.mappedBytes = mappedCnt;
            outRes.hasP1CarConfig = cands[i].isFlash && HasP1CemCarConfigHeader(flat);
            if (normTarget == "auto") {
                if (cands[i].isFlash && (flat.size() == 262144 || flat.size() == 393216)) {
                    outRes.targetKey = InferTargetFrom256kOr384kFlash(flat, fnUpper, normPref, flat.size() == 262144);
                    if (outRes.targetKey == "dim") outRes.chipName = "MC9S12HZ256";
                } else if (!cands[i].isFlash && flat.size() == 4096) {
                    outRes.targetKey = InferEepromCemTarget(fnUpper, normPref);
                } else {
                    outRes.targetKey = cands[i].target;
                }
            } else {
                outRes.targetKey = cands[i].target;
            }
            return true;
        }
        lastMapErr = mapErr;
    }

    outRes.error = lastMapErr.empty()
        ? "HEX/S-Record adres aralığı desteklenen DIM/CEM bellek profilleriyle eşleşmedi."
        : lastMapErr;
    return false;
}

static bool ReadBinaryFileExact(const std::string& fullPath,
                                size_t maxBytes,
                                std::vector<uint8_t>& outBytes,
                                std::string& outErr) {
    outBytes.clear();
    outErr.clear();
    std::ifstream ifs(fullPath, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) {
        outErr = "Dosya açılamadı: " + fullPath;
        return false;
    }
    std::streamoff sz = ifs.tellg();
    if (sz <= 0 || (size_t)sz > maxBytes) {
        outErr = "Dosya boyutu izin verilen sınırın (" + std::to_string(maxBytes) + " B) dışında.";
        return false;
    }
    ifs.seekg(0, std::ios::beg);
    outBytes.resize((size_t)sz);
    ifs.read((char*)outBytes.data(), sz);
    if (ifs.fail()) {
        outBytes.clear();
        outErr = "Dosya okuma hatası: " + fullPath;
        return false;
    }
    return true;
}

static bool SaveImportedBackupFile(const std::string& targetTag,
                                   const std::string& memTag,
                                   const std::string& origFileName,
                                   const std::vector<uint8_t>& data,
                                   std::string& outRelPath,
                                   std::string& outErr) {
    outRelPath.clear();
    outErr.clear();
    if (data.empty()) {
        outErr = "Boş dosya yedeklenemez.";
        return false;
    }

    std::string base = origFileName;
    size_t slash = base.find_last_of("\\/");
    if (slash != std::string::npos) base = base.substr(slash + 1);
    size_t dot = base.find_last_of('.');
    if (dot != std::string::npos && (base.size() - dot) <= 6) {
        base = base.substr(0, dot);
    }
    std::string cleanStem;
    for (size_t i = 0; i < base.size() && cleanStem.size() < 48; i++) {
        unsigned char c = (unsigned char)base[i];
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
            (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-') {
            cleanStem.push_back((char)c);
        } else {
            cleanStem.push_back('_');
        }
    }
    while (!cleanStem.empty() && (cleanStem[0] == '.' || cleanStem[0] == '_')) {
        cleanStem.erase(cleanStem.begin());
    }
    if (cleanStem.empty()) cleanStem = "external";

    std::string importDir = GetBackupsRootDir() + "\\imported";
    if (!EnsureDirectoryRecursive(importDir)) {
        outErr = "İçe aktarım klasörü oluşturulamadı: " + importDir;
        return false;
    }

    std::string prefix = "IMPORT_" + targetTag + "_" + memTag + "_" + MakeTimestampString() + "_" + cleanStem;
    std::string fileName = prefix + ".bin";
    std::string fullPath = importDir + "\\" + fileName;
    for (int idx = 1; idx <= 99; idx++) {
        DWORD attr = GetFileAttributesA(fullPath.c_str());
        if (attr == INVALID_FILE_ATTRIBUTES) break;
        fileName = prefix + "_" + std::to_string(idx) + ".bin";
        fullPath = importDir + "\\" + fileName;
    }

    std::ofstream ofs(fullPath, std::ios::binary);
    if (!ofs.is_open()) {
        outErr = "Dosya diske yazılamadı: " + fullPath;
        return false;
    }
    ofs.write((const char*)data.data(), (std::streamsize)data.size());
    ofs.close();
    if (ofs.fail()) {
        outErr = "Dosya yazma doğrulama hatası: " + fullPath;
        return false;
    }

    outRelPath = "imported/" + fileName;
    return true;
}

static void AppendP1CarConfigStateFields(std::ostringstream& ss,
                                         const std::vector<uint8_t>& rawCcBytes,
                                         const std::string& vehInfoHex,
                                         const std::map<std::string, int>& featuresMap,
                                         const std::string& platformStr,
                                         int cemPartNumber,
                                         const std::string& cemType,
                                         int shuffleOrder,
                                         int baudRate) {
    std::string ccdHex;
    ccdHex.reserve(rawCcBytes.size() * 2);
    for (size_t i = 0; i < rawCcBytes.size(); i++) {
        char b[4]; sprintf(b, "%02X", rawCcBytes[i]);
        ccdHex += b;
    }
    std::string checksumHex = "";
    std::string calcChecksumHex = "";
    bool checksumValid = false;
    if (rawCcBytes.size() == 142 && rawCcBytes[0] == 0x8C) {
        uint8_t calcCks = CalculateP1CarConfigChecksum(rawCcBytes.data());
        checksumValid = (calcCks == rawCcBytes[1]);
        char cb[8], ccb[8];
        sprintf(cb, "0x%02X", rawCcBytes[1]);
        sprintf(ccb, "0x%02X", calcCks);
        checksumHex = cb;
        calcChecksumHex = ccb;
    } else if (rawCcBytes.size() >= 2) {
        char cb[8]; sprintf(cb, "0x%02X", rawCcBytes[1]);
        checksumHex = cb;
    }

    ss << "\"byteCount\":" << rawCcBytes.size() << ",";
    ss << "\"checksumHex\":\"" << EscapeJson(checksumHex) << "\",";
    ss << "\"calcChecksumHex\":\"" << EscapeJson(calcChecksumHex) << "\",";
    ss << "\"checksumValid\":" << (checksumValid ? "true" : "false") << ",";
    ss << "\"vehicleInfoHex\":\"" << EscapeJson(vehInfoHex) << "\",";
    ss << "\"rawConfigHex\":\"" << (ccdHex.empty() ? "N/A (Offline)" : ccdHex) << "\",";
    ss << "\"p1SupportedUiFeatures\":[";
    {
        static const size_t nBind = sizeof(P1_UI_FEATURE_BINDINGS) / sizeof(P1_UI_FEATURE_BINDINGS[0]);
        for (size_t i = 0; i < nBind; i++) {
            if (i > 0) ss << ",";
            ss << "{\"feature\":\"" << P1_UI_FEATURE_BINDINGS[i].featureId
               << "\",\"byte\":" << P1_UI_FEATURE_BINDINGS[i].byteIdx << "}";
        }
    }
    ss << "],\"decodedCarConfig\":[";
    bool firstCc = true;
    for (size_t i = 0; i < rawCcBytes.size(); i++) {
        P1CarConfigByteMeta meta;
        bool known = GetP1CarConfigMeta(i, meta);
        if (rawCcBytes.size() > 142 && !known) continue;
        if (!firstCc) ss << ",";
        char hx[8], cpuBuf[12], flashBuf[16];
        sprintf(hx, "0x%02X", rawCcBytes[i]);
        sprintf(cpuBuf, "$C1%02X", (unsigned)i);
        sprintf(flashBuf, "0x03C1%02X", (unsigned)i);
        std::string descTr = (i < 142) ? DescribeP1CarConfigValueTr(i, rawCcBytes[i]) : "";
        std::string descEn = (i < 142) ? DescribeP1CarConfigValueEn(i, rawCcBytes[i]) : "";
        ss << "{\"byte\":" << i
           << ",\"cpuAddr\":\"" << cpuBuf << "\""
           << ",\"flashAddr\":\"" << flashBuf << "\""
           << ",\"name\":\"" << EscapeJson(meta.nameEn) << "\""
           << ",\"nameTr\":\"" << EscapeJson(meta.nameTr) << "\""
           << ",\"hex\":\"" << hx << "\""
           << ",\"val\":" << (int)rawCcBytes[i]
           << ",\"desc\":\"" << EscapeJson(descEn) << "\""
           << ",\"descTr\":\"" << EscapeJson(descTr) << "\""
           << ",\"cemRefs\":" << meta.cemDirectRefs
           << ",\"critical\":" << (meta.isCriticalHw ? "true" : "false")
           << ",\"editable\":" << ((i >= 2 && i < 142) ? "true" : "false")
           << ",\"known\":" << (known ? "true" : "false")
           << ",\"linkedFeature\":\"" << EscapeJson(meta.linkedFeatureId) << "\"}";
        firstCc = false;
    }
    ss << "],";
    ss << "\"platform\":\"" << EscapeJson(platformStr) << "\",";
    ss << "\"cemPartNumber\":" << cemPartNumber << ",";
    ss << "\"cemType\":\"" << EscapeJson(cemType) << "\",";
    ss << "\"shuffleOrder\":" << shuffleOrder << ",";
    ss << "\"baudRate\":" << baudRate << ",";
    ss << "\"features\":{";
    bool first = true;
    for (std::map<std::string, int>::const_iterator it = featuresMap.begin(); it != featuresMap.end(); ++it) {
        if (!first) ss << ",";
        ss << "\"" << it->first << "\":" << it->second;
        first = false;
    }
    ss << "}";
}

static bool ExtractP1CarConfigFromExternalImage(const std::vector<uint8_t>& img,
                                                std::string& outImageKind,
                                                size_t& outCcOffset,
                                                std::string& outErr) {
    outImageKind.clear();
    outCcOffset = 0;
    outErr.clear();

    if (img.size() == 262144) {
        outImageKind = "flash_256k";
        outCcOffset = 0x03C100;
    } else if (img.size() == 393216) {
        outImageKind = "flash_384k";
        outCcOffset = 0x05C100;
    } else if (img.size() == 1024) {
        outImageKind = "sector0_1k";
        outCcOffset = 0x0100;
    } else if (img.size() == 142) {
        outImageKind = "carconfig_142b";
        outCcOffset = 0;
    } else {
        outErr = "Geçersiz P1 CEM imaj boyutu (" + std::to_string(img.size()) +
                 " bayt). Beklenen: 262144 B / 393216 B (Flash), 1024 B (Sektör 0) veya 142 B (CarConfig).";
        return false;
    }

    if (outCcOffset + 142 > img.size() || img[outCcOffset] != 0x8C) {
        char hx[8]; sprintf(hx, "0x%02X", (outCcOffset < img.size()) ? img[outCcOffset] : 0xFF);
        outErr = "P1 CEM CarConfig imzası bulunamadı ($C100 = " + std::string(hx) + " != 0x8C). "
                 "Dosya DIM/CEML veya P1 dışı bir CEM imajı olabilir.";
        return false;
    }
    return true;
}

static bool NormalizeExternalP1CemInput(const std::vector<uint8_t>& raw,
                                        const std::string& fileName,
                                        std::vector<uint8_t>& outNormData,
                                        std::string& outFormat,
                                        std::string& outAddressing,
                                        std::string& outImageKind,
                                        size_t& outCcOffset,
                                        std::string& outErr) {
    outNormData.clear();
    outFormat.clear();
    outAddressing.clear();
    outImageKind.clear();
    outCcOffset = 0;
    outErr.clear();

    if (raw.empty()) {
        outErr = "Dosya boş.";
        return false;
    }

    outFormat = DetectExternalImageFormat(raw, fileName);
    if (outFormat == "RAW_BIN") {
        if (raw.size() > 1048576) {
            outErr = "Ham dosya boyutu 1 MB sınırını aşıyor.";
            return false;
        }
        outAddressing = "RAW";
        outNormData = raw;
        return ExtractP1CarConfigFromExternalImage(outNormData, outImageKind, outCcOffset, outErr);
    }

    if (raw.size() > 2621440) {
        outErr = "HEX/S-Record dosya boyutu 2.5 MB sınırını aşıyor.";
        return false;
    }

    std::vector<HexMemSegment> segs;
    bool ok = (outFormat == "INTEL_HEX")
        ? ParseIntelHexSegments(raw, segs, outErr)
        : ParseMotorolaSrecSegments(raw, segs, outErr);
    if (!ok) return false;

    uint32_t maxAddr = 0;
    bool has384Hint = (ToUpperAscii(fileName).find("384") != std::string::npos);
    for (size_t i = 0; i < segs.size(); i++) {
        uint32_t endA = segs[i].addr + (uint32_t)segs[i].data.size() - 1U;
        if (endA > maxAddr) maxAddr = endA;
        if ((segs[i].addr >= 0x7A0000U && segs[i].addr <= 0x7DFFFFU) ||
            (endA >= 0x7A0000U && endA <= 0x7DFFFFU)) {
            has384Hint = true;
        }
        uint8_t hi = (uint8_t)((segs[i].addr >> 16) & 0xFFU);
        if (hi >= 0xE8U && hi <= 0xF7U && (segs[i].addr & 0xFFFFU) >= 0x4000U) has384Hint = true;
    }

    if (maxAddr < 142 && segs[0].data[0] == 0x8C) {
        outNormData.assign(142, 0xFF);
        size_t mapped = 0;
        if (TryMapSegmentsWithPass(142, segs,
            [](uint32_t a, size_t& o) -> bool { if (a < 142) { o = (size_t)a; return true; } return false; },
            outNormData, mapped, outErr) == 1) {
            outAddressing = "LINEAR";
            return ExtractP1CarConfigFromExternalImage(outNormData, outImageKind, outCcOffset, outErr);
        }
        return false;
    }
    if (maxAddr < 1024) {
        std::vector<uint8_t> sec;
        size_t mapped = 0;
        if (TryMapSegmentsWithPass(1024, segs,
            [](uint32_t a, size_t& o) -> bool { if (a < 1024) { o = (size_t)a; return true; } return false; },
            sec, mapped, outErr) == 1 && sec.size() == 1024 && sec[0x0100] == 0x8C) {
            outNormData = sec;
            outAddressing = "LINEAR";
            return ExtractP1CarConfigFromExternalImage(outNormData, outImageKind, outCcOffset, outErr);
        }
    }

    const char* chipOrder[2] = { has384Hint ? "MC9S12XDT384" : "MC9S12XDT256",
                                 has384Hint ? "MC9S12XDT256" : "MC9S12XDT384" };
    for (int i = 0; i < 2; i++) {
        SblChipProfile cp;
        if (!GetSblChipProfile(chipOrder[i], cp)) continue;
        std::vector<uint8_t> flat;
        std::string addrMode, mErr;
        size_t mapped = 0;
        if (MapSegmentsToChipImage(cp, true, segs, flat, addrMode, mapped, mErr)) {
            std::string ik, exErr;
            size_t ccOff = 0;
            if (ExtractP1CarConfigFromExternalImage(flat, ik, ccOff, exErr)) {
                outNormData = flat;
                outAddressing = addrMode;
                outImageKind = ik;
                outCcOffset = ccOff;
                return true;
            }
            outErr = exErr;
        } else if (outErr.empty()) {
            outErr = mErr;
        }
    }
    if (outErr.empty()) outErr = "P1 CEM Flash imajı dönüştürülemedi.";
    return false;
}

static bool PatchExternalP1CemImage(const std::vector<uint8_t>& origNormImg,
                                    const std::string& origFileName,
                                    const std::vector<std::pair<size_t, uint8_t>>& updates,
                                    bool allowCriticalHw,
                                    bool dryRun,
                                    bool saveToBackups,
                                    std::string& outJsonResp) {
    std::string imageKind, exErr;
    size_t ccOff = 0;
    if (!ExtractP1CarConfigFromExternalImage(origNormImg, imageKind, ccOff, exErr)) {
        outJsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(exErr) + "\"}";
        return false;
    }

    bool isFullFlash = (imageKind == "flash_256k" || imageKind == "flash_384k");
    if (isFullFlash) {
        uint8_t fsec = origNormImg[origNormImg.size() - 0xF1];
        if (fsec != 0xFE) {
            char hx[8]; sprintf(hx, "0x%02X", fsec);
            outJsonResp = "{\"success\":false,\"error\":\"GÜVENLİK KİLİDİ: Dış CEM Flash dosyasında FSEC (0xFF0F) = " +
                          std::string(hx) + " (!= 0xFE). Yama engellendi.\"}";
            return false;
        }
    }

    std::string policyErr;
    if (!ValidateP1ByteUpdatesPolicy(updates, allowCriticalHw, policyErr)) {
        outJsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(policyErr) + "\"}";
        return false;
    }

    std::vector<uint8_t> patched = origNormImg;
    uint8_t oldChecksum = origNormImg[ccOff + 1];
    std::vector<std::string> diffsJson;
    for (size_t i = 0; i < updates.size(); i++) {
        size_t idx = updates[i].first;
        uint8_t nv = updates[i].second;
        uint8_t ov = patched[ccOff + idx];
        if (ov != nv) {
            patched[ccOff + idx] = nv;
            P1CarConfigByteMeta meta;
            GetP1CarConfigMeta(idx, meta);
            char oHex[8], nHex[8], cAddr[12];
            sprintf(oHex, "0x%02X", ov);
            sprintf(nHex, "0x%02X", nv);
            sprintf(cAddr, "$C1%02X", (unsigned)idx);
            std::ostringstream ds;
            ds << "{\"byte\":" << idx << ",\"cpuAddr\":\"" << cAddr << "\""
               << ",\"name\":\"" << EscapeJson(meta.nameEn) << "\""
               << ",\"nameTr\":\"" << EscapeJson(meta.nameTr) << "\""
               << ",\"oldHex\":\"" << oHex << "\",\"newHex\":\"" << nHex << "\""
               << ",\"oldVal\":" << (int)ov << ",\"newVal\":" << (int)nv
               << ",\"oldDesc\":\"" << EscapeJson(DescribeP1CarConfigValueTr(idx, ov)) << "\""
               << ",\"newDesc\":\"" << EscapeJson(DescribeP1CarConfigValueTr(idx, nv)) << "\""
               << ",\"oldDescEn\":\"" << EscapeJson(DescribeP1CarConfigValueEn(idx, ov)) << "\""
               << ",\"newDescEn\":\"" << EscapeJson(DescribeP1CarConfigValueEn(idx, nv)) << "\"}";
            diffsJson.push_back(ds.str());
        }
    }

    uint8_t newChecksum = CalculateP1CarConfigChecksum(&patched[ccOff]);
    patched[ccOff + 1] = newChecksum;

    bool isoOk = true;
    for (size_t i = 0; i < origNormImg.size(); i++) {
        if (i >= ccOff + 1 && i < ccOff + 142) continue;
        if (origNormImg[i] != patched[i]) {
            isoOk = false;
            break;
        }
    }
    if (!isoOk) {
        outJsonResp = "{\"success\":false,\"error\":\"İÇ HATA: CarConfig dışı bellek bölgesinde değişiklik tespit edildi; yama iptal edildi.\"}";
        return false;
    }
    if (isFullFlash && patched[patched.size() - 0xF1] != 0xFE) {
        outJsonResp = "{\"success\":false,\"error\":\"GÜVENLİK KİLİDİ: Yama sonrası FSEC != 0xFE tespit edildi.\"}";
        return false;
    }

    std::string stem = origFileName;
    size_t sl = stem.find_last_of("\\/");
    if (sl != std::string::npos) stem = stem.substr(sl + 1);
    size_t dt = stem.find_last_of('.');
    if (dt != std::string::npos && (stem.size() - dt) <= 6) stem = stem.substr(0, dt);
    if (stem.empty()) stem = "CEM_P1";
    std::string patchedFileName = stem + "_CarConfig_Patched.bin";

    std::string savedRelPath = "";
    if (!dryRun && saveToBackups) {
        std::string memTag = isFullFlash ? "FLASH" : ((imageKind == "sector0_1k") ? "SECTOR0" : "CARCONFIG");
        std::string saveErr;
        if (!SaveImportedBackupFile("CEM_P1", memTag, patchedFileName, patched, savedRelPath, saveErr)) {
            outJsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(saveErr) + "\"}";
            return false;
        }
    }

    char oCks[8], nCks[8];
    sprintf(oCks, "0x%02X", oldChecksum);
    sprintf(nCks, "0x%02X", newChecksum);
    std::string sha256 = Sha256Hex(patched.data(), patched.size());

    std::ostringstream ss;
    ss << "{\"success\":true,\"dryRun\":" << (dryRun ? "true" : "false")
       << ",\"imageKind\":\"" << EscapeJson(imageKind)
       << "\",\"size\":" << patched.size()
       << ",\"ccOffset\":" << ccOff
       << ",\"changedCount\":" << diffsJson.size()
       << ",\"oldChecksumHex\":\"" << oCks
       << "\",\"newChecksumHex\":\"" << nCks
       << "\",\"isolationOk\":true"
       << ",\"sha256\":\"" << sha256
       << "\",\"patchedFileName\":\"" << EscapeJson(patchedFileName)
       << "\",\"savedRelPath\":\"" << EscapeJson(savedRelPath)
       << "\",\"diffs\":[";
    for (size_t i = 0; i < diffsJson.size(); i++) {
        if (i > 0) ss << ",";
        ss << diffsJson[i];
    }
    ss << "]";
    if (!dryRun) {
        ss << ",\"patchedDataBase64\":\"" << Base64Encode(patched.data(), patched.size()) << "\"";
        std::vector<uint8_t> ccNew(patched.begin() + (ptrdiff_t)ccOff, patched.begin() + (ptrdiff_t)(ccOff + 142));
        std::string vehInfoHex;
        if (ccOff >= 0x0100) {
            for (size_t k = ccOff - 0x0100; k < ccOff - 0x0100 + 247 && k < ccOff; k++) {
                char b[4]; sprintf(b, "%02X", patched[k]);
                vehInfoHex += b;
            }
        }
        std::map<std::string, int> featMap;
        {
            std::lock_guard<std::mutex> lock(g_carMutex);
            featMap = g_car.cemFeatures;
        }
        SyncUiFeaturesFromP1CarConfig(ccNew, featMap);
        ss << ",";
        AppendP1CarConfigStateFields(ss, ccNew, vehInfoHex, featMap, "P1", 31254749,
                                     "Volvo P1 CEM (External File)", 0, 500000);
    }
    ss << ",\"message\":\"" << (dryRun
        ? "Dış CEM imajı Dry-Run doğrulaması tamamlandı (dosyaya dokunulmadı)."
        : "Dış CEM imajı CarConfig + $C101 checksum güncellenerek doğrulandı.") << "\"}";
    outJsonResp = ss.str();
    return true;
}

struct MultiBusSblCleanupGuard {
    unsigned long targetChan;
    unsigned long targetProto;
    uint8_t targetEcuId;
    unsigned long tempFilterHsId;
    unsigned long tempFilterMsId;
    bool progModeEntered;
    bool sblStarted;
    bool cleaned;

    MultiBusSblCleanupGuard(unsigned long chan, unsigned long proto, uint8_t ecuId)
        : targetChan(chan), targetProto(proto), targetEcuId(ecuId),
          tempFilterHsId(0), tempFilterMsId(0), progModeEntered(false), sblStarted(false), cleaned(false) {}

    void Begin() {
        if (g_vci.PassThruStopPeriodicMsg) {
            if (g_vci.channelHsCan && g_vci.periodicHsKeepId) {
                g_vci.PassThruStopPeriodicMsg(g_vci.channelHsCan, g_vci.periodicHsKeepId);
                g_vci.periodicHsKeepId = 0;
            }
            if (g_vci.hasMsCan && g_vci.channelMsCan && g_vci.periodicMsKeepId) {
                g_vci.PassThruStopPeriodicMsg(g_vci.channelMsCan, g_vci.periodicMsKeepId);
                g_vci.periodicMsKeepId = 0;
            }
            g_vci.keepAliveActive = false;
        }
        if (g_vci.PassThruStartMsgFilter) {
            if (g_vci.channelHsCan) {
                PASSTHRU_MSG maskAll = {0}, patAll = {0};
                maskAll.ProtocolID = g_vci.hsProtocol;
                maskAll.TxFlags = CAN_29BIT_ID;
                maskAll.DataSize = 4;
                patAll.ProtocolID = g_vci.hsProtocol;
                patAll.TxFlags = CAN_29BIT_ID;
                patAll.DataSize = 4;
                g_vci.PassThruStartMsgFilter(g_vci.channelHsCan, PASS_FILTER, &maskAll, &patAll, NULL, &tempFilterHsId);
            }
            if (g_vci.hasMsCan && g_vci.channelMsCan) {
                PASSTHRU_MSG maskAll = {0}, patAll = {0};
                maskAll.ProtocolID = g_vci.msProtocol;
                maskAll.TxFlags = CAN_29BIT_ID;
                maskAll.DataSize = 4;
                patAll.ProtocolID = g_vci.msProtocol;
                patAll.TxFlags = CAN_29BIT_ID;
                patAll.DataSize = 4;
                g_vci.PassThruStartMsgFilter(g_vci.channelMsCan, PASS_FILTER, &maskAll, &patAll, NULL, &tempFilterMsId);
            }
        }
    }

    void Cleanup() {
        if (cleaned) return;
        cleaned = true;
        if (g_vci.isConnected && !g_vci.isSimulator && g_vci.PassThruWriteMsgs && g_vci.channelHsCan) {
            if (progModeEntered) {
                if (sblStarted && targetChan) {
                    const uint8_t exitSbl[8] = { targetEcuId, 0xC8, 0, 0, 0, 0, 0, 0 };
                    PASSTHRU_MSG m;
                    PackCanFrame(m, 0x000FFFFE, exitSbl, 8, targetProto);
                    unsigned long n = 1;
                    g_vci.PassThruWriteMsgs(targetChan, &m, &n, 100);
                    std::this_thread::sleep_for(std::chrono::milliseconds(300));
                }
                const uint8_t rst[8] = { 0xFF, 0xC8, 0, 0, 0, 0, 0, 0 };
                for (int k = 0; k < 25; k++) {
                    PASSTHRU_MSG mh;
                    PackCanFrame(mh, 0x000FFFFE, rst, 8, g_vci.hsProtocol);
                    unsigned long nh = 1;
                    g_vci.PassThruWriteMsgs(g_vci.channelHsCan, &mh, &nh, 100);
                    if (g_vci.hasMsCan && g_vci.channelMsCan) {
                        PASSTHRU_MSG mm;
                        PackCanFrame(mm, 0x000FFFFE, rst, 8, g_vci.msProtocol);
                        unsigned long nm = 1;
                        g_vci.PassThruWriteMsgs(g_vci.channelMsCan, &mm, &nm, 100);
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
            }
            if (tempFilterHsId != 0 && g_vci.PassThruStopMsgFilter && g_vci.channelHsCan) {
                g_vci.PassThruStopMsgFilter(g_vci.channelHsCan, tempFilterHsId);
                tempFilterHsId = 0;
            }
            if (tempFilterMsId != 0 && g_vci.PassThruStopMsgFilter && g_vci.channelMsCan) {
                g_vci.PassThruStopMsgFilter(g_vci.channelMsCan, tempFilterMsId);
                tempFilterMsId = 0;
            }
            if (progModeEntered) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1500));
            }
            DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
            if (g_vci.hasMsCan && g_vci.channelMsCan) {
                DrainRxBufferOnChannel_Locked(g_vci.channelMsCan);
            }
            StartD2KeepDiagSession_Locked();
        }
    }

    ~MultiBusSblCleanupGuard() {
        Cleanup();
    }
};

struct SblOpenSessionInfo {
    std::string hwNo;
    SblHwProfile hwProfile;
    SblChipProfile chip;
    uint16_t partId = 0;
    uint8_t memsiz0 = 0;
    uint8_t memsiz1 = 0;
    uint8_t fclkdiv = 0;
    uint8_t eclkdiv = 0;
    uint8_t fprot = 0;
    uint8_t eprot = 0;
    std::string sblSha256;
};

static bool SblGetChecksumOnChan_Locked(unsigned long chan, unsigned long proto, uint8_t ecuId,
                                        uint16_t endAddr16, uint8_t& outCks) {
    uint8_t req[8] = { ecuId, 0xB4, 0x00, 0x00, (uint8_t)((endAddr16 >> 8) & 0xFF), (uint8_t)(endAddr16 & 0xFF), 0, 0 };
    if (!TxPblSblDiag_Locked(chan, proto, req)) return false;
    uint8_t rsp[8] = {0};
    uint32_t rspCid = 0;
    std::string seen;
    if (!WaitPblSblFrameOnChan_Locked(chan, [ecuId](uint32_t, const uint8_t* d){
            return d[0] == ecuId && d[1] == 0xB1;
        }, rsp, rspCid, 2500, seen)) {
        return false;
    }
    outCks = rsp[2];
    return true;
}

static bool SblReadChunk_Locked(unsigned long chan, unsigned long proto, uint8_t ecuId,
                                uint8_t memType, uint8_t pageNum, uint16_t addrStart,
                                size_t chunkLen, std::vector<uint8_t>& outBytes, std::string& outErr) {
    outErr.clear();
    const size_t expectedPkts = (chunkLen + 4) / 5;
    for (int attempt = 1; attempt <= 3; attempt++) {
        outBytes.assign(chunkLen, 0xFF);
        std::vector<bool> seen(expectedPkts, false);
        size_t seenCount = 0;
        DrainRxBufferOnChannel_Locked(chan);
        const uint8_t req[8] = {
            ecuId, 0xD0, memType, pageNum,
            (uint8_t)((addrStart >> 8) & 0xFF), (uint8_t)(addrStart & 0xFF),
            (uint8_t)((chunkLen >> 8) & 0xFF), (uint8_t)(chunkLen & 0xFF)
        };
        if (!TxPblSblDiag_Locked(chan, proto, req)) {
            outErr = "0xD0 CAN gönderim hatası.";
            continue;
        }

        bool pktErr = false;
        auto pktDeadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(5000);
        while (seenCount < expectedPkts && std::chrono::steady_clock::now() < pktDeadline) {
            PASSTHRU_MSG rx[32];
            unsigned long numRx = 32;
            long st = g_vci.PassThruReadMsgs(chan, rx, &numRx, 35);
            if ((st == STATUS_NOERROR || st == 0x09) && numRx > 0) {
                for (unsigned long i = 0; i < numRx; i++) {
                    if ((rx[i].RxStatus & 0x01UL) != 0 || rx[i].DataSize != 12) continue;
                    uint32_t rxId = ((uint32_t)rx[i].Data[0] << 24) | ((uint32_t)rx[i].Data[1] << 16) |
                                    ((uint32_t)rx[i].Data[2] << 8) | (uint32_t)rx[i].Data[3];
                    if (rxId == 0x000FFFFE) continue;
                    const uint8_t* d = &rx[i].Data[4];
                    if (d[0] >= 0xA9 && d[0] <= 0xAD) {
                        size_t rxlen = (size_t)(d[0] - 0xA8);
                        size_t pktNo = ((size_t)d[1] << 8) | d[2];
                        size_t off = pktNo * 5;
                        if (pktNo >= expectedPkts || off + rxlen > chunkLen) {
                            pktErr = true;
                            break;
                        }
                        memcpy(&outBytes[off], &d[3], rxlen);
                        if (!seen[pktNo]) {
                            seen[pktNo] = true;
                            seenCount++;
                        }
                        pktDeadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
                    }
                }
                if (pktErr) break;
            }
        }
        if (pktErr || seenCount != expectedPkts) {
            char eb[96];
            sprintf(eb, "Paket kaybı/zaman aşımı (page=0x%02X @0x%04X, %u/%u paket).",
                    pageNum, addrStart, (unsigned)seenCount, (unsigned)expectedPkts);
            outErr = eb;
            continue;
        }
        uint32_t calcSum = 0;
        for (size_t i = 0; i < chunkLen; i++) calcSum += outBytes[i];
        uint8_t sblCks = 0;
        uint16_t endAddr = (uint16_t)((addrStart + chunkLen) & 0xFFFFU);
        if (SblGetChecksumOnChan_Locked(chan, proto, ecuId, endAddr, sblCks) && ((calcSum & 0xFF) == sblCks)) {
            return true;
        }
        char cb[96];
        sprintf(cb, "Checksum uyuşmazlığı (page=0x%02X @0x%04X, SBL=0x%02X, yerel=0x%02X).",
                pageNum, addrStart, sblCks, (unsigned)(calcSum & 0xFF));
        outErr = cb;
    }
    return false;
}

static bool EnterDualCanProgMode_Locked(unsigned long targetChan,
                                        int progStartPct,
                                        MultiBusSblCleanupGuard& cleanupGuard,
                                        std::string& outErr) {
    cleanupGuard.Begin();
    cleanupGuard.progModeEntered = true;

    AppendSblJobLog("[PROG] HS+MS CAN ağı Programlama Moduna alınıyor (0xFF 0x86, ~5 sn)...", progStartPct, "ProgMode");
    DrainRxBufferOnChannel_Locked(g_vci.channelHsCan);
    if (g_vci.hasMsCan && g_vci.channelMsCan) DrainRxBufferOnChannel_Locked(g_vci.channelMsCan);

    const uint8_t progReq[8] = { 0xFF, 0x86, 0, 0, 0, 0, 0, 0 };
    int txOk = 0;
    auto progEnd = std::chrono::steady_clock::now() + std::chrono::milliseconds(5000);
    while (std::chrono::steady_clock::now() < progEnd) {
        auto tickStart = std::chrono::steady_clock::now();
        if (TxPblSblDiag_Locked(g_vci.channelHsCan, g_vci.hsProtocol, progReq)) txOk++;
        if (g_vci.hasMsCan && g_vci.channelMsCan) {
            if (TxPblSblDiag_Locked(g_vci.channelMsCan, g_vci.msProtocol, progReq)) txOk++;
        }
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - tickStart).count();
        if (elapsed < 5) std::this_thread::sleep_for(std::chrono::milliseconds(5 - elapsed));
    }
    if (txOk == 0) {
        outErr = "Programlama modu (0xFF 0x86) CAN iletimi başarısız oldu.";
        return false;
    }

    auto quietStart = std::chrono::steady_clock::now();
    auto silenceDeadline = quietStart + std::chrono::milliseconds(5000);
    while (std::chrono::steady_clock::now() < silenceDeadline) {
        PASSTHRU_MSG rx[32];
        unsigned long n = 32;
        bool gotOtherTraffic = false;
        if (g_vci.PassThruReadMsgs(targetChan, rx, &n, 20) == STATUS_NOERROR && n > 0) {
            for (unsigned long i = 0; i < n; i++) {
                if ((rx[i].RxStatus & 0x01UL) == 0) {
                    gotOtherTraffic = true;
                    break;
                }
            }
        }
        if (gotOtherTraffic) quietStart = std::chrono::steady_clock::now();
        else if (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - quietStart).count() >= 250) {
            break;
        }
    }
    DrainRxBufferOnChannel_Locked(targetChan);
    return true;
}

static void UpdateSblJobHwFields(const SblOpenSessionInfo& info) {
    std::lock_guard<std::mutex> jlk(g_sblJobMutex);
    char bPart[12], bM0[8], bM1[8], bFp[8], bEp[8], bFc[8], bEc[8];
    sprintf(bPart, "0x%04X", info.partId);
    sprintf(bM0, "0x%02X", info.memsiz0);
    sprintf(bM1, "0x%02X", info.memsiz1);
    sprintf(bFp, "0x%02X", info.fprot);
    sprintf(bEp, "0x%02X", info.eprot);
    sprintf(bFc, "0x%02X", info.fclkdiv);
    sprintf(bEc, "0x%02X", info.eclkdiv);
    g_sblJob.hwNo = info.hwNo;
    g_sblJob.chip = info.chip.name;
    g_sblJob.partId = bPart;
    g_sblJob.memsiz0 = bM0;
    g_sblJob.memsiz1 = bM1;
    g_sblJob.fprot = bFp;
    g_sblJob.eprot = bEp;
    g_sblJob.fclkdiv = bFc;
    g_sblJob.eclkdiv = bEc;
}

static bool SblSessionOpen_Locked(const SblEcuTargetSpec& spec,
                                  const std::vector<uint8_t>& pinBytes,
                                  bool configureWriteClock,
                                  bool isFlashWrite,
                                  MultiBusSblCleanupGuard& cleanupGuard,
                                  SblOpenSessionInfo& outInfo,
                                  int progStartPct,
                                  int progEndPct,
                                  std::string& outErr) {
    outErr.clear();
    unsigned long chan = spec.useMsCan ? g_vci.channelMsCan : g_vci.channelHsCan;
    unsigned long proto = spec.useMsCan ? g_vci.msProtocol : g_vci.hsProtocol;
    if (!chan) {
        outErr = spec.useMsCan ? "MS-CAN (125 kbps, Pin 3/11) kanalı bu adaptörde aktif değil."
                               : "HS-CAN (500 kbps) kanalı açık değil.";
        return false;
    }

    std::vector<std::pair<uint16_t, std::vector<uint8_t>>> sblRecords;
    if (!LoadAndVerifySblHexFile(spec.sblRelPath, spec.sblSha256, sblRecords, outInfo.sblSha256, outErr)) {
        return false;
    }

    if (!EnterDualCanProgMode_Locked(chan, progStartPct, cleanupGuard, outErr)) {
        return false;
    }

    uint8_t rsp[8] = {0};
    uint32_t rspCid = 0;
    std::string seenSummary;
    uint8_t ecuId = spec.ecuId;

    if (spec.needsPin) {
        if (pinBytes.size() != 6) {
            outErr = "SECURITY_ACCESS_DENIED: CEM 0x50 için 6-byte (12 hex) PIN gereklidir.";
            return false;
        }
        AppendSblJobLog("[PIN] CEM 0x50 PBL PIN doğrulanıyor (0xBE -> 0xB9)...", progStartPct + 3, "PIN Doğrulama");
        uint8_t pinReq[8] = { ecuId, 0xBE, pinBytes[0], pinBytes[1], pinBytes[2], pinBytes[3], pinBytes[4], pinBytes[5] };
        DrainRxBufferOnChannel_Locked(chan);
        if (!TxPblSblDiag_Locked(chan, proto, pinReq) ||
            !WaitPblSblFrameOnChan_Locked(chan, [ecuId](uint32_t, const uint8_t* d){ return d[0] == ecuId && d[1] == 0xB9; }, rsp, rspCid, 2000, seenSummary)) {
            outErr = "ECU PBL PIN doğrulama yanıtı alınamadı (0xBE -> 0xB9)" + (seenSummary.empty() ? "." : (" [" + seenSummary + "]."));
            return false;
        }
        if (rsp[2] != 0x00) {
            outErr = "SECURITY_ACCESS_DENIED: CEM 0x50 PIN kodunu reddetti (0xB9 != 0x00).";
            return false;
        }
    }

    const uint8_t hwReq[8] = { ecuId, 0x88, 0, 0, 0, 0, 0, 0 };
    DrainRxBufferOnChannel_Locked(chan);
    if (!TxPblSblDiag_Locked(chan, proto, hwReq) ||
        !WaitPblSblFrameOnChan_Locked(chan, [ecuId](uint32_t, const uint8_t* d){ return d[0] == ecuId && d[1] == 0x8E; }, rsp, rspCid, 2000, seenSummary)) {
        outErr = spec.displayName + " PBL donanım numarası (0x88 -> 0x8E) yanıt vermedi" + (seenSummary.empty() ? "." : (" [" + seenSummary + "]."));
        return false;
    }
    char hwBuf[16];
    sprintf(hwBuf, "%02X%02X%02X%02X%02X%02X", rsp[2], rsp[3], rsp[4], rsp[5], rsp[6], rsp[7]);
    outInfo.hwNo = hwBuf;
    if (!LookupSblHwProfile(spec.key, outInfo.hwNo, outInfo.hwProfile)) {
        outErr = "Desteklenmeyen " + spec.displayName + " donanım numarası (" + outInfo.hwNo + "). Güvenlik beyaz listesinde yok.";
        return false;
    }
    if (!GetSblChipProfile(outInfo.hwProfile.chipName, outInfo.chip)) {
        outErr = "Tanımsız MCU profili: " + outInfo.hwProfile.chipName;
        return false;
    }
    AppendSblJobLog("[ID] HW=" + outInfo.hwNo + " · MCU=" + outInfo.chip.name, progStartPct + 5, "PBL Kimlik");

    const uint8_t pblStartReq[8] = { ecuId, 0xC0, 0, 0, 0, 0, 0, 0 };
    DrainRxBufferOnChannel_Locked(chan);
    if (!TxPblSblDiag_Locked(chan, proto, pblStartReq) ||
        !WaitPblSblFrameOnChan_Locked(chan, [ecuId](uint32_t, const uint8_t* d){ return d[0] == ecuId && d[1] == 0xC6; }, rsp, rspCid, 2000, seenSummary)) {
        outErr = spec.displayName + " PBL başlatılamadı (0xC0 -> 0xC6).";
        return false;
    }

    auto jumpAddr = [&](uint16_t addr16) -> bool {
        uint8_t req[8] = { ecuId, 0x9C, 0x00, 0x00, (uint8_t)((addr16 >> 8) & 0xFF), (uint8_t)(addr16 & 0xFF), 0, 0 };
        DrainRxBufferOnChannel_Locked(chan);
        return TxPblSblDiag_Locked(chan, proto, req) &&
               WaitPblSblFrameOnChan_Locked(chan, [ecuId](uint32_t, const uint8_t* d){ return d[0] == ecuId && d[1] == 0x9C; }, rsp, rspCid, 2000, seenSummary);
    };

    AppendSblJobLog("[SBL] RAM 0x" + ([&](){ char b[8]; sprintf(b, "%04X", spec.startAddr); return std::string(b); })() + " adresine SBL yükleniyor...", progStartPct + 8, "SBL Yükleme");
    if (!jumpAddr(spec.startAddr)) {
        outErr = "SBL başlangıç adresine geçilemedi.";
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    for (size_t r = 0; r < sblRecords.size(); r++) {
        uint16_t recAddr = sblRecords[r].first;
        const std::vector<uint8_t>& recData = sblRecords[r].second;
        if (!jumpAddr(recAddr)) {
            outErr = "SBL RAM adres ayarı başarısız (kayıt " + std::to_string(r + 1) + ").";
            return false;
        }
        uint8_t cks = 0;
        for (size_t pos = 0; pos < recData.size(); pos += 6) {
            size_t len = ((recData.size() - pos) < 6) ? (recData.size() - pos) : 6;
            for (size_t k = 0; k < len; k++) cks = PblAddChecksum(cks, recData[pos + k]);
            uint8_t fr[8] = { ecuId, (uint8_t)((len == 6) ? 0xAE : (0xA8 + len)), 0, 0, 0, 0, 0, 0 };
            for (size_t k = 0; k < len; k++) fr[2 + k] = recData[pos + k];
            if (!TxPblSblDiag_Locked(chan, proto, fr)) {
                outErr = "SBL RAM aktarım hatası.";
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(6));
        }
        if (spec.useUploadCks) {
            DrainRxBufferOnChannel_Locked(chan);
            uint16_t endAddr = (uint16_t)((recAddr + recData.size()) & 0xFFFFU);
            uint8_t ecuCks = 0;
            if (!SblGetChecksumOnChan_Locked(chan, proto, ecuId, endAddr, ecuCks) || ecuCks != cks) {
                outErr = "SBL yükleme checksum hatası (kayıt " + std::to_string(r + 1) + ").";
                return false;
            }
        }
    }
    if (!jumpAddr(spec.startAddr)) {
        outErr = "SBL çalıştırma adresi ayarlanamadı.";
        return false;
    }

    const uint8_t sblGo[8] = { ecuId, 0xA0, 0, 0, 0, 0, 0, 0 };
    DrainRxBufferOnChannel_Locked(chan);
    if (!TxPblSblDiag_Locked(chan, proto, sblGo) ||
        !WaitPblSblFrameOnChan_Locked(chan, [ecuId](uint32_t, const uint8_t* d){ return d[0] == ecuId && d[1] == 0xA0; }, rsp, rspCid, 2000, seenSummary)) {
        outErr = "RAM-SBL başlatma komutu (0xA0) yanıt vermedi.";
        return false;
    }
    if (!WaitPblSblFrameOnChan_Locked(chan, [](uint32_t, const uint8_t* d){ return d[0] == 0xFF && d[1] == 0xAF && d[2] == 0x01; }, rsp, rspCid, 5000, seenSummary)) {
        outErr = "RAM-SBL canlılık bildirimi (0xFF 0xAF 0x01) alınamadı.";
        return false;
    }
    cleanupGuard.sblStarted = true;
    outInfo.partId = (uint16_t)(((uint16_t)rsp[3] << 8) | rsp[4]);
    outInfo.memsiz0 = rsp[5];
    outInfo.memsiz1 = rsp[6];

    bool partMatched = false;
    for (size_t i = 0; i < outInfo.hwProfile.expectedPartIds.size(); i++) {
        if (outInfo.hwProfile.expectedPartIds[i] == outInfo.partId) { partMatched = true; break; }
    }
    if (!partMatched) {
        char pb[16]; sprintf(pb, "0x%04X", outInfo.partId);
        outErr = "Beklenmeyen MCU PartID: " + std::string(pb) + " (HW=" + outInfo.hwNo + ").";
        return false;
    }

    uint8_t clkVal = configureWriteClock ? spec.writeClkDiv : 0x00;
    const uint8_t cfgReq[8] = { ecuId, 0xCC, clkVal, clkVal, 0, 0, 0, 0 };
    DrainRxBufferOnChannel_Locked(chan);
    if (!TxPblSblDiag_Locked(chan, proto, cfgReq) ||
        !WaitPblSblFrameOnChan_Locked(chan, [ecuId](uint32_t, const uint8_t* d){ return d[0] == ecuId && d[1] == 0xAF && d[2] == 0x02; }, rsp, rspCid, 3000, seenSummary)) {
        outErr = "SBL yapılandırma yanıtı (0xCC -> 0xAF 0x02) alınamadı.";
        return false;
    }
    outInfo.fclkdiv = rsp[4];
    outInfo.eclkdiv = rsp[5];
    outInfo.fprot = rsp[6];
    outInfo.eprot = rsp[7];

    UpdateSblJobHwFields(outInfo);

    char cfgMsg[128];
    sprintf(cfgMsg, "[SBL-OK] PartID=0x%04X FPROT=0x%02X EPROT=0x%02X FCLKDIV=0x%02X ECLKDIV=0x%02X",
            outInfo.partId, outInfo.fprot, outInfo.eprot, outInfo.fclkdiv, outInfo.eclkdiv);
    AppendSblJobLog(cfgMsg, progEndPct, "SBL Hazır");

    if (configureWriteClock) {
        if (!isFlashWrite) {
            if (outInfo.eprot != 0xFF || (outInfo.eclkdiv & 0x80) == 0 ||
                (outInfo.eclkdiv & 0x3F) < 0x10 || (outInfo.eclkdiv & 0x3F) > 0x2F) {
                char eb[128];
                sprintf(eb, "Güvensiz EEPROM yazma yapılandırması (EPROT=0x%02X, ECLKDIV=0x%02X); yazma iptal edildi.",
                        outInfo.eprot, outInfo.eclkdiv);
                outErr = eb;
                return false;
            }
        } else {
            if ((outInfo.fprot != 0xFF && outInfo.fprot != 0xC7) || (outInfo.fclkdiv & 0x80) == 0 ||
                (outInfo.fclkdiv & 0x3F) < 0x10 || (outInfo.fclkdiv & 0x3F) > 0x2F) {
                char eb[128];
                sprintf(eb, "Güvensiz Flash yazma yapılandırması (FPROT=0x%02X, FCLKDIV=0x%02X); yazma iptal edildi.",
                        outInfo.fprot, outInfo.fclkdiv);
                outErr = eb;
                return false;
            }
        }
    }
    return true;
}

static bool SblReadMemory_Locked(unsigned long chan, unsigned long proto, uint8_t ecuId,
                                 const SblChipProfile& chip, bool isFlash,
                                 std::vector<uint8_t>& outData, int progStartPct, int progEndPct,
                                 int& outPageCount, std::string& outErr) {
    outData.clear();
    outErr.clear();
    outPageCount = 0;

    size_t expectedTotal = 0;
    std::vector<SblMemRegion> regions = GetChipRegions(chip, isFlash, expectedTotal);
    const uint16_t chunkSize = isFlash ? 2048 : 1024;
    const uint8_t memType = isFlash ? 0x00 : 0x01;

    int totalChunks = 0;
    for (size_t r = 0; r < regions.size(); r++) {
        totalChunks += regions[r].pageCount * (regions[r].pageSize / chunkSize);
        outPageCount += regions[r].pageCount;
    }

    outData.reserve(expectedTotal);
    int chunkIdx = 0;
    for (size_t r = 0; r < regions.size(); r++) {
        const SblMemRegion& reg = regions[r];
        for (int p = 0; p < reg.pageCount; p++) {
            uint8_t pageNum = (uint8_t)(reg.pageStart + p);
            for (uint16_t off = 0; off < reg.pageSize; off += chunkSize) {
                uint16_t addr = (uint16_t)(reg.addrStart + off);
                std::vector<uint8_t> chunk;
                if (!SblReadChunk_Locked(chan, proto, ecuId, memType, pageNum, addr, chunkSize, chunk, outErr)) {
                    return false;
                }
                outData.insert(outData.end(), chunk.begin(), chunk.end());
                chunkIdx++;
                int pct = progStartPct + ((totalChunks > 0) ? ((chunkIdx * (progEndPct - progStartPct)) / totalChunks) : 0);
                if (!isFlash || off == 0 || chunkIdx == totalChunks) {
                    char lb[96];
                    sprintf(lb, "[OKUMA-%s] Sayfa 0x%02X @0x%04X (%d/%d blok) OK",
                            isFlash ? "FLASH" : "EEPROM", pageNum, addr, chunkIdx, totalChunks);
                    AppendSblJobLog(lb, pct, isFlash ? "Flash Okunuyor" : "EEPROM Okunuyor");
                } else {
                    AppendSblJobLog("", pct, "Flash Okunuyor");
                }
            }
        }
    }

    if (outData.size() != expectedTotal) {
        outErr = "Okunan bellek boyutu beklenenle eşleşmiyor.";
        return false;
    }
    return true;
}

static bool EcmSblSessionOpen_Locked(const SblEcuTargetSpec& spec,
                                     MultiBusSblCleanupGuard& cleanupGuard,
                                     SblOpenSessionInfo& outInfo,
                                     uint8_t& outActiveEcuId,
                                     int progStartPct,
                                     int progEndPct,
                                     std::string& outErr) {
    outErr.clear();
    outActiveEcuId = spec.ecuId;
    unsigned long chan = g_vci.channelHsCan;
    unsigned long proto = g_vci.hsProtocol;
    if (!chan) {
        outErr = "HS-CAN (500 kbps) kanalı açık değil.";
        return false;
    }

    const uint32_t sblBase32 = 0x007FC000U;
    std::vector<std::pair<uint32_t, std::vector<uint8_t>>> sblRecords;
    if (!LoadAndVerifySblHexFile32(spec.sblRelPath, spec.sblSha256, sblBase32, 0x007FFBFFU,
                                   sblRecords, outInfo.sblSha256, outErr)) {
        return false;
    }

    std::vector<uint8_t> flatSbl;
    for (size_t i = 0; i < sblRecords.size(); i++) {
        if (sblRecords[i].first != sblBase32 + (uint32_t)flatSbl.size()) {
            outErr = "ECM SBL HEX kayıtları bitişik değil (0x007FC000).";
            return false;
        }
        flatSbl.insert(flatSbl.end(), sblRecords[i].second.begin(), sblRecords[i].second.end());
    }
    if (flatSbl.empty() || sblBase32 + flatSbl.size() > 0x007FFC00U) {
        outErr = "ECM SBL boyutu geçersiz.";
        return false;
    }

    if (!EnterDualCanProgMode_Locked(chan, progStartPct, cleanupGuard, outErr)) {
        return false;
    }

    uint8_t rsp[8] = {0};
    uint32_t rspCid = 0;
    std::string seenSummary;
    uint8_t activeId = 0;
    const uint8_t probeIds[2] = { 0x11, 0x7A };
    for (int p = 0; p < 2; p++) {
        uint8_t nid = probeIds[p];
        const uint8_t hwReq[8] = { nid, 0x88, 0, 0, 0, 0, 0, 0 };
        DrainRxBufferOnChannel_Locked(chan);
        if (TxPblSblDiag_Locked(chan, proto, hwReq) &&
            WaitPblSblFrameOnChan_Locked(chan, [nid](uint32_t, const uint8_t* d){ return d[0] == nid && d[1] == 0x8E; },
                                         rsp, rspCid, 1200, seenSummary)) {
            activeId = nid;
            break;
        }
    }
    if (activeId == 0) {
        outErr = "ECM PBL donanım numarası (0x11 / 0x7A -> 0x88/0x8E) yanıt vermedi" +
                 (seenSummary.empty() ? "." : (" [" + seenSummary + "]."));
        return false;
    }

    outActiveEcuId = activeId;
    cleanupGuard.targetEcuId = activeId;

    char hwBuf[16];
    sprintf(hwBuf, "%02X%02X%02X%02X%02X%02X", rsp[2], rsp[3], rsp[4], rsp[5], rsp[6], rsp[7]);
    outInfo.hwNo = hwBuf;
    if (!LookupSblHwProfile(spec.key, outInfo.hwNo, outInfo.hwProfile)) {
        outErr = "Desteklenmeyen ECM donanım numarası (" + outInfo.hwNo + ").";
        return false;
    }
    if (!GetSblChipProfile(outInfo.hwProfile.chipName, outInfo.chip)) {
        outErr = "Tanımsız ECM MCU profili: " + outInfo.hwProfile.chipName;
        return false;
    }
    {
        char idMsg[128];
        sprintf(idMsg, "[ID] ECM Node=0x%02X · HW=%s · MCU=%s", activeId, outInfo.hwNo.c_str(), outInfo.chip.name.c_str());
        AppendSblJobLog(idMsg, progStartPct + 5, "ECM Kimlik");
    }

    const uint8_t pblStartReq[8] = { activeId, 0xC0, 0, 0, 0, 0, 0, 0 };
    DrainRxBufferOnChannel_Locked(chan);
    if (!TxPblSblDiag_Locked(chan, proto, pblStartReq) ||
        !WaitPblSblFrameOnChan_Locked(chan, [activeId](uint32_t, const uint8_t* d){ return d[0] == activeId && d[1] == 0xC6; },
                                      rsp, rspCid, 2000, seenSummary)) {
        outErr = "ECM PBL başlatılamadı (0xC0 -> 0xC6)" + (seenSummary.empty() ? "." : (" [" + seenSummary + "]."));
        return false;
    }

    // Set 32-bit SRAM load address ONCE (CBOOT 0x01D310 copies curr_addr -> write_ptr once when flag & 0x04 == 0)
    AppendSblJobLog("[SBL] PowerPC SRAM 0x007FC000 adresine BOOT-Kilitli RW SBL yükleniyor (" + std::to_string(flatSbl.size()) + " B)...",
                    progStartPct + 8, "SBL Yükleme");
    const uint8_t setAddr32Req[8] = {
        activeId, 0x9C,
        (uint8_t)((sblBase32 >> 24) & 0xFF), (uint8_t)((sblBase32 >> 16) & 0xFF),
        (uint8_t)((sblBase32 >> 8) & 0xFF),  (uint8_t)(sblBase32 & 0xFF),
        0, 0
    };
    DrainRxBufferOnChannel_Locked(chan);
    if (!TxPblSblDiag_Locked(chan, proto, setAddr32Req) ||
        !WaitPblSblFrameOnChan_Locked(chan, [activeId](uint32_t, const uint8_t* d){ return d[0] == activeId && d[1] == 0x9C; },
                                      rsp, rspCid, 2000, seenSummary)) {
        outErr = "ECM SBL SRAM adresi (0x9C -> 0x007FC000) ayarlanamadı.";
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    uint8_t cks = 0;
    for (size_t pos = 0; pos < flatSbl.size(); pos += 6) {
        size_t len = ((flatSbl.size() - pos) < 6) ? (flatSbl.size() - pos) : 6;
        for (size_t k = 0; k < len; k++) cks = PblAddChecksum(cks, flatSbl[pos + k]);
        uint8_t fr[8] = { activeId, (uint8_t)((len == 6) ? 0xAE : (0xA8 + len)), 0, 0, 0, 0, 0, 0 };
        for (size_t k = 0; k < len; k++) fr[2 + k] = flatSbl[pos + k];
        if (!TxPblSblDiag_Locked(chan, proto, fr)) {
            outErr = "ECM SBL SRAM aktarım hatası.";
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    uint32_t endAddr32 = sblBase32 + (uint32_t)flatSbl.size();
    const uint8_t cksReq32[8] = {
        activeId, 0xB4,
        (uint8_t)((endAddr32 >> 24) & 0xFF), (uint8_t)((endAddr32 >> 16) & 0xFF),
        (uint8_t)((endAddr32 >> 8) & 0xFF),  (uint8_t)(endAddr32 & 0xFF),
        0, 0
    };
    DrainRxBufferOnChannel_Locked(chan);
    if (!TxPblSblDiag_Locked(chan, proto, cksReq32) ||
        !WaitPblSblFrameOnChan_Locked(chan, [activeId](uint32_t, const uint8_t* d){ return d[0] == activeId && d[1] == 0xB1; },
                                      rsp, rspCid, 2500, seenSummary)) {
        outErr = "ECM SBL yükleme checksum yanıtı (0xB4 -> 0xB1) alınamadı.";
        return false;
    }
    if (rsp[2] != cks) {
        char eb[128];
        sprintf(eb, "ECM SBL yükleme checksum uyuşmazlığı: beklenen=0x%02X, ECU=0x%02X.", cks, rsp[2]);
        outErr = eb;
        return false;
    }

    const uint8_t sblGo[8] = { activeId, 0xA0, 0, 0, 0, 0, 0, 0 };
    DrainRxBufferOnChannel_Locked(chan);
    if (!TxPblSblDiag_Locked(chan, proto, sblGo) ||
        !WaitPblSblFrameOnChan_Locked(chan, [activeId](uint32_t, const uint8_t* d){ return d[0] == activeId && d[1] == 0xA0; },
                                      rsp, rspCid, 2000, seenSummary)) {
        outErr = "ECM RAM-SBL başlatma komutu (0xA0) yanıt vermedi.";
        return false;
    }
    if (!WaitPblSblFrameOnChan_Locked(chan, [](uint32_t, const uint8_t* d){ return d[0] == 0xFF && d[1] == 0xAF && d[2] == 0x01; },
                                      rsp, rspCid, 3000, seenSummary)) {
        outErr = "ECM RAM-SBL canlılık bildirimi (0xFF 0xAF 0x01) alınamadı.";
        return false;
    }
    cleanupGuard.sblStarted = true;
    outInfo.partId = (uint16_t)(((uint16_t)rsp[3] << 8) | rsp[4]);
    outInfo.memsiz0 = rsp[5];
    outInfo.memsiz1 = rsp[6];

    uint8_t pidHi = (uint8_t)((outInfo.partId >> 8) & 0xFFU);
    if (pidHi != 0x35 && pidHi != 0x36) {
        char pb[96];
        sprintf(pb, "Beklenmeyen PowerPC PartID: 0x%04X (beklenen MPC561-564: 0x35xx / 0x36xx).", outInfo.partId);
        outErr = pb;
        return false;
    }

    const uint8_t cfgReq[8] = { activeId, 0xCC, 0, 0, 0, 0, 0, 0 };
    DrainRxBufferOnChannel_Locked(chan);
    if (!TxPblSblDiag_Locked(chan, proto, cfgReq) ||
        !WaitPblSblFrameOnChan_Locked(chan, [activeId](uint32_t, const uint8_t* d){ return d[0] == activeId && d[1] == 0xAF && d[2] == 0x02; },
                                      rsp, rspCid, 2000, seenSummary)) {
        outErr = "ECM SBL yapılandırma yanıtı (0xCC -> 0xAF 0x02) alınamadı.";
        return false;
    }
    outInfo.fclkdiv = rsp[4];
    outInfo.eclkdiv = rsp[5];
    outInfo.fprot = rsp[6];
    outInfo.eprot = rsp[7];

    UpdateSblJobHwFields(outInfo);
    char cfgMsg[128];
    sprintf(cfgMsg, "[SBL-OK] ECM Korumalı RW SBL Hazır · Node=0x%02X · PartID=0x%04X · BOOT-LOCK=0x000000..0x03FFFF",
            activeId, outInfo.partId);
    AppendSblJobLog(cfgMsg, progEndPct, "ECM SBL Hazır");
    return true;
}

static bool EcmSblReadLinear_Locked(unsigned long chan,
                                    unsigned long proto,
                                    uint8_t activeEcuId,
                                    uint32_t startAddr32,
                                    uint32_t totalBytes,
                                    std::vector<uint8_t>& outData,
                                    int progStartPct,
                                    int progEndPct,
                                    int& outBlockCount,
                                    std::string& outErr) {
    outData.clear();
    outErr.clear();
    const uint32_t blockSize = 512U;
    const size_t expectedPkts = 74U;
    bool inFlash = ((uint64_t)startAddr32 + (uint64_t)totalBytes <= 0x00200000ULL);
    bool inSram = (startAddr32 >= 0x007FC000U && (uint64_t)startAddr32 + (uint64_t)totalBytes <= 0x007FD800ULL);
    if (totalBytes == 0 || (totalBytes % blockSize) != 0 || (!inFlash && !inSram)) {
        outErr = "Geçersiz ECM doğrusal okuma aralığı.";
        return false;
    }

    int totalBlocks = (int)(totalBytes / blockSize);
    outBlockCount = totalBlocks;
    outData.reserve(totalBytes);

    for (int blk = 0; blk < totalBlocks; blk++) {
        uint32_t addr = startAddr32 + (uint32_t)blk * blockSize;
        uint8_t blockBuf[512];
        bool blkOk = false;

        for (int attempt = 1; attempt <= 4 && !blkOk; attempt++) {
            uint8_t paceTicks = (attempt == 1) ? 0 : ((attempt == 2) ? 16 : 40);
            DrainRxBufferOnChannel_Locked(chan);
            const uint8_t req[8] = {
                activeEcuId, 0xD2,
                (uint8_t)((addr >> 16) & 0xFF), (uint8_t)((addr >> 8) & 0xFF), (uint8_t)(addr & 0xFF),
                0x02, 0x00, paceTicks
            };
            if (!TxPblSblDiag_Locked(chan, proto, req)) {
                outErr = "ECM 0xD2 CAN gönderim hatası.";
                continue;
            }

            bool seen[74] = {false};
            size_t seenCount = 0;
            bool gotTrailer = false;
            uint8_t trailer[8] = {0};
            bool errAbort = false;
            auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(4000);

            while (std::chrono::steady_clock::now() < deadline) {
                PASSTHRU_MSG rx[64];
                unsigned long numRx = 64;
                long st = g_vci.PassThruReadMsgs(chan, rx, &numRx, 30);
                if ((st == STATUS_NOERROR || st == 0x09) && numRx > 0) {
                    for (unsigned long i = 0; i < numRx; i++) {
                        if ((rx[i].RxStatus & 0x01UL) != 0 || rx[i].DataSize != 12) continue;
                        uint32_t rxId = ((uint32_t)rx[i].Data[0] << 24) | ((uint32_t)rx[i].Data[1] << 16) |
                                        ((uint32_t)rx[i].Data[2] << 8) | (uint32_t)rx[i].Data[3];
                        if (rxId == 0x000FFFFE) continue;
                        const uint8_t* d = &rx[i].Data[4];
                        if (d[0] == activeEcuId && d[1] == 0xA9) {
                            char eb[96];
                            sprintf(eb, "ECM SBL okuma sınırı hatası (0xA9 0x%02X @0x%06X).", d[2], addr);
                            outErr = eb;
                            return false;
                        }
                        if (d[0] >= 0x80 && d[0] < (uint8_t)(0x80 + expectedPkts)) {
                            size_t seq = (size_t)(d[0] - 0x80U);
                            size_t copyOff = seq * 7U;
                            size_t copyLen = (blockSize - copyOff < 7U) ? (blockSize - copyOff) : 7U;
                            memcpy(&blockBuf[copyOff], &d[1], copyLen);
                            if (!seen[seq]) {
                                seen[seq] = true;
                                seenCount++;
                            }
                            deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
                        } else if (d[0] == activeEcuId && d[1] == 0xB1) {
                            memcpy(trailer, d, 8);
                            gotTrailer = true;
                            deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
                        }
                    }
                }
                if (seenCount == expectedPkts && gotTrailer) {
                    uint16_t expCrc = CalcCrc16Ccitt(blockBuf, blockSize);
                    uint16_t gotCrc = (uint16_t)(((uint16_t)trailer[2] << 8) | trailer[3]);
                    uint32_t s8 = 0;
                    for (size_t k = 0; k < blockSize; k++) s8 += blockBuf[k];
                    if (trailer[5] == (uint8_t)expectedPkts && expCrc == gotCrc && (uint8_t)(s8 & 0xFFU) == trailer[4]) {
                        blkOk = true;
                    } else {
                        char eb[128];
                        sprintf(eb, "ECM CRC16/Sum8 uyuşmazlığı (@0x%06X: ECU=0x%04X/%02X, Yerel=0x%04X/%02X).",
                                addr, gotCrc, trailer[4], expCrc, (unsigned)(s8 & 0xFFU));
                        outErr = eb;
                        errAbort = true;
                    }
                    break;
                }
            }

            if (!blkOk && !errAbort) {
                char eb[112];
                sprintf(eb, "ECM blok okuma zaman aşımı (@0x%06X, %u/74 paket, trl=%d).",
                        addr, (unsigned)seenCount, gotTrailer ? 1 : 0);
                outErr = eb;
            }
        }

        if (!blkOk) return false;
        outData.insert(outData.end(), blockBuf, blockBuf + blockSize);

        int pct = progStartPct + (((blk + 1) * (progEndPct - progStartPct)) / totalBlocks);
        if (((blk + 1) % 64) == 0 || (blk + 1) == totalBlocks) {
            uint32_t doneKb = ((uint32_t)(blk + 1) * blockSize) / 1024U;
            uint32_t totKb = totalBytes / 1024U;
            char lb[112];
            sprintf(lb, "[OKUMA-ECM] 0x%06X / 0x%06X (%u KB / %u KB) CRC16 OK",
                    addr + blockSize, startAddr32 + totalBytes, doneKb, totKb);
            AppendSblJobLog(lb, pct, "ECM Flash Okunuyor");
        } else {
            AppendSblJobLog("", pct, "ECM Flash Okunuyor");
        }
    }
    return outData.size() == totalBytes;
}

struct EcmFlashSectorSpan {
    uint32_t addr = 0;
    uint32_t size = 0;
};

struct EcmCfiGeometry {
    bool valid = false;
    uint8_t drvMode = 0;       // 0x01=Intel x32, 0x11=Intel dual-x16, 0x02=AMD x32, 0x12=AMD dual-x16
    uint16_t cmdSet = 0;       // 0x0003=Intel/ST, 0x0002=AMD/Spansion
    bool isDual16 = false;
    uint32_t mfgWord = 0;
    uint32_t devWord = 0;
    uint32_t origBr0 = 0;
    uint32_t origOr0 = 0;
    uint32_t totalBytes = 0;
    std::string chipSummary;
    std::string regionSummary;
    std::vector<EcmFlashSectorSpan> sectors;
};

static uint32_t ReadBe32At(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static bool EcmQueryCfiAndGeometry_Locked(unsigned long chan,
                                          unsigned long proto,
                                          uint8_t activeEcuId,
                                          EcmCfiGeometry& outGeo,
                                          std::string& outErr) {
    outGeo = EcmCfiGeometry();
    outErr.clear();

    const uint8_t ceReq[8] = { activeEcuId, 0xCE, 0, 0, 0, 0, 0, 0 };
    uint8_t rsp[8] = {0};
    uint32_t rspCid = 0;
    std::string seen;
    DrainRxBufferOnChannel_Locked(chan);
    if (!TxPblSblDiag_Locked(chan, proto, ceReq) ||
        !WaitPblSblFrameOnChan_Locked(chan, [activeEcuId](uint32_t, const uint8_t* d){
            return d[0] == activeEcuId && d[1] == 0xCF;
        }, rsp, rspCid, 3000, seen)) {
        outErr = "ECM CFI sorgu komutu (0xCE -> 0xCF) yanıt vermedi.";
        return false;
    }

    std::vector<uint8_t> snap;
    int dummyBlk = 0;
    if (!EcmSblReadLinear_Locked(chan, proto, activeEcuId, 0x007FD000U, 512U, snap, 18, 20, dummyBlk, outErr) ||
        snap.size() != 512U) {
        if (outErr.empty()) outErr = "ECM CFI 512B tanılama tamponu (0x007FD000) okunamadı.";
        return false;
    }

    outGeo.origBr0 = ReadBe32At(&snap[0x1F0]);
    outGeo.origOr0 = ReadBe32At(&snap[0x1F4]);
    uint32_t wBefore = ReadBe32At(&snap[0x1F8]);
    uint32_t wAfter  = ReadBe32At(&snap[0x1FC]);
    uint32_t rawMfg  = ReadBe32At(&snap[0x180]);
    uint32_t rawDev  = ReadBe32At(&snap[0x184]);
    uint32_t mskMfg  = ReadBe32At(&snap[0x188]);
    uint32_t mskDev  = ReadBe32At(&snap[0x18C]);
    if (rsp[2] != 0 || wBefore != wAfter) {
        char eb[220];
        sprintf(eb, "ECM Flash imza/Read-Array doğrulaması başarısız (st=%u, before=0x%08X, after=0x%08X, mfg=0x%08X/0x%08X, dev=0x%08X/0x%08X, BR0=0x%08X).",
                (unsigned)rsp[2], wBefore, wAfter, rawMfg, mskMfg, rawDev, mskDev, outGeo.origBr0);
        outErr = eb;
        return false;
    }

    // Bosch factory ST M58BW016DB/FB scrambled x32 bus signature (backup.FLS 0x03EB24..0x03EEC8)
    if (rsp[3] == 'M' && rsp[4] == '5' && rsp[5] == '8' && rsp[6] == 0x21U &&
        mskMfg == 0x00000008U && mskDev == 0x41030028U) {
        outGeo.drvMode = 0x21U;
        outGeo.cmdSet = 0x0003U;
        outGeo.isDual16 = false;
        outGeo.mfgWord = 0x0020U;
        outGeo.devWord = 0x88CFU;
        uint32_t curAddr = 0;
        for (uint32_t k = 0; k < 8U; k++) {
            outGeo.sectors.push_back({ curAddr, 8192U });
            curAddr += 8192U;
        }
        for (uint32_t k = 0; k < 31U; k++) {
            outGeo.sectors.push_back({ curAddr, 65536U });
            curAddr += 65536U;
        }
        outGeo.totalBytes = curAddr;
        outGeo.regionSummary = "8x8KB + 31x64KB";
        char csBuf[256];
        sprintf(csBuf, "ST M58BW016DB/FB x32 (Bosch Scrambled 0xC54000A8) · Mfg=0x0020 Dev=0x88CF · drvMode=0x21 · BR0=0x%08X · [8x8KB + 31x64KB]",
                outGeo.origBr0);
        outGeo.chipSummary = csBuf;
        outGeo.valid = true;
        return true;
    }

    bool p1LowQry  = (snap[0x43] == 'Q' && snap[0x47] == 'R' && snap[0x4B] == 'Y');
    bool p1HighQry = (snap[0x41] == 'Q' && snap[0x45] == 'R' && snap[0x49] == 'Y');
    bool p2LowQry  = (snap[0x103] == 'Q' && snap[0x107] == 'R' && snap[0x10B] == 'Y');
    bool p2HighQry = (snap[0x101] == 'Q' && snap[0x105] == 'R' && snap[0x109] == 'Y');

    if (!p1LowQry && !p2LowQry) {
        char diag[240];
        sprintf(diag, "ECM Flash CFI 'QRY' imzası bulunamadı (P1=0x%08X/%08X/%08X, P2=0x%08X, P4=0x%08X, P5=0x%08X, ID_I=0x%08X/%08X, ID_A=0x%08X/%08X, BR0=0x%08X).",
                ReadBe32At(&snap[0x40]), ReadBe32At(&snap[0x44]), ReadBe32At(&snap[0x48]),
                ReadBe32At(&snap[0x100]), ReadBe32At(&snap[0x1A8]), ReadBe32At(&snap[0x1D0]),
                ReadBe32At(&snap[0x180]), ReadBe32At(&snap[0x184]),
                ReadBe32At(&snap[0x190]), ReadBe32At(&snap[0x194]), outGeo.origBr0);
        outErr = diag;
        return false;
    }

    outGeo.isDual16 = (!p1HighQry && p2HighQry);
    auto cfiByte = [&](uint32_t woff) -> uint8_t {
        return snap[woff * 4U + 3U];
    };
    outGeo.cmdSet = (uint16_t)(((uint16_t)cfiByte(0x14) << 8) | cfiByte(0x13));
    if (outGeo.cmdSet == 0x0003 || outGeo.cmdSet == 0x0001) {
        outGeo.drvMode = outGeo.isDual16 ? 0x11 : 0x01;
        outGeo.mfgWord = ReadBe32At(&snap[outGeo.isDual16 ? 0x188 : 0x180]);
        outGeo.devWord = ReadBe32At(&snap[outGeo.isDual16 ? 0x18C : 0x184]);
    } else if (outGeo.cmdSet == 0x0002) {
        outGeo.drvMode = outGeo.isDual16 ? 0x12 : 0x02;
        outGeo.mfgWord = ReadBe32At(&snap[outGeo.isDual16 ? 0x1A0 : 0x190]);
        outGeo.devWord = ReadBe32At(&snap[outGeo.isDual16 ? 0x1A4 : 0x194]);
    } else {
        char eb[128];
        sprintf(eb, "Desteklenmeyen NOR Flash CFI komut kümesi: 0x%04X.", outGeo.cmdSet);
        outErr = eb;
        return false;
    }

    uint8_t numRegs = cfiByte(0x2C);
    if (numRegs == 0 || numRegs > 4) {
        outErr = "Geçersiz CFI Erase Region sayısı: " + std::to_string(numRegs);
        return false;
    }

    struct RawReg { uint32_t count; uint32_t blockSize; };
    std::vector<RawReg> regs;
    uint32_t sumBytes = 0;
    for (uint8_t r = 0; r < numRegs; r++) {
        uint32_t w = 0x2DU + 4U * r;
        uint32_t cnt = (((uint32_t)cfiByte(w + 1) << 8) | cfiByte(w + 0)) + 1U;
        uint32_t bsz = (((uint32_t)cfiByte(w + 3) << 8) | cfiByte(w + 2)) * 256U;
        if (cnt == 0 || bsz < 8192U) {
            outErr = "Geçersiz CFI sektör boyutu (< 8 KB).";
            return false;
        }
        regs.push_back({ cnt, bsz });
        sumBytes += cnt * bsz;
    }
    if (outGeo.isDual16 && sumBytes == 0x00100000U) {
        for (size_t i = 0; i < regs.size(); i++) regs[i].blockSize *= 2U;
        sumBytes *= 2U;
    }
    if (sumBytes != 0x00200000U) {
        char eb[128];
        sprintf(eb, "CFI toplam Flash boyutu 2.0 MB değil (0x%06X).", sumBytes);
        outErr = eb;
        return false;
    }

    // Handle Top-Boot device IDs if CFI regions were listed small-first (e.g. M58BW016DT 0x88CE or Am29BDD160GT)
    uint16_t dev16 = (uint16_t)(outGeo.devWord & 0xFFFFU);
    if (regs.size() == 2 && regs[0].blockSize < regs[1].blockSize &&
        (dev16 == 0x88CEU || dev16 == 0x88C4U || dev16 == 0x22C4U)) {
        std::reverse(regs.begin(), regs.end());
    }

    uint32_t curAddr = 0;
    std::ostringstream rs;
    for (size_t i = 0; i < regs.size(); i++) {
        if (i > 0) rs << " + ";
        rs << regs[i].count << "x" << (regs[i].blockSize / 1024U) << "KB";
        for (uint32_t k = 0; k < regs[i].count; k++) {
            outGeo.sectors.push_back({ curAddr, regs[i].blockSize });
            curAddr += regs[i].blockSize;
        }
    }
    outGeo.totalBytes = curAddr;
    outGeo.regionSummary = rs.str();

    const char* fam = (outGeo.cmdSet == 0x0002) ? "AMD/Spansion" : "Intel/ST";
    const char* busw = outGeo.isDual16 ? "Dual-x16" : "x32";
    const char* chipName = "";
    if ((outGeo.mfgWord & 0xFFU) == 0x20U && dev16 == 0x88CFU) chipName = " (ST M58BW016DB/FB Bottom-Boot)";
    else if ((outGeo.mfgWord & 0xFFU) == 0x20U && dev16 == 0x88CEU) chipName = " (ST M58BW016DT/FT Top-Boot)";
    else if ((outGeo.mfgWord & 0xFFU) == 0x01U) chipName = " (Spansion S29CD016J/Am29BDD160G)";

    char csBuf[256];
    sprintf(csBuf, "%s %s%s · Mfg=0x%04X Dev=0x%04X · CmdSet=0x%04X · drvMode=0x%02X · BR0=0x%08X · [%s]",
            fam, busw, chipName, (unsigned)(outGeo.mfgWord & 0xFFFFU), (unsigned)dev16,
            (unsigned)outGeo.cmdSet, (unsigned)outGeo.drvMode, outGeo.origBr0, outGeo.regionSummary.c_str());
    outGeo.chipSummary = csBuf;
    outGeo.valid = true;
    return true;
}

static bool EcmStageAndProgram256_Locked(unsigned long chan,
                                         unsigned long proto,
                                         uint8_t activeEcuId,
                                         uint8_t drvMode,
                                         uint32_t pageAddr,
                                         const uint8_t* page256,
                                         std::string& outErr) {
    uint16_t expCrc = CalcCrc16Ccitt(page256, 256);
    uint8_t rsp[8] = {0};
    uint32_t rspCid = 0;
    std::string seen;

    bool staged = false;
    for (int attempt = 1; attempt <= 3 && !staged; attempt++) {
        const uint8_t d4Req[8] = {
            activeEcuId, 0xD4,
            (uint8_t)((expCrc >> 8) & 0xFF), (uint8_t)(expCrc & 0xFF),
            0, 0, 0, 0
        };
        DrainRxBufferOnChannel_Locked(chan);
        if (!TxPblSblDiag_Locked(chan, proto, d4Req) ||
            !WaitPblSblFrameOnChan_Locked(chan, [activeEcuId](uint32_t, const uint8_t* d){
                return d[0] == activeEcuId && d[1] == 0xD4;
            }, rsp, rspCid, 1500, seen)) {
            outErr = "ECM 0xD4 yazma tamponu başlatma yanıtı alınamadı.";
            continue;
        }

        bool txFail = false;
        for (size_t seq = 0; seq < 37U; seq++) {
            uint8_t fr[8] = { (uint8_t)(0x80U + seq), 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
            size_t off = seq * 7U;
            size_t n = (256U - off < 7U) ? (256U - off) : 7U;
            memcpy(&fr[1], &page256[off], n);
            if (!TxPblSblDiag_Locked(chan, proto, fr)) {
                txFail = true;
                break;
            }
        }
        if (txFail) {
            outErr = "ECM 0xD4 CAN veri akışı gönderim hatası.";
            continue;
        }
        if (!WaitPblSblFrameOnChan_Locked(chan, [activeEcuId](uint32_t, const uint8_t* d){
                return d[0] == activeEcuId && d[1] == 0xD5;
            }, rsp, rspCid, 2000, seen)) {
            outErr = "ECM 0xD5 yazma tamponu CRC yanıtı alınamadı.";
            continue;
        }
        if (rsp[2] == 0x00) {
            staged = true;
        } else {
            char eb[96];
            sprintf(eb, "ECM 0xD5 tampon CRC/sıra hatası (st=%u @0x%06X).", (unsigned)rsp[2], pageAddr);
            outErr = eb;
        }
    }
    if (!staged) return false;

    const uint8_t deReq[8] = {
        activeEcuId, 0xDE, drvMode,
        (uint8_t)((pageAddr >> 16) & 0xFF), (uint8_t)((pageAddr >> 8) & 0xFF), (uint8_t)(pageAddr & 0xFF),
        0, 0
    };
    DrainRxBufferOnChannel_Locked(chan);
    if (!TxPblSblDiag_Locked(chan, proto, deReq) ||
        !WaitPblSblFrameOnChan_Locked(chan, [activeEcuId](uint32_t, const uint8_t* d){
            return d[0] == activeEcuId && d[1] == 0xDF;
        }, rsp, rspCid, 3000, seen)) {
        char eb[96];
        sprintf(eb, "ECM 0xDE Flash yazma yanıtı zaman aşımı (@0x%06X).", pageAddr);
        outErr = eb;
        return false;
    }
    if (rsp[2] != 0x00) {
        char eb[112];
        sprintf(eb, "ECM 0xDF Flash yazma hatası (status=%u, words=%u @0x%06X).",
                (unsigned)rsp[2], (unsigned)rsp[3], pageAddr);
        outErr = eb;
        return false;
    }
    return true;
}

static bool EcmEraseAndProgramSector_Locked(unsigned long chan,
                                            unsigned long proto,
                                            uint8_t activeEcuId,
                                            uint8_t drvMode,
                                            uint32_t secAddr,
                                            uint32_t secSize,
                                            const uint8_t* targetSecData,
                                            int pctStart,
                                            int pctEnd,
                                            std::string& outErr) {
    if (secAddr < 0x00040000U || (uint64_t)secAddr + secSize > 0x00200000ULL) {
        outErr = "BOOT_LOCKED: 0x000000..0x03FFFF (BOOT+CBOOT) bölgesi silinemez/yazılamaz!";
        return false;
    }

    uint8_t rsp[8] = {0};
    uint32_t rspCid = 0;
    std::string seen;
    const uint8_t f8Req[8] = {
        activeEcuId, 0xF8, drvMode,
        (uint8_t)((secAddr >> 16) & 0xFF), (uint8_t)((secAddr >> 8) & 0xFF), (uint8_t)(secAddr & 0xFF),
        0, 0
    };
    DrainRxBufferOnChannel_Locked(chan);
    if (!TxPblSblDiag_Locked(chan, proto, f8Req) ||
        !WaitPblSblFrameOnChan_Locked(chan, [activeEcuId](uint32_t, const uint8_t* d){
            return d[0] == activeEcuId && d[1] == 0xF9;
        }, rsp, rspCid, 7000, seen)) {
        char eb[96];
        sprintf(eb, "ECM 0xF8 sektör silme zaman aşımı (@0x%06X).", secAddr);
        outErr = eb;
        return false;
    }
    if (rsp[2] != 0x00) {
        uint32_t stWord = ReadBe32At(&rsp[4]);
        char eb[128];
        sprintf(eb, "ECM 0xF9 sektör silme hatası (@0x%06X: status=%u, sr=0x%08X).",
                secAddr, (unsigned)rsp[2], stWord);
        outErr = eb;
        return false;
    }

    uint32_t totalPages = secSize / 256U;
    uint32_t writtenPages = 0;
    for (uint32_t p = 0; p < totalPages; p++) {
        const uint8_t* pagePtr = targetSecData + p * 256U;
        bool allFF = true;
        for (size_t k = 0; k < 256U; k++) {
            if (pagePtr[k] != 0xFFU) { allFF = false; break; }
        }
        if (allFF) continue;
        if (!EcmStageAndProgram256_Locked(chan, proto, activeEcuId, drvMode, secAddr + p * 256U, pagePtr, outErr)) {
            return false;
        }
        writtenPages++;
        if ((writtenPages % 16U) == 0) {
            int pct = pctStart + (int)(((p + 1U) * (uint32_t)(pctEnd - pctStart)) / totalPages);
            AppendSblJobLog("", pct, "ECM Flash Yazılıyor");
        }
    }

    // Independent host read-back CRC16 + byte-for-byte verification
    std::vector<uint8_t> verifyBuf;
    int vBlks = 0;
    if (!EcmSblReadLinear_Locked(chan, proto, activeEcuId, secAddr, secSize, verifyBuf, pctEnd, pctEnd, vBlks, outErr)) {
        outErr = "ECM yazma sonrası doğrulama okuması başarısız: " + outErr;
        return false;
    }
    if (verifyBuf.size() != secSize || memcmp(verifyBuf.data(), targetSecData, secSize) != 0) {
        char eb[112];
        sprintf(eb, "ECM yazma sonrası birebir doğrulama UYUŞMAZLIĞI (@0x%06X..0x%06X)!", secAddr, secAddr + secSize - 1U);
        outErr = eb;
        return false;
    }
    return true;
}

static bool EcmExecuteWrite_Locked(const SblEcuTargetSpec& spec,
                                   const std::string& memKind,
                                   const std::vector<uint8_t>& uploadedData,
                                   const std::string& fileName,
                                   bool allowUnmeasuredVoltage,
                                   const std::string& fastRefRelPath,
                                   std::string& outResultJson,
                                   std::string& outErrCode,
                                   std::string& outErr) {
    outErr.clear();
    outErrCode.clear();
    outResultJson = "null";

    if (memKind != "flash" && memKind != "cal") {
        outErrCode = "READ_ONLY_ECU";
        outErr = "ECM (EDC16C34) OBD yazma yalnızca 'flash' (2.0 MB) veya 'cal' (256 KB) için desteklenir.";
        return false;
    }
    if (!g_vci.isConnected || g_vci.isSimulator || !g_vci.channelHsCan) {
        outErr = "Araç veya J2534 donanımı bağlı değil.";
        return false;
    }

    double volt = ReadHardwareBatteryVoltage_Locked();
    if (volt > 0.0 && volt < 12.2) {
        outErrCode = "VOLTAGE_SAFETY_LOCK";
        std::ostringstream vs;
        vs << "VOLTAGE_SAFETY_LOCK: Ölçülen akü voltajı " << std::fixed << std::setprecision(1) << volt << "V (< 12.2V).";
        outErr = vs.str();
        return false;
    }
    if (volt <= 0.0 && !allowUnmeasuredVoltage) {
        outErrCode = "VOLTAGE_UNMEASURED";
        outErr = "Adaptör Pin-16 akü voltajı ölçemedi (0.0V). Harici şarj cihazı / dolu akü (>= 12.5V) onayı gereklidir.";
        return false;
    }

    std::string dryJson;
    if (!ValidateSblDryRunImage("ecm_hs", memKind, uploadedData, fileName, dryJson)) {
        outErrCode = GetJsonString(dryJson, "errorCode");
        outErr = GetJsonString(dryJson, "error");
        if (outErr.empty()) outErr = "Yüklenen ECM imajı ön doğrulamayı geçemedi.";
        return false;
    }

    std::string backupDir = GetExeDir() + "\\backups\\ecu_sbl_backups";
    if (!EnsureDirectoryRecursive(backupDir)) {
        outErr = "Yedek klasörü oluşturulamadı: " + backupDir;
        return false;
    }

    unsigned long chan = g_vci.channelHsCan;
    unsigned long proto = g_vci.hsProtocol;
    MultiBusSblCleanupGuard cleanupGuard(chan, proto, spec.ecuId);
    SblOpenSessionInfo info;
    uint8_t activeId = spec.ecuId;
    if (!EcmSblSessionOpen_Locked(spec, cleanupGuard, info, activeId, 4, 16, outErr)) {
        cleanupGuard.Cleanup();
        return false;
    }

    EcmCfiGeometry geo;
    if (!EcmQueryCfiAndGeometry_Locked(chan, proto, activeId, geo, outErr) || !geo.valid) {
        cleanupGuard.Cleanup();
        return false;
    }
    AppendSblJobLog("[CFI-OK] " + geo.chipSummary, 20, "CFI Doğrulandı");

    // Read live ECU signature & Bosch checksum blocks (< 0.4s) to verify family compatibility
    std::vector<uint8_t> liveCodeHdr, liveCodeEnd, liveCalHdr, liveCalEnd;
    int db = 0;
    if (!EcmSblReadLinear_Locked(chan, proto, activeId, 0x00040000U, 512U, liveCodeHdr, 20, 21, db, outErr) ||
        !EcmSblReadLinear_Locked(chan, proto, activeId, 0x000FFE00U, 512U, liveCodeEnd, 21, 22, db, outErr) ||
        !EcmSblReadLinear_Locked(chan, proto, activeId, 0x001C0000U, 512U, liveCalHdr,  22, 23, db, outErr) ||
        !EcmSblReadLinear_Locked(chan, proto, activeId, 0x001FDE00U, 512U, liveCalEnd,  23, 24, db, outErr)) {
        cleanupGuard.Cleanup();
        return false;
    }
    uint32_t liveCodeCks = ReadBe32At(&liveCodeEnd[0x17C]); // 0x0FFF7C
    uint32_t liveCalCks  = ReadBe32At(&liveCalEnd[0x178]);  // 0x1FDF78
    {
        char lmsg[160];
        sprintf(lmsg, "[CANLI-ECU] Mevcut ECM Checksum: CodeCS=0x%08X · CalCS=0x%08X", liveCodeCks, liveCalCks);
        AppendSblJobLog(lmsg, 24, "Mevcut ECU Kimlik");
    }

    // Verify uploaded image belongs to the exact same Bosch software family (1037503149P403850_ @ +0x10)
    const uint8_t* upCalHdr = (memKind == "cal") ? &uploadedData[0] : &uploadedData[0x001C0000U];
    if (memcmp(&liveCalHdr[0x10], &upCalHdr[0x10], 10) != 0) {
        outErrCode = "SW_FAMILY_MISMATCH";
        outErr = "SW_FAMILY_MISMATCH: Canlı ECM yazılım ailesi (1037...) ile yüklenen dosya uyuşmuyor; yazma durduruldu!";
        cleanupGuard.Cleanup();
        return false;
    }

    uint32_t scopeStart = (memKind == "cal") ? 0x001C0000U : 0x00040000U;
    uint32_t scopeEnd   = 0x00200000U;

    // Optional fast disk reference (accepted ONLY if its live Code/Cal headers & checksums match the live ECU!)
    std::vector<uint8_t> fastRef;
    bool fastRefVerified = false;
    std::string fastRefNorm;
    if (!fastRefRelPath.empty()) {
        std::string fullRefPath, pErr, rErr;
        if (ValidateBackupRelPath(fastRefRelPath, fastRefNorm, fullRefPath, pErr) &&
            ReadBinaryFileExact(fullRefPath, 4194304, fastRef, rErr) &&
            fastRef.size() == 2097152U) {
            if (memcmp(&fastRef[0x040004], &liveCodeHdr[4], 508) == 0 &&
                memcmp(&fastRef[0x0FFE00], liveCodeEnd.data(), 512) == 0 &&
                memcmp(&fastRef[0x1C0000], liveCalHdr.data(),  512) == 0 &&
                memcmp(&fastRef[0x1FDE00], liveCalEnd.data(),  512) == 0) {
                fastRefVerified = true;
                AppendSblJobLog("[HIZLI-REF] Disk referansı canlı ECM Checksum ile %100 eşleşti: " + fastRefNorm, 26, "Hızlı Referans");
            } else {
                AppendSblJobLog("[BİLGİ] Disk referansı canlı ECM ile farklı sürümde; tüm aday sektörler doğrudan canlı ECM'den okunacak.", 26, "Canlı Okuma");
            }
        }
    }

    struct TouchedEcmSector {
        uint32_t addr;
        uint32_t size;
        size_t diffBytes;
        std::vector<uint8_t> liveOrig;
        std::vector<uint8_t> targetBytes;
    };
    std::vector<TouchedEcmSector> plan;
    std::vector<EcmFlashSectorSpan> candidateSpans;
    for (size_t i = 0; i < geo.sectors.size(); i++) {
        uint32_t sa = geo.sectors[i].addr;
        uint32_t sz = geo.sectors[i].size;
        if (sa + sz <= scopeStart || sa >= scopeEnd) continue;
        if (sa < 0x00040000U) continue; // BOOT+CBOOT always locked!
        const uint8_t* upPtr = (memKind == "cal") ? &uploadedData[sa - 0x001C0000U] : &uploadedData[sa];
        bool forceCheck04 = (sa == 0x00040000U && memcmp(liveCodeHdr.data(), upPtr, 512) != 0);
        if (fastRefVerified && !forceCheck04 && memcmp(&fastRef[sa], upPtr, sz) == 0) {
            continue; // Unchanged sector!
        }
        candidateSpans.push_back(geo.sectors[i]);
    }

    std::vector<uint8_t> beforeFull = fastRefVerified ? fastRef : std::vector<uint8_t>();
    for (size_t i = 0; i < candidateSpans.size(); i++) {
        uint32_t sa = candidateSpans[i].addr;
        uint32_t sz = candidateSpans[i].size;
        int p0 = 26 + (int)((i * 26U) / (candidateSpans.empty() ? 1U : candidateSpans.size()));
        int p1 = 26 + (int)(((i + 1U) * 26U) / (candidateSpans.empty() ? 1U : candidateSpans.size()));
        std::vector<uint8_t> liveSec;
        int blks = 0;
        if (!EcmSblReadLinear_Locked(chan, proto, activeId, sa, sz, liveSec, p0, p1, blks, outErr)) {
            cleanupGuard.Cleanup();
            return false;
        }
        if (beforeFull.size() == 2097152U) {
            memcpy(&beforeFull[sa], liveSec.data(), sz);
        }
        const uint8_t* upPtr = (memKind == "cal") ? &uploadedData[sa - 0x001C0000U] : &uploadedData[sa];
        size_t diffs = 0;
        for (uint32_t k = 0; k < sz; k++) {
            if (liveSec[k] != upPtr[k]) diffs++;
        }
        if (diffs > 0) {
            TouchedEcmSector ts;
            ts.addr = sa;
            ts.size = sz;
            ts.diffBytes = diffs;
            ts.liveOrig = std::move(liveSec);
            ts.targetBytes.assign(upPtr, upPtr + sz);
            plan.push_back(std::move(ts));
        }
    }

    // Save mandatory live pre-write backup of touched sectors (or full 2MB reconstructed image when fastRef matched)
    std::string tsStr = MakeTimestampString();
    char nodeHex[8]; sprintf(nodeHex, "0x%02X", activeId);
    std::string beforeName, beforeRel;
    if (beforeFull.size() == 2097152U) {
        beforeName = "ECM_EDC16_" + std::string(nodeHex) + "_" + info.hwNo + "_FLASH_" + tsStr + "_BEFORE.bin";
        if (!SaveBinaryFileExact(backupDir + "\\" + beforeName, beforeFull, outErr)) {
            cleanupGuard.Cleanup();
            return false;
        }
        beforeRel = "ecu_sbl_backups/" + beforeName;
    } else if (!plan.empty()) {
        // Save concatenated touched live sectors backup if no full fastRef was used
        std::vector<uint8_t> secBundle;
        for (size_t i = 0; i < plan.size(); i++) {
            uint8_t hdr[8] = {
                (uint8_t)(plan[i].addr >> 24), (uint8_t)(plan[i].addr >> 16), (uint8_t)(plan[i].addr >> 8), (uint8_t)(plan[i].addr),
                (uint8_t)(plan[i].size >> 24), (uint8_t)(plan[i].size >> 16), (uint8_t)(plan[i].size >> 8), (uint8_t)(plan[i].size)
            };
            secBundle.insert(secBundle.end(), hdr, hdr + 8);
            secBundle.insert(secBundle.end(), plan[i].liveOrig.begin(), plan[i].liveOrig.end());
        }
        beforeName = "ECM_EDC16_" + std::string(nodeHex) + "_" + info.hwNo + "_SECTORS_" + tsStr + "_BEFORE.bin";
        if (!SaveBinaryFileExact(backupDir + "\\" + beforeName, secBundle, outErr)) {
            cleanupGuard.Cleanup();
            return false;
        }
        beforeRel = "ecu_sbl_backups/" + beforeName;
    }

    if (plan.empty()) {
        AppendSblJobLog("[ATLANDI] Canlı ECM Flash içeriği yüklenen dosya ile zaten %100 aynı (0 sektör değişti).", 96, "Değişiklik Yok");
        cleanupGuard.Cleanup();
        std::ostringstream ss;
        ss << "{\"success\":true,\"target\":\"ecm_hs\",\"memKind\":\"" << memKind
           << "\",\"hwNo\":\"" << info.hwNo << "\",\"chip\":\"MPC562_EDC16C34\""
           << ",\"cfi\":\"" << EscapeJson(geo.chipSummary) << "\""
           << ",\"changedSectors\":0,\"changedBytes\":0,\"bootLockedBytes\":262144"
           << ",\"message\":\"Canlı ECM yazılımı hedef dosya ile zaten birebir aynı; silme/yazma yapılmadı.\"}";
        outResultJson = ss.str();
        AppendSblJobLog("[TAMAM] ECM doğrulandı (0 değişiklik).", 100, "Tamamlandı");
        return true;
    }

    size_t totalDiffBytes = 0;
    for (size_t i = 0; i < plan.size(); i++) totalDiffBytes += plan[i].diffBytes;
    {
        char pmsg[192];
        sprintf(pmsg, "[PLAN-ECM] %u sektör değişecek (%u bayt fark) · BOOT+CBOOT (0x000000..0x03FFFF) %%100 KİLİTLİ · Yedek: %s",
                (unsigned)plan.size(), (unsigned)totalDiffBytes, beforeName.c_str());
        AppendSblJobLog(pmsg, 54, "ECM Yazma Planı");
    }

    size_t writtenCount = 0;
    bool writeFailed = false;
    std::string failReason;
    for (size_t i = 0; i < plan.size(); i++) {
        int p0 = 55 + (int)((i * 38U) / plan.size());
        int p1 = 55 + (int)(((i + 1U) * 38U) / plan.size());
        char smsg[160];
        sprintf(smsg, "[YAZMA-ECM %u/%u] Sektör 0x%06X..0x%06X (%u KB, %u B fark) siliniyor ve yazılıyor...",
                (unsigned)(i + 1U), (unsigned)plan.size(), plan[i].addr, plan[i].addr + plan[i].size - 1U,
                (unsigned)(plan[i].size / 1024U), (unsigned)plan[i].diffBytes);
        AppendSblJobLog(smsg, p0, "ECM Sektör Yazma");

        if (!EcmEraseAndProgramSector_Locked(chan, proto, activeId, geo.drvMode,
                                             plan[i].addr, plan[i].size, plan[i].targetBytes.data(),
                                             p0, p1, failReason)) {
            writeFailed = true;
            writtenCount = i + 1U;
            break;
        }
        writtenCount = i + 1U;
        char okmsg[128];
        sprintf(okmsg, "[DOĞRULANDI %u/%u] Sektör 0x%06X CRC16 + birebir okuma OK!",
                (unsigned)(i + 1U), (unsigned)plan.size(), plan[i].addr);
        AppendSblJobLog(okmsg, p1, "Sektör Doğrulandı");
    }

    if (writeFailed) {
        AppendSblJobLog("[ROLLBACK] Yazma hatası (" + failReason + ")! Dokunulan sektörler canlı yedekten geri yükleniyor...", 93, "Otomatik Rollback");
        bool rbAllOk = true;
        for (size_t j = 0; j < writtenCount; j++) {
            std::string rbErr;
            if (!EcmEraseAndProgramSector_Locked(chan, proto, activeId, geo.drvMode,
                                                 plan[j].addr, plan[j].size, plan[j].liveOrig.data(),
                                                 93, 96, rbErr)) {
                rbAllOk = false;
                AppendSblJobLog("[ROLLBACK-HATA] 0x" + ([&](){ char b[12]; sprintf(b, "%06X", plan[j].addr); return std::string(b); })() + ": " + rbErr, 96, "Rollback Hatası");
            }
        }
        cleanupGuard.Cleanup();
        outErrCode = "WRITE_FAILED";
        outErr = failReason + (rbAllOk ? " (Canlı ön yedekten otomatik Rollback %100 başarılı oldu!)" : " (Rollback kısmen başarısız oldu!)");
        return false;
    }

    // Final live Bosch checksum block sanity read
    std::vector<uint8_t> postCodeEnd, postCalEnd;
    EcmSblReadLinear_Locked(chan, proto, activeId, 0x000FFE00U, 512U, postCodeEnd, 95, 96, db, outErr);
    EcmSblReadLinear_Locked(chan, proto, activeId, 0x001FDE00U, 512U, postCalEnd,  96, 97, db, outErr);
    uint32_t postCodeCks = (postCodeEnd.size() == 512U) ? ReadBe32At(&postCodeEnd[0x17C]) : 0;
    uint32_t postCalCks  = (postCalEnd.size()  == 512U) ? ReadBe32At(&postCalEnd[0x178])  : 0;

    AppendSblJobLog("[ÇIKIŞ] ECM normal çalışma moduna döndürülüyor...", 98, "ECU Reset");
    cleanupGuard.Cleanup();

    char cksHex[96];
    sprintf(cksHex, "CodeCS=0x%08X · CalCS=0x%08X", postCodeCks, postCalCks);
    std::string upSha = Sha256Hex(uploadedData.data(), uploadedData.size());
    std::ostringstream ss;
    ss << "{\"success\":true,\"target\":\"ecm_hs\",\"memKind\":\"" << memKind
       << "\",\"hwNo\":\"" << info.hwNo << "\",\"chip\":\"MPC562_EDC16C34\""
       << ",\"cfi\":\"" << EscapeJson(geo.chipSummary) << "\""
       << ",\"changedSectors\":" << plan.size()
       << ",\"changedBytes\":" << totalDiffBytes
       << ",\"bootLockedBytes\":262144"
       << ",\"beforeRelPath\":\"" << EscapeJson(beforeRel) << "\""
       << ",\"targetSha256\":\"" << upSha << "\""
       << ",\"postChecksums\":\"" << cksHex << "\""
       << ",\"message\":\"ECM (Bosch EDC16C34) OBD yazma ve birebir CRC16 doğrulama tamamlandı (" << plan.size() << " sektör, " << cksHex << ").\"}";
    outResultJson = ss.str();
    AppendSblJobLog("[TAMAM] ECM OBD yazma %100 doğrulandı (" + std::to_string(plan.size()) + " sektör · " + std::string(cksHex) + ").", 100, "Tamamlandı");
    return true;
}

static bool SblExecuteWrite_Locked(const SblEcuTargetSpec& spec,
                                   const std::string& memKind,
                                   const std::vector<uint8_t>& pinBytes,
                                   const std::vector<uint8_t>& uploadedData,
                                   const std::string& fileName,
                                   bool allowUnmeasuredVoltage,
                                   bool autoFixChecksums,
                                   const std::string& fastRefRelPath,
                                   std::string& outResultJson,
                                   std::string& outErrCode,
                                   std::string& outErr) {
    outErr.clear();
    outErrCode.clear();
    outResultJson = "null";

    if (spec.key == "ecm_hs") {
        return EcmExecuteWrite_Locked(spec, memKind, uploadedData, fileName, allowUnmeasuredVoltage,
                                      fastRefRelPath, outResultJson, outErrCode, outErr);
    }

    bool isFlash = (memKind == "flash");
    if (!g_vci.isConnected || g_vci.isSimulator || !g_vci.channelHsCan) {
        outErr = "Araç veya J2534 donanımı bağlı değil.";
        return false;
    }
    if (spec.useMsCan && (!g_vci.hasMsCan || !g_vci.channelMsCan)) {
        outErr = "MS-CAN (125 kbps, Pin 3/11) kanalı bu adaptörde aktif değil.";
        return false;
    }
    if (spec.needsPin && pinBytes.size() != 6) {
        outErrCode = "SECURITY_ACCESS_DENIED";
        outErr = "CEM 0x50 için geçerli 6-byte (12 hex) PIN kodu girilmelidir.";
        return false;
    }

    double volt = ReadHardwareBatteryVoltage_Locked();
    if (volt > 0.0 && volt < 12.2) {
        outErrCode = "VOLTAGE_SAFETY_LOCK";
        std::ostringstream vs;
        vs << "VOLTAGE_SAFETY_LOCK: Ölçülen akü voltajı " << std::fixed << std::setprecision(1) << volt << "V (< 12.2V).";
        outErr = vs.str();
        return false;
    }
    if (volt <= 0.0 && !allowUnmeasuredVoltage) {
        outErrCode = "VOLTAGE_UNMEASURED";
        outErr = "Adaptör Pin-16 akü voltajı ölçemedi (0.0V). Harici şarj cihazı (>= 12.5V) onayı gereklidir.";
        return false;
    }

    std::string dryJson;
    if (!ValidateSblDryRunImage(spec.key, memKind, uploadedData, fileName, dryJson)) {
        std::string dryCode = GetJsonString(dryJson, "errorCode");
        if (!(autoFixChecksums && dryCode == "CHECKSUM_MISMATCH")) {
            outErrCode = dryCode;
            outErr = GetJsonString(dryJson, "error");
            if (outErr.empty()) outErr = "Yüklenen dosya ön doğrulamayı geçemedi.";
            return false;
        }
    }

    std::string backupDir = GetExeDir() + "\\backups\\ecu_sbl_backups";
    if (!EnsureDirectoryRecursive(backupDir)) {
        outErr = "Yedek klasörü oluşturulamadı: " + backupDir;
        return false;
    }

    unsigned long chan = spec.useMsCan ? g_vci.channelMsCan : g_vci.channelHsCan;
    unsigned long proto = spec.useMsCan ? g_vci.msProtocol : g_vci.hsProtocol;
    uint8_t ecuId = spec.ecuId;

    MultiBusSblCleanupGuard cleanupGuard(chan, proto, ecuId);
    SblOpenSessionInfo info;
    if (!SblSessionOpen_Locked(spec, pinBytes, true, isFlash, cleanupGuard, info, 5, 25, outErr)) {
        cleanupGuard.Cleanup();
        return false;
    }

    if (isFlash && !info.chip.allowFlashWrite) {
        outErr = "Bu MCU (" + info.chip.name + ") için SBL Flash yazma güvenlik gereği kilitlidir; ECU belleğine dokunulmadan çıkılıyor.";
        cleanupGuard.Cleanup();
        return false;
    }
    size_t liveExpected = isFlash ? info.chip.flashTotalSize : info.chip.eepromTotalSize;
    if (uploadedData.size() != liveExpected) {
        outErr = "Canlı MCU (" + info.chip.name + " · HW=" + info.hwNo + ") boyutu " +
                 std::to_string(liveExpected) + " bayt iken yüklenen dosya " +
                 std::to_string(uploadedData.size()) + " bayt! Okuma/yazma durduruldu.";
        cleanupGuard.Cleanup();
        return false;
    }

    std::vector<uint8_t> origData;
    int pageCount = 0;
    std::string ts = MakeTimestampString();
    std::string memUpper = isFlash ? "FLASH" : "EEPROM";
    std::string beforeName;
    std::string beforePath;
    std::string beforeRelJson;
    std::string beforeSha;
    bool usingFastRef = !fastRefRelPath.empty();

    if (usingFastRef) {
        std::string normRel, fullRefPath, pathErr, rdErr;
        if (!ValidateBackupRelPath(fastRefRelPath, normRel, fullRefPath, pathErr) ||
            !ReadBinaryFileExact(fullRefPath, 4194304, origData, rdErr) ||
            origData.size() != liveExpected) {
            outErr = "Hızlı yazma referans dosyası geçersiz veya boyut uyuşmuyor: " +
                     (!pathErr.empty() ? pathErr : (!rdErr.empty() ? rdErr : fastRefRelPath));
            cleanupGuard.Cleanup();
            return false;
        }
        beforeName = normRel;
        beforePath = fullRefPath;
        beforeRelJson = normRel;
        beforeSha = Sha256Hex(origData.data(), origData.size());
        AppendSblJobLog("[HIZLI-YEDEK] Disk referansı kullanılıyor: " + normRel + " (SHA256: " + beforeSha.substr(0, 12) + "...)", 55, "Hızlı Referans");
    } else {
        AppendSblJobLog("[YEDEK] Yazma öncesi mevcut ECU " + std::string(isFlash ? "Flash" : "EEPROM") + " belleği okunuyor...", 28, "Ön Yedek Okuma");
        if (!SblReadMemory_Locked(chan, proto, ecuId, info.chip, isFlash, origData, 28, 60, pageCount, outErr)) {
            cleanupGuard.Cleanup();
            return false;
        }

        beforeName = spec.fileTag + "_" + info.hwNo + "_" + memUpper + "_" + ts + "_BEFORE.bin";
        beforePath = backupDir + "\\" + beforeName;
        beforeRelJson = "ecu_sbl_backups/" + beforeName;
        if (!SaveBinaryFileExact(beforePath, origData, outErr)) {
            cleanupGuard.Cleanup();
            return false;
        }
        beforeSha = Sha256Hex(origData.data(), origData.size());
        AppendSblJobLog("[YEDEK] Zorunlu ön yedek kaydedildi: " + beforeName + " (SHA256: " + beforeSha.substr(0, 12) + "...)", 62, "Diff Hesaplama");
    }

    std::vector<uint8_t> writeSource = uploadedData;
    if (autoFixChecksums) {
        SblChecksumReport cksRep;
        std::vector<std::string> fixActions;
        if (ApplyVerifiedSblChecksums(spec.key, isFlash, writeSource, &origData, cksRep, fixActions)) {
            for (size_t i = 0; i < fixActions.size(); i++) {
                AppendSblJobLog("[CHECKSUM-FIX] " + fixActions[i], 62, "Checksum Doğrulama");
            }
        }
    }

    std::string recheckJson;
    if (!ValidateSblDryRunImage(spec.key, memKind, writeSource, fileName, recheckJson)) {
        outErrCode = GetJsonString(recheckJson, "errorCode");
        outErr = GetJsonString(recheckJson, "error");
        if (outErrCode == "CHECKSUM_MISMATCH") {
            outErr = "*_BEFORE.bin üzerinde kendini doğrulayamadığı için checksum düzeltilemedi ve yazma iptal edildi: " + outErr;
        }
        if (outErr.empty()) outErr = "Yüklenen dosya son doğrulamayı geçemedi.";
        cleanupGuard.Cleanup();
        return false;
    }

    std::vector<uint8_t> effectiveTarget;
    std::vector<SblChangedSector> changedSectors;
    size_t pblDiffBytes = 0;
    if (!PlanSblDiffWrite(info.chip, isFlash, origData, writeSource, effectiveTarget, changedSectors, pblDiffBytes, outErr)) {
        cleanupGuard.Cleanup();
        return false;
    }

    if (pblDiffBytes > 0) {
        AppendSblJobLog("[KORUMA] Son 2 KB PBL/vektör alanında " + std::to_string(pblDiffBytes) +
                        " bayt fark algılandı ve mevcut ECU içeriğiyle korundu!", 63, "PBL Koruma");
    }

    if (changedSectors.empty()) {
        AppendSblJobLog("[NO-OP] Seçili dosya mevcut ECU belleği ile %100 aynı; silme/yazma yapılmadı.", 95, "Temiz Çıkış");
        cleanupGuard.Cleanup();
        std::ostringstream ss;
        ss << "{\"success\":true,\"noOp\":true,\"target\":\"" << EscapeJson(spec.key)
           << "\",\"memKind\":\"" << memKind
           << "\",\"hwNo\":\"" << info.hwNo
           << "\",\"chip\":\"" << EscapeJson(info.chip.name)
           << "\",\"partId\":\"" << ([&](){ char b[12]; sprintf(b, "0x%04X", info.partId); return std::string(b); })()
           << "\",\"changedSectors\":0,\"wordsProgrammed\":0,\"pblProtectedBytes\":" << pblDiffBytes
           << ",\"beforeSha256\":\"" << beforeSha << "\",\"afterSha256\":\"" << beforeSha
           << "\",\"beforeRelPath\":\"" << EscapeJson(beforeRelJson)
           << "\",\"message\":\"Seçili dosya mevcut ECU belleği ile birebir aynı; yazma gerekmedi.\"}";
        outResultJson = ss.str();
        return true;
    }

    const uint8_t memType = isFlash ? 0x00 : 0x01;
    const uint16_t verifyChunkSize = isFlash ? 2048 : 1024;
    size_t expectedTotal = 0;
    std::vector<SblMemRegion> regions = GetChipRegions(info.chip, isFlash, expectedTotal);

    if (usingFastRef) {
        AppendSblJobLog("[HIZLI-KONTROL] Yalnızca değişecek " + std::to_string(changedSectors.size()) +
                        " sektör + son 2 KB PBL canlı ECU ile doğrulanıyor...", 60, "Canlı Sektör Kontrolü");
        size_t flatOff = 0;
        for (size_t r = 0; r < regions.size(); r++) {
            const SblMemRegion& reg = regions[r];
            for (int p = 0; p < reg.pageCount; p++) {
                uint8_t pageNum = (uint8_t)(reg.pageStart + p);
                for (uint16_t off = 0; off < reg.pageSize; off += verifyChunkSize) {
                    size_t cStart = flatOff + off;
                    size_t cEnd = cStart + verifyChunkSize;
                    bool isPblChunk = (isFlash && cEnd >= expectedTotal);
                    bool touched = isPblChunk;
                    if (!touched) {
                        for (size_t s = 0; s < changedSectors.size(); s++) {
                            size_t sStart = changedSectors[s].flatOffset;
                            size_t sEnd = sStart + changedSectors[s].size;
                            if (sStart < cEnd && sEnd > cStart) { touched = true; break; }
                        }
                    }
                    if (touched) {
                        std::vector<uint8_t> rb;
                        std::string chkErr;
                        if (!SblReadChunk_Locked(chan, proto, ecuId, memType, pageNum, (uint16_t)(reg.addrStart + off), verifyChunkSize, rb, chkErr)) {
                            outErr = "Hızlı yazma canlı sektör kontrolü başarısız: " + chkErr;
                            cleanupGuard.Cleanup();
                            return false;
                        }
                        if (memcmp(rb.data(), &origData[cStart], verifyChunkSize) != 0) {
                            char mb[256];
                            snprintf(mb, sizeof(mb),
                                     "Hızlı yazma referansı canlı ECU ile uyuşmuyor (page=0x%02X @0x%04X) — tam ön yedek ile yazın.",
                                     pageNum, (unsigned)(reg.addrStart + off));
                            outErr = mb;
                            cleanupGuard.Cleanup();
                            return false;
                        }
                    }
                }
                flatOff += reg.pageSize;
            }
        }
        AppendSblJobLog("[HIZLI-KONTROL] Tüm hedef sektörler ve 2 KB PBL canlı ECU ile %100 eşleşti!", 64, "Diff Hazır");
    }

    AppendSblJobLog("[PLAN] Toplam " + std::to_string(changedSectors.size()) + " değişen " +
                    std::string(isFlash ? "1 KB Flash" : "4 B EEPROM") + " sektörü güncellenecek.", 65, "Yazma Başlıyor");

    auto programAndVerify = [&](const std::vector<uint8_t>& targetBuf,
                                size_t sectorLimit,
                                size_t& outSectorsTouched,
                                int& outWordsWritten,
                                std::vector<uint8_t>& outFullSnapshot,
                                std::string& stageErr) -> bool {
        stageErr.clear();
        outSectorsTouched = 0;
        outWordsWritten = 0;
        outFullSnapshot = origData;
        size_t limit = (sectorLimit < changedSectors.size()) ? sectorLimit : changedSectors.size();

        for (size_t s = 0; s < limit; s++) {
            const SblChangedSector& sec = changedSectors[s];
            uint8_t rsp[8] = {0};
            uint32_t rspCid = 0;
            std::string seen;
            const uint8_t eraseReq[8] = {
                ecuId, 0xF8, memType, sec.pageNum,
                (uint8_t)((sec.addr >> 8) & 0xFF), (uint8_t)(sec.addr & 0xFF), 0, 0
            };
            DrainRxBufferOnChannel_Locked(chan);
            if (!TxPblSblDiag_Locked(chan, proto, eraseReq)) {
                char eb[256];
                snprintf(eb, sizeof(eb), "Sektör silme CAN gönderim hatası (0xF8 page=0x%02X @0x%04X).", sec.pageNum, sec.addr);
                stageErr = eb;
                return false;
            }
            outSectorsTouched = s + 1;
            if (!WaitPblSblFrameOnChan_Locked(chan, [ecuId](uint32_t, const uint8_t* d){ return d[0] == ecuId && d[1] == 0xF9; }, rsp, rspCid, 3500, seen)) {
                char eb[256];
                snprintf(eb, sizeof(eb), "Sektör silme zaman aşımı (0xF8 page=0x%02X @0x%04X)", sec.pageNum, sec.addr);
                stageErr = std::string(eb) + (seen.empty() ? "." : (" [" + seen + "]."));
                return false;
            }
            if (rsp[2] != 0x00) {
                char eb[256];
                snprintf(eb, sizeof(eb), "Sektör silme hatası (0xF8 page=0x%02X @0x%04X): kod 0x%02X.", sec.pageNum, sec.addr, rsp[2]);
                stageErr = eb;
                return false;
            }

            for (uint16_t off = 0; off < sec.size; off += 2) {
                uint8_t b0 = targetBuf[sec.flatOffset + off];
                uint8_t b1 = targetBuf[sec.flatOffset + off + 1];
                if (b0 == 0xFF && b1 == 0xFF) continue;
                uint16_t wordAddr = (uint16_t)(sec.addr + off);
                const uint8_t progReq[8] = {
                    ecuId, 0xDA, memType, sec.pageNum,
                    (uint8_t)((wordAddr >> 8) & 0xFF), (uint8_t)(wordAddr & 0xFF), b0, b1
                };
                if (!TxPblSblDiag_Locked(chan, proto, progReq) ||
                    !WaitPblSblFrameOnChan_Locked(chan, [ecuId](uint32_t, const uint8_t* d){ return d[0] == ecuId && d[1] == 0xDB; }, rsp, rspCid, 1500, seen)) {
                    char eb[256];
                    snprintf(eb, sizeof(eb), "Kelime yazma zaman aşımı (0xDA page=0x%02X @0x%04X).", sec.pageNum, wordAddr);
                    stageErr = eb;
                    return false;
                }
                if (rsp[2] != 0x00) {
                    char eb[256];
                    snprintf(eb, sizeof(eb), "Kelime yazma hatası (0xDA page=0x%02X @0x%04X): kod 0x%02X.", sec.pageNum, wordAddr, rsp[2]);
                    stageErr = eb;
                    return false;
                }
                outWordsWritten++;
            }

            int pct = 65 + (int)(((s + 1) * 20) / limit);
            if (((s + 1) % 4 == 0) || (s + 1 == limit) || limit <= 8) {
                char wb[96];
                snprintf(wb, sizeof(wb), "[YAZMA] Sektör %u/%u (0x%02X:0x%04X) programlandı",
                         (unsigned)(s + 1), (unsigned)limit, sec.pageNum, sec.addr);
                AppendSblJobLog(wb, pct, "Sektör Yazılıyor");
            }
        }

        AppendSblJobLog("[DOĞRULAMA] Değişen bloklar ECU üzerinden geri okunup karşılaştırılıyor...", 88, "Geri Okuma Doğrulama");
        size_t flatOff = 0;
        for (size_t r = 0; r < regions.size(); r++) {
            const SblMemRegion& reg = regions[r];
            for (int p = 0; p < reg.pageCount; p++) {
                uint8_t pageNum = (uint8_t)(reg.pageStart + p);
                for (uint16_t off = 0; off < reg.pageSize; off += verifyChunkSize) {
                    size_t cStart = flatOff + off;
                    size_t cEnd = cStart + verifyChunkSize;
                    bool touched = false;
                    for (size_t s = 0; s < limit; s++) {
                        size_t sStart = changedSectors[s].flatOffset;
                        size_t sEnd = sStart + changedSectors[s].size;
                        if (sStart < cEnd && sEnd > cStart) { touched = true; break; }
                    }
                    if (touched) {
                        std::vector<uint8_t> rb;
                        if (!SblReadChunk_Locked(chan, proto, ecuId, memType, pageNum, (uint16_t)(reg.addrStart + off), verifyChunkSize, rb, stageErr)) {
                            return false;
                        }
                        if (memcmp(rb.data(), &targetBuf[cStart], verifyChunkSize) != 0) {
                            char vb[256];
                            snprintf(vb, sizeof(vb), "Geri okuma doğrulama uyuşmazlığı (page=0x%02X @0x%04X)!", pageNum, (unsigned)(reg.addrStart + off));
                            stageErr = vb;
                            return false;
                        }
                        memcpy(&outFullSnapshot[cStart], rb.data(), verifyChunkSize);
                    }
                }
                flatOff += reg.pageSize;
            }
        }
        return true;
    };

    size_t sectorsTouched = 0;
    int wordsProgrammed = 0;
    std::vector<uint8_t> verifiedSnapshot;
    std::string stageErr;
    if (!programAndVerify(effectiveTarget, changedSectors.size(), sectorsTouched, wordsProgrammed, verifiedSnapshot, stageErr)) {
        if (sectorsTouched == 0) {
            AppendSblJobLog("[HATA] " + stageErr + " -> Hiçbir sektör silinmeden işlem durduruldu; ECU belleği değişmedi.", 92, "Değişiklik Yok");
            cleanupGuard.Cleanup();
            outErr = stageErr + " [Hiçbir sektör silinmedi; ECU belleği değişmedi.]";
            return false;
        }
        AppendSblJobLog("[HATA] " + stageErr + " -> Etkilenen " + std::to_string(sectorsTouched) +
                        " sektör için SBL içi otomatik orijinal yedek geri yükleme (rollback) başlatılıyor...", 92, "Otomatik Geri Yükleme");
        size_t rbTouched = 0;
        int rbWords = 0;
        std::vector<uint8_t> rbSnap;
        std::string rbErr;
        bool rbOk = programAndVerify(origData, sectorsTouched, rbTouched, rbWords, rbSnap, rbErr);
        cleanupGuard.Cleanup();
        outErr = stageErr + (rbOk ? " [OTOMATİK GERİ YÜKLEME BAŞARILI: Etkilenen sektörler orijinal yedekten geri yüklendi!]"
                                  : (" [GERİ YÜKLEME HATASI: " + rbErr + " - Ön yedek: " + beforePath + "]"));
        return false;
    }

    std::string verifiedName = spec.fileTag + "_" + info.hwNo + "_" + memUpper + "_" + ts + "_VERIFIED.bin";
    std::string verifiedPath = backupDir + "\\" + verifiedName;
    std::string ioErr;
    SaveBinaryFileExact(verifiedPath, verifiedSnapshot, ioErr);
    std::string afterSha = Sha256Hex(verifiedSnapshot.data(), verifiedSnapshot.size());

    AppendSblJobLog("[ÇIKIŞ] ECU normal moda döndürülüyor (0xC8 / 0xFF 0xC8)...", 96, "ECU Reset");
    cleanupGuard.Cleanup();
    AppendSblJobLog("[TAMAM] " + std::to_string(changedSectors.size()) + " sektör (" + std::to_string(wordsProgrammed) + " kelime) yazıldı ve doğrulandı!", 100, "Tamamlandı");

    std::ostringstream ss;
    ss << "{\"success\":true,\"target\":\"" << EscapeJson(spec.key)
       << "\",\"memKind\":\"" << memKind
       << "\",\"hwNo\":\"" << info.hwNo
       << "\",\"chip\":\"" << EscapeJson(info.chip.name)
       << "\",\"partId\":\"" << ([&](){ char b[12]; sprintf(b, "0x%04X", info.partId); return std::string(b); })()
       << "\",\"voltage\":" << std::fixed << std::setprecision(1) << volt
       << ",\"changedSectors\":" << changedSectors.size()
       << ",\"wordsProgrammed\":" << wordsProgrammed
       << ",\"pblProtectedBytes\":" << pblDiffBytes
       << ",\"beforeSha256\":\"" << beforeSha
       << "\",\"afterSha256\":\"" << afterSha
       << "\",\"beforeRelPath\":\"" << EscapeJson(beforeRelJson)
       << "\",\"verifiedRelPath\":\"ecu_sbl_backups/" << EscapeJson(verifiedName)
       << "\",\"message\":\"" << EscapeJson(spec.displayName) << " " << memUpper << " başarıyla yazıldı ve geri okuma ile doğrulandı.\"}";
    outResultJson = ss.str();
    return true;
}

static bool StartSblProbeJob(const std::string& targetKey, const std::vector<uint8_t>& pinBytes, std::string& outErr) {
    SblEcuTargetSpec spec;
    if (!GetSblTargetSpec(targetKey, spec)) {
        outErr = "Geçersiz ECU hedefi: " + targetKey;
        return false;
    }
    if (g_sblBusy.exchange(true)) {
        outErr = "Zaten devam eden bir RAM-SBL işlemi var.";
        return false;
    }

    uint64_t jobId = 0;
    {
        std::lock_guard<std::mutex> lk(g_sblJobMutex);
        jobId = g_sblJob.jobId + 1;
        g_sblJob = SblJobState();
        g_sblJob.jobId = jobId;
        g_sblJob.running = true;
        g_sblJob.op = "probe";
        g_sblJob.target = targetKey;
        g_sblJob.memKind = "";
        g_sblJob.stage = "Başlatılıyor";
        g_sblJob.logs.push_back("[BAŞLAT] " + spec.displayName + " RAM-SBL canlılık testi (0xCC 0x00 0x00 salt-okunur)...");
    }

    std::thread([spec, pinBytes, jobId]() {
        struct SblBusyGuard { ~SblBusyGuard() { g_sblBusy.store(false); } } busyGuard;
        std::string err, resJson = "null";
        bool ok = false;
        {
            std::lock_guard<std::mutex> vlock(g_vciMutex);
            if (!g_vci.isConnected || g_vci.isSimulator || !g_vci.channelHsCan) {
                err = "Araç veya J2534 donanımı bağlı değil.";
            } else {
                unsigned long chan = spec.useMsCan ? g_vci.channelMsCan : g_vci.channelHsCan;
                unsigned long proto = spec.useMsCan ? g_vci.msProtocol : g_vci.hsProtocol;
                MultiBusSblCleanupGuard guard(chan, proto, spec.ecuId);
                SblOpenSessionInfo info;
                uint8_t activeEcuId = spec.ecuId;
                bool openOk = (spec.key == "ecm_hs")
                    ? EcmSblSessionOpen_Locked(spec, guard, info, activeEcuId, 10, 85, err)
                    : SblSessionOpen_Locked(spec, pinBytes, false, false, guard, info, 10, 85, err);
                std::string ecmCfiSummary, ecmRegionSummary, ecmLiveCksStr;
                uint8_t ecmDrvMode = 0;
                if (openOk && spec.key == "ecm_hs") {
                    EcmCfiGeometry geo;
                    std::string cfiErr;
                    if (EcmQueryCfiAndGeometry_Locked(chan, proto, activeEcuId, geo, cfiErr) && geo.valid) {
                        ecmCfiSummary = geo.chipSummary;
                        ecmRegionSummary = geo.regionSummary;
                        ecmDrvMode = geo.drvMode;
                        AppendSblJobLog("[CFI-OK] " + geo.chipSummary, 88, "CFI Flash Kimlik");
                    } else {
                        AppendSblJobLog("[CFI-UYARI] " + cfiErr, 88, "CFI Sorgu");
                    }
                    std::vector<uint8_t> cEnd, calEnd;
                    int dBlk = 0;
                    std::string rErr;
                    if (EcmSblReadLinear_Locked(chan, proto, activeEcuId, 0x000FFE00U, 512U, cEnd, 89, 90, dBlk, rErr) &&
                        EcmSblReadLinear_Locked(chan, proto, activeEcuId, 0x001FDE00U, 512U, calEnd, 90, 91, dBlk, rErr)) {
                        char cb[96];
                        sprintf(cb, "CodeCS=0x%08X · CalCS=0x%08X", ReadBe32At(&cEnd[0x17C]), ReadBe32At(&calEnd[0x178]));
                        ecmLiveCksStr = cb;
                        AppendSblJobLog("[CANLI-CS] " + ecmLiveCksStr, 91, "Mevcut Checksum");
                    }
                }
                if (openOk) {
                    AppendSblJobLog("[ÇIKIŞ] ECU normal moda döndürülüyor...", 92, "ECU Reset");
                    guard.Cleanup();
                    ok = true;
                    char bPart[12], bM0[8], bM1[8], bFp[8], bEp[8], bFc[8], bEc[8], bNid[8];
                    sprintf(bPart, "0x%04X", info.partId);
                    sprintf(bM0, "0x%02X", info.memsiz0);
                    sprintf(bM1, "0x%02X", info.memsiz1);
                    sprintf(bFp, "0x%02X", info.fprot);
                    sprintf(bEp, "0x%02X", info.eprot);
                    sprintf(bFc, "0x%02X", info.fclkdiv);
                    sprintf(bEc, "0x%02X", info.eclkdiv);
                    sprintf(bNid, "0x%02X", activeEcuId);
                    std::ostringstream ss;
                    ss << "{\"success\":true,\"target\":\"" << EscapeJson(spec.key)
                       << "\",\"activeEcuId\":\"" << bNid
                       << "\",\"hwNo\":\"" << info.hwNo
                       << "\",\"chip\":\"" << EscapeJson(info.chip.name)
                       << "\",\"partId\":\"" << bPart
                       << "\",\"memsiz0\":\"" << bM0 << "\",\"memsiz1\":\"" << bM1
                       << "\",\"fprot\":\"" << bFp << "\",\"eprot\":\"" << bEp
                       << "\",\"fclkdiv\":\"" << bFc << "\",\"eclkdiv\":\"" << bEc
                       << "\",\"eepromSize\":" << info.chip.eepromTotalSize
                       << ",\"flashSize\":" << info.chip.flashTotalSize
                       << ",\"allowFlashWrite\":" << (info.chip.allowFlashWrite ? "true" : "false")
                       << ",\"sblSha256\":\"" << info.sblSha256
                       << "\",\"ecmCfi\":\"" << EscapeJson(ecmCfiSummary)
                       << "\",\"ecmRegions\":\"" << EscapeJson(ecmRegionSummary)
                       << "\",\"ecmDrvMode\":" << (unsigned)ecmDrvMode
                       << ",\"ecmLiveChecksums\":\"" << EscapeJson(ecmLiveCksStr)
                       << "\",\"message\":\"" << EscapeJson(spec.displayName) << " RAM-SBL bağlantısı doğrulandı (" << info.chip.name << " · Node " << bNid << ").\"}";
                    resJson = ss.str();
                    AppendSblJobLog("[TAMAM] Probe başarılı: " + info.chip.name + " HW=" + info.hwNo + " Node=" + std::string(bNid), 100, "Tamamlandı");
                } else {
                    guard.Cleanup();
                    AppendSblJobLog("[HATA] " + err, -1, "Hata");
                }
            }
        }
        std::lock_guard<std::mutex> lk(g_sblJobMutex);
        if (g_sblJob.jobId == jobId) {
            g_sblJob.running = false;
            g_sblJob.finished = true;
            g_sblJob.ok = ok;
            if (ok) g_sblJob.progress = 100;
            g_sblJob.error = err;
            g_sblJob.resultJson = resJson;
        }
    }).detach();
    return true;
}

static bool StartSblReadJob(const std::string& targetKey, const std::string& memKind,
                            const std::vector<uint8_t>& pinBytes, std::string& outErr) {
    SblEcuTargetSpec spec;
    if (!GetSblTargetSpec(targetKey, spec)) {
        outErr = "Geçersiz ECU hedefi: " + targetKey;
        return false;
    }
    if (targetKey == "ecm_hs") {
        if (memKind == "eeprom") {
            outErr = "ECM (EDC16C34) için OBD üzerinden 95640 EEPROM okuma desteklenmez; 'Tam Flash (2.0 MB)' veya 'Hızlı Kalibrasyon (256 KB)' seçin.";
            return false;
        }
        if (memKind != "flash" && memKind != "cal" && memKind != "all") {
            outErr = "ECM için geçersiz bellek türü (flash / cal).";
            return false;
        }
    } else if (memKind != "eeprom" && memKind != "flash" && memKind != "all") {
        outErr = "Geçersiz bellek türü (eeprom / flash / all).";
        return false;
    }
    if (g_sblBusy.exchange(true)) {
        outErr = "Zaten devam eden bir RAM-SBL işlemi var.";
        return false;
    }

    uint64_t jobId = 0;
    {
        std::lock_guard<std::mutex> lk(g_sblJobMutex);
        jobId = g_sblJob.jobId + 1;
        g_sblJob = SblJobState();
        g_sblJob.jobId = jobId;
        g_sblJob.running = true;
        g_sblJob.op = "read";
        g_sblJob.target = targetKey;
        g_sblJob.memKind = memKind;
        g_sblJob.stage = "Başlatılıyor";
        g_sblJob.logs.push_back("[BAŞLAT] " + spec.displayName + " salt-okunur RAM-SBL okuma (" + memKind + ")...");
    }

    std::thread([spec, memKind, pinBytes, jobId]() {
        struct SblBusyGuard { ~SblBusyGuard() { g_sblBusy.store(false); } } busyGuard;
        std::string err, resJson = "null";
        bool ok = false;
        {
            std::lock_guard<std::mutex> vlock(g_vciMutex);
            if (!g_vci.isConnected || g_vci.isSimulator || !g_vci.channelHsCan) {
                err = "Araç veya J2534 donanımı bağlı değil.";
            } else {
                std::string backupDir = GetExeDir() + "\\backups\\ecu_sbl_backups";
                if (!EnsureDirectoryRecursive(backupDir)) {
                    err = "Yedek klasörü oluşturulamadı: " + backupDir;
                } else {
                    unsigned long chan = spec.useMsCan ? g_vci.channelMsCan : g_vci.channelHsCan;
                    unsigned long proto = spec.useMsCan ? g_vci.msProtocol : g_vci.hsProtocol;
                    MultiBusSblCleanupGuard guard(chan, proto, spec.ecuId);
                    SblOpenSessionInfo info;
                    if (spec.key == "ecm_hs") {
                        uint8_t activeEcuId = spec.ecuId;
                        if (EcmSblSessionOpen_Locked(spec, guard, info, activeEcuId, 5, 22, err)) {
                            std::string effKind = (memKind == "cal") ? "cal" : "flash";
                            uint32_t readStart = (effKind == "cal") ? 0x001C0000U : 0x00000000U;
                            uint32_t readLen = (effKind == "cal") ? 262144U : 2097152U;
                            std::vector<uint8_t> flBytes;
                            int flBlocks = 0;
                            bool readOk = EcmSblReadLinear_Locked(chan, proto, activeEcuId, readStart, readLen, flBytes, 23, 93, flBlocks, err);
                            Edc16ImageInfo ei;
                            std::vector<std::string> savedFileJsons;
                            if (readOk) {
                                ei = AnalyzeEdc16FlashImage(flBytes);
                                std::string swLabel = !ei.appSw.empty() ? ei.appSw : (!ei.bootSw.empty() ? ei.bootSw : "--");
                                char nodeHex[8]; sprintf(nodeHex, "0x%02X", activeEcuId);
                                std::string ts = MakeTimestampString();
                                std::string fname = "ECM_EDC16_" + std::string(nodeHex) + "_" + info.hwNo + "_" +
                                                    (effKind == "cal" ? "CAL256K_" : "FLASH_") + ts + ".bin";
                                std::string fpath = backupDir + "\\" + fname;
                                if (!SaveBinaryFileExact(fpath, flBytes, err)) {
                                    readOk = false;
                                } else {
                                    std::string sha = Sha256Hex(flBytes.data(), flBytes.size());
                                    std::ostringstream fs;
                                    fs << "{\"kind\":\"" << effKind << "\",\"name\":\"" << EscapeJson(fname)
                                       << "\",\"relPath\":\"ecu_sbl_backups/" << EscapeJson(fname)
                                       << "\",\"size\":" << flBytes.size()
                                       << ",\"blockCount\":" << flBlocks
                                       << ",\"sha256\":\"" << sha << "\"}";
                                    savedFileJsons.push_back(fs.str());
                                    AppendSblJobLog("[KAYIT] ECM yedek kaydedildi: " + fname + " (" + std::to_string(flBytes.size()) +
                                                    " B) · SW=" + swLabel +
                                                    " · Bosch CalCS=" + (ei.calCksValid ? "PASS" : "FAIL"),
                                                    95, "ECM Yedeği Kaydedildi");
                                }
                            }
                            AppendSblJobLog("[ÇIKIŞ] ECM normal moda döndürülüyor...", 97, "ECU Reset");
                            guard.Cleanup();
                            if (readOk) {
                                ok = true;
                                char bPart[12], bNid[8];
                                sprintf(bPart, "0x%04X", info.partId);
                                sprintf(bNid, "0x%02X", activeEcuId);
                                std::string swLabel = !ei.appSw.empty() ? ei.appSw : (!ei.bootSw.empty() ? ei.bootSw : "");
                                std::ostringstream ss;
                                ss << "{\"success\":true,\"target\":\"ecm_hs\""
                                   << ",\"activeEcuId\":\"" << bNid
                                   << "\",\"memKind\":\"" << effKind
                                   << "\",\"hwNo\":\"" << info.hwNo
                                   << "\",\"chip\":\"" << EscapeJson(info.chip.name)
                                   << "\",\"partId\":\"" << bPart
                                   << "\",\"edc16Sw\":\"" << EscapeJson(swLabel)
                                   << "\",\"edc16CodeCksValid\":" << (ei.codeCksValid ? "true" : "false")
                                   << ",\"edc16CalCksValid\":" << (ei.calCksValid ? "true" : "false")
                                   << ",\"savedFiles\":[";
                                for (size_t i = 0; i < savedFileJsons.size(); i++) {
                                    if (i > 0) ss << ",";
                                    ss << savedFileJsons[i];
                                }
                                ss << "],\"message\":\"ECM (EDC16C34 · Node " << bNid << ") " << (effKind == "cal" ? "256 KB Kalibrasyon" : "2.0 MB Flash") << " yedeği başarıyla alındı.\"}";
                                resJson = ss.str();
                                AppendSblJobLog("[TAMAM] ECM Flash okuma başarıyla tamamlandı.", 100, "Tamamlandı");
                            } else {
                                AppendSblJobLog("[HATA] " + err, -1, "Hata");
                            }
                        } else {
                            guard.Cleanup();
                            AppendSblJobLog("[HATA] " + err, -1, "Hata");
                        }
                    } else if (SblSessionOpen_Locked(spec, pinBytes, false, false, guard, info, 5, 25, err)) {
                        bool doEe = (memKind == "eeprom" || memKind == "all");
                        bool doFl = (memKind == "flash" || memKind == "all");
                        std::string ts = MakeTimestampString();
                        std::vector<std::string> savedFileJsons;

                        bool readOk = true;
                        if (doEe) {
                            std::vector<uint8_t> eeBytes;
                            int eePages = 0;
                            int eeEndPct = doFl ? 45 : 90;
                            if (!SblReadMemory_Locked(chan, proto, spec.ecuId, info.chip, false, eeBytes, 26, eeEndPct, eePages, err)) {
                                readOk = false;
                            } else {
                                std::string fname = spec.fileTag + "_" + info.hwNo + "_EEPROM_" + ts + ".bin";
                                std::string fpath = backupDir + "\\" + fname;
                                if (!SaveBinaryFileExact(fpath, eeBytes, err)) {
                                    readOk = false;
                                } else {
                                    std::string sha = Sha256Hex(eeBytes.data(), eeBytes.size());
                                    std::ostringstream fs;
                                    fs << "{\"kind\":\"eeprom\",\"name\":\"" << EscapeJson(fname)
                                       << "\",\"relPath\":\"ecu_sbl_backups/" << EscapeJson(fname)
                                       << "\",\"size\":" << eeBytes.size()
                                       << ",\"pageCount\":" << eePages
                                       << ",\"sha256\":\"" << sha << "\"}";
                                    savedFileJsons.push_back(fs.str());
                                    AppendSblJobLog("[KAYIT] EEPROM kaydedildi: " + fname + " (" + std::to_string(eeBytes.size()) + " B)", eeEndPct, "EEPROM Kaydedildi");
                                }
                            }
                        }
                        if (readOk && doFl) {
                            std::vector<uint8_t> flBytes;
                            int flPages = 0;
                            int flStartPct = doEe ? 46 : 26;
                            if (!SblReadMemory_Locked(chan, proto, spec.ecuId, info.chip, true, flBytes, flStartPct, 92, flPages, err)) {
                                readOk = false;
                            } else {
                                std::string fname = spec.fileTag + "_" + info.hwNo + "_FLASH_" + ts + ".bin";
                                std::string fpath = backupDir + "\\" + fname;
                                if (!SaveBinaryFileExact(fpath, flBytes, err)) {
                                    readOk = false;
                                } else {
                                    std::string sha = Sha256Hex(flBytes.data(), flBytes.size());
                                    std::ostringstream fs;
                                    fs << "{\"kind\":\"flash\",\"name\":\"" << EscapeJson(fname)
                                       << "\",\"relPath\":\"ecu_sbl_backups/" << EscapeJson(fname)
                                       << "\",\"size\":" << flBytes.size()
                                       << ",\"pageCount\":" << flPages
                                       << ",\"sha256\":\"" << sha << "\"}";
                                    savedFileJsons.push_back(fs.str());
                                    AppendSblJobLog("[KAYIT] Flash kaydedildi: " + fname + " (" + std::to_string(flBytes.size()) + " B)", 94, "Flash Kaydedildi");
                                }
                            }
                        }

                        AppendSblJobLog("[ÇIKIŞ] ECU normal moda döndürülüyor...", 96, "ECU Reset");
                        guard.Cleanup();
                        if (readOk) {
                            ok = true;
                            char bPart[12]; sprintf(bPart, "0x%04X", info.partId);
                            std::ostringstream ss;
                            ss << "{\"success\":true,\"target\":\"" << EscapeJson(spec.key)
                               << "\",\"memKind\":\"" << memKind
                               << "\",\"hwNo\":\"" << info.hwNo
                               << "\",\"chip\":\"" << EscapeJson(info.chip.name)
                               << "\",\"partId\":\"" << bPart
                               << "\",\"savedFiles\":[";
                            for (size_t i = 0; i < savedFileJsons.size(); i++) {
                                if (i > 0) ss << ",";
                                ss << savedFileJsons[i];
                            }
                            ss << "],\"message\":\"" << EscapeJson(spec.displayName) << " bellek yedeği başarıyla alındı.\"}";
                            resJson = ss.str();
                            AppendSblJobLog("[TAMAM] Bellek okuma başarıyla tamamlandı.", 100, "Tamamlandı");
                        } else {
                            AppendSblJobLog("[HATA] " + err, -1, "Hata");
                        }
                    } else {
                        guard.Cleanup();
                        AppendSblJobLog("[HATA] " + err, -1, "Hata");
                    }
                }
            }
        }
        std::lock_guard<std::mutex> lk(g_sblJobMutex);
        if (g_sblJob.jobId == jobId) {
            g_sblJob.running = false;
            g_sblJob.finished = true;
            g_sblJob.ok = ok;
            if (ok) g_sblJob.progress = 100;
            g_sblJob.error = err;
            g_sblJob.resultJson = resJson;
        }
    }).detach();
    return true;
}

static bool StartSblWriteJob(const std::string& targetKey, const std::string& memKind,
                             const std::vector<uint8_t>& pinBytes,
                             const std::vector<uint8_t>& uploadedData,
                             const std::string& fileName,
                             bool allowUnmeasuredVoltage,
                             bool autoFixChecksums,
                             const std::string& fastRefRelPath,
                             std::string& outErr) {
    SblEcuTargetSpec spec;
    if (!GetSblTargetSpec(targetKey, spec)) {
        outErr = "Geçersiz ECU hedefi: " + targetKey;
        return false;
    }
    if (targetKey == "ecm_hs") {
        if (memKind != "flash" && memKind != "cal") {
            outErr = "ECM (EDC16C34) OBD yazma için bellek türü 'flash' (2.0 MB) veya 'cal' (256 KB) olmalıdır.";
            return false;
        }
    } else if (memKind != "eeprom" && memKind != "flash") {
        outErr = "Yazma için bellek türü 'eeprom' veya 'flash' olmalıdır.";
        return false;
    }
    if (g_sblBusy.exchange(true)) {
        outErr = "Zaten devam eden bir RAM-SBL işlemi var.";
        return false;
    }

    uint64_t jobId = 0;
    {
        std::lock_guard<std::mutex> lk(g_sblJobMutex);
        jobId = g_sblJob.jobId + 1;
        g_sblJob = SblJobState();
        g_sblJob.jobId = jobId;
        g_sblJob.running = true;
        g_sblJob.op = "write";
        g_sblJob.target = targetKey;
        g_sblJob.memKind = memKind;
        g_sblJob.stage = "Başlatılıyor";
        g_sblJob.logs.push_back("[BAŞLAT] " + spec.displayName + " korumalı diff-yazma (" + memKind + ", " +
                                std::to_string(uploadedData.size()) + " B)...");
    }

    std::thread([spec, memKind, pinBytes, uploadedData, fileName, allowUnmeasuredVoltage, autoFixChecksums, fastRefRelPath, jobId]() {
        struct SblBusyGuard { ~SblBusyGuard() { g_sblBusy.store(false); } } busyGuard;
        std::string err, errCode, resJson = "null";
        bool ok = false;
        {
            std::lock_guard<std::mutex> vlock(g_vciMutex);
            ok = SblExecuteWrite_Locked(spec, memKind, pinBytes, uploadedData, fileName, allowUnmeasuredVoltage, autoFixChecksums, fastRefRelPath, resJson, errCode, err);
            if (!ok) {
                AppendSblJobLog("[HATA] " + err, -1, "Hata");
            }
        }
        std::lock_guard<std::mutex> lk(g_sblJobMutex);
        if (g_sblJob.jobId == jobId) {
            g_sblJob.running = false;
            g_sblJob.finished = true;
            g_sblJob.ok = ok;
            if (ok) g_sblJob.progress = 100;
            g_sblJob.error = err;
            g_sblJob.errorCode = errCode;
            g_sblJob.resultJson = resJson;
        }
    }).detach();
    return true;
}

// ============================================================================
static int RunOfflineSelfTests() {
    int failures = 0;
    auto chk = [&](bool cond, const std::string& label) {
        if (cond) {
            std::cout << "[PASS] " << label << "\n";
        } else {
            std::cout << "[FAIL] " << label << "\n";
            failures++;
        }
    };

    // Test 1: SHA-256 test vectors
    chk(Sha256Hex((const uint8_t*)"", 0) == "E3B0C44298FC1C149AFBF4C8996FB92427AE41E4649B934CA495991B7852B855",
        "SHA-256 empty vector");
    chk(Sha256Hex((const uint8_t*)"abc", 3) == "BA7816BF8F01CFEA414140DE5DAE2223B00361A396177A9CB410FF61F20015AD",
        "SHA-256 'abc' vector");

    // Test 2: Base64 binary round-trip & invalid input rejection
    {
        bool b64Ok = true;
        std::vector<uint8_t> bin(512);
        for (size_t i = 0; i < bin.size(); i++) bin[i] = (uint8_t)((i * 37 + 13) & 0xFF);
        std::vector<uint8_t> dec;
        if (!Base64Decode(Base64Encode(bin.data(), bin.size()), dec) || dec != bin) b64Ok = false;
        std::vector<uint8_t> badDec;
        if (Base64Decode("ABC", badDec) || Base64Decode("AB!D", badDec)) b64Ok = false;
        chk(b64Ok, "Base64 binary round-trip & invalid rejection");
    }

    // Test 3: Path traversal guard on ValidateBackupRelPath
    {
        std::string nRel, fPath, pErr;
        bool bad1 = !ValidateBackupRelPath("../secret.bin", nRel, fPath, pErr);
        bool bad2 = !ValidateBackupRelPath("a/../../b.bin", nRel, fPath, pErr);
        bool bad3 = !ValidateBackupRelPath("C:\\Windows\\System32\\cmd.exe", nRel, fPath, pErr);
        bool bad4 = !ValidateBackupRelPath("notes.txt", nRel, fPath, pErr);
        bool goodSyntax = !ValidateBackupRelPath("SAMPLE_CEM/dump/CEM_31254749_EEPROM.bin", nRel, fPath, pErr) &&
                          (pErr.find("bulunamad") != std::string::npos);
        chk(bad1 && bad2 && bad3 && bad4 && goodSyntax, "ValidateBackupRelPath traversal guard");
    }

    // Test 4: P1 CarConfig checksum, Critical HW lock & all 6 OEM JC (Byte 35) modes
    {
        uint8_t cc[142];
        memset(cc, 0x01, sizeof(cc));
        cc[0] = 0x8C;
        cc[1] = CalculateP1CarConfigChecksum(cc);
        std::string pErr;
        bool blocked = !ValidateP1ByteUpdatesPolicy({ std::make_pair((size_t)2, (uint8_t)0x02) }, false, pErr);
        bool allowed = ValidateP1ByteUpdatesPolicy({ std::make_pair((size_t)35, (uint8_t)0x06) }, false, pErr);
        bool jcOk = true;
        for (int ui = 0; ui < 6; ui++) {
            size_t bi = 0;
            uint8_t nr = 0;
            uint8_t expectedRaw = (uint8_t)(ui + 1);
            if (!MapUiFeatureToP1ByteUpdate("DRL_MODE", ui, 0x02, bi, nr) || bi != 35 || nr != expectedRaw) jcOk = false;
            if (P1RawToUiValue("DRL_MODE", expectedRaw) != ui) jcOk = false;
        }
        jcOk = jcOk &&
               DescribeP1CarConfigValueEn(35, 0x01).find("ZERO/DIP") != std::string::npos &&
               DescribeP1CarConfigValueEn(35, 0x06).find("DRL DA") != std::string::npos &&
               DescribeP1CarConfigValueTr(35, 0x02).find("STDLIGHT") != std::string::npos;
        chk(blocked && allowed && jcOk && cc[0] == 0x8C, "P1 CarConfig checksum, HW lock & 6-mode JC (Byte 35)");
    }

    // Test 5: Embedded RAM-SBL payload verification (all 4 targets: cem_hs, cem_ls, dim, ecm_hs)
    {
        const char* hcTargets[3] = { "cem_hs", "cem_ls", "dim" };
        for (int ti = 0; ti < 3; ti++) {
            SblEcuTargetSpec sp;
            bool spOk = GetSblTargetSpec(hcTargets[ti], sp);
            std::vector<std::pair<uint16_t, std::vector<uint8_t>>> recs;
            std::string sha, err;
            bool hexOk = spOk && LoadAndVerifySblHexFile(sp.sblRelPath, sp.sblSha256, recs, sha, err);
            chk(hexOk && !recs.empty() && sha == sp.sblSha256,
                std::string("Embedded SBL verify [") + hcTargets[ti] + "] " + (hexOk ? sha.substr(0, 16) : err));
        }
        SblEcuTargetSpec ecmSp;
        bool ecmSpOk = GetSblTargetSpec("ecm_hs", ecmSp);
        std::vector<std::pair<uint32_t, std::vector<uint8_t>>> ecmRecs;
        std::string ecmSha, ecmErr;
        bool ecmHexOk = ecmSpOk && LoadAndVerifySblHexFile32(ecmSp.sblRelPath, ecmSp.sblSha256, 0x007FC000U, 0x007FFBFFU, ecmRecs, ecmSha, ecmErr);
        chk(ecmHexOk && !ecmRecs.empty() && ecmSha == ecmSp.sblSha256,
            std::string("Embedded SBL verify [ecm_hs] ") + (ecmHexOk ? ecmSha.substr(0, 16) : ecmErr));

        SblChipProfile cpX256, cpX384, cpHz256, cpDg128;
        SblHwProfile hwDim, hwCemHs, hwCemLs, hwEcm;
        bool profOk = GetSblChipProfile("MC9S12XDT256", cpX256) && cpX256.flashTotalSize == 262144 && cpX256.allowFlashWrite &&
                      GetSblChipProfile("MC9S12XDT384", cpX384) && cpX384.flashTotalSize == 393216 && cpX384.allowFlashWrite &&
                      GetSblChipProfile("MC9S12HZ256", cpHz256) && cpHz256.flashTotalSize == 262144 && cpHz256.allowFlashWrite &&
                      GetSblChipProfile("MC9S12DG128B", cpDg128) && cpDg128.flashTotalSize == 131072 && !cpDg128.allowFlashWrite &&
                      LookupSblHwProfile("dim", "000031296236", hwDim) &&
                      LookupSblHwProfile("cem_hs", "000031254749", hwCemHs) &&
                      LookupSblHwProfile("cem_ls", "000031254749", hwCemLs) &&
                      LookupSblHwProfile("ecm_hs", "000031211076", hwEcm);
        chk(profOk, "SBL chip layouts & HW profile lookups (CEM/CEML/DIM/ECM)");
    }

    // Test 6: Synthetic PlanSblDiffWrite safety checks (PBL protection, FSEC lock, DG128B block, DIM 4B EEPROM diff)
    {
        SblChipProfile cpX256, cpHz256, cpDg128;
        GetSblChipProfile("MC9S12XDT256", cpX256);
        GetSblChipProfile("MC9S12HZ256", cpHz256);
        GetSblChipProfile("MC9S12DG128B", cpDg128);

        std::vector<uint8_t> synFlash(262144, 0xFF);
        synFlash[262144 - 0xF1] = 0xFE; // FSEC unlocked
        std::vector<uint8_t> modFlash = synFlash;
        modFlash[0x03C100 + 35] = 0x06; // Sector 0 JC update
        modFlash[0x03FFFF] ^= 0xFF;     // Mutate protected PBL tail (last 2 KB)
        std::vector<uint8_t> eff;
        std::vector<SblChangedSector> secs;
        size_t pblDiff = 0; std::string perr;
        bool p1Ok = PlanSblDiffWrite(cpX256, true, synFlash, modFlash, eff, secs, pblDiff, perr) &&
                    secs.size() == 1 && secs[0].pageNum == 0xFF && secs[0].addr == 0x8000 && secs[0].size == 1024 &&
                    pblDiff == 1 && memcmp(&eff[262144 - 2048], &synFlash[262144 - 2048], 2048) == 0;

        std::vector<uint8_t> badFsec = synFlash;
        badFsec[262144 - 0xF1] = 0xFC;
        bool fsecBlocked = !PlanSblDiffWrite(cpX256, true, synFlash, badFsec, eff, secs, pblDiff, perr) &&
                           perr.find("FSEC") != std::string::npos;

        std::vector<uint8_t> dgOrig(131072, 0xFF);
        dgOrig[131072 - 0xF1] = 0xFE;
        bool dgBlocked = !PlanSblDiffWrite(cpDg128, true, dgOrig, dgOrig, eff, secs, pblDiff, perr);

        std::vector<uint8_t> synDim(2048, 0xFF);
        std::vector<uint8_t> modDim = synDim;
        modDim[0x0011] = 0x5A;
        bool dimOk = PlanSblDiffWrite(cpHz256, false, synDim, modDim, eff, secs, pblDiff, perr) &&
                     secs.size() == 1 && secs[0].pageNum == 0x00 && secs[0].addr == 0x0810 && secs[0].size == 4;

        chk(p1Ok && fsecBlocked && dgBlocked && dimOk,
            "Synthetic PlanSblDiffWrite (1KB diff, PBL tail guard, FSEC guard, DG128B lock, 4B DIM EEPROM diff)");
    }

    // Test 7: Synthetic 4096-byte UPA-USB DIM EEPROM normalization & CROSS_ECU_GUARD
    {
        std::vector<uint8_t> upa(4096, 0xFF);
        for (size_t i = 0; i < 51; i++) {
            size_t off = 0x0200 + i * 4;
            uint16_t v = (uint16_t)((i < 43) ? 2332 : 2331);
            upa[off] = 0x00; upa[off + 1] = 0x00;
            upa[off + 2] = (uint8_t)(v >> 8); upa[off + 3] = (uint8_t)(v & 0xFF);
        }
        const uint8_t tag[6] = { 0x00, 0x00, 0x31, 0x29, 0x62, 0x28 };
        for (size_t i = 0; i < 6; i++) upa[0x07E0 + i] = tag[i];
        ResolvedExternalEcuImage rUpa, rUpaOnCem;
        bool okUpa = ResolveExternalEcuImage(upa, "sample_dim_upa.bin", "auto", "cem_hs", "auto", rUpa) &&
                     rUpa.targetKey == "dim" && rUpa.flatData.size() == 2048;
        bool blockedCem = !ResolveExternalEcuImage(upa, "sample_dim_upa.bin", "cem_hs", "cem_hs", "eeprom", rUpaOnCem) &&
                          rUpaOnCem.error.find("CROSS_ECU_GUARD") != std::string::npos;
        chk(okUpa && blockedCem, "UPA-USB 4KB->2KB DIM normalization & CROSS_ECU_GUARD");
    }

    // Test 8: Synthetic 2.0 MB Bosch EDC16C34 block checksum verification
    {
        std::vector<uint8_t> img(2097152, 0xFF);
        auto fixBlock = [&](size_t s, size_t e, size_t cw) {
            uint32_t sum = 0xFADECAFEu;
            for (size_t off = s; off <= e; off += 4) {
                if (off == cw) continue;
                uint32_t w = ((uint32_t)img[off] << 24) | ((uint32_t)img[off + 1] << 16) |
                             ((uint32_t)img[off + 2] << 8) | (uint32_t)img[off + 3];
                sum += w;
            }
            uint32_t need = 0xCAFEAFFE - sum;
            img[cw] = (uint8_t)(need >> 24);
            img[cw + 1] = (uint8_t)(need >> 16);
            img[cw + 2] = (uint8_t)(need >> 8);
            img[cw + 3] = (uint8_t)(need);
        };
        fixBlock(0x040000, 0x0FFFFF, 0x0FFF7C);
        fixBlock(0x1C0000, 0x1FDFFF, 0x1FDF78);
        chk(VerifyEdc16BlockSum32Be(img.data(), img.size(), 0x040000, 0x0FFFFF) &&
            VerifyEdc16BlockSum32Be(img.data(), img.size(), 0x1C0000, 0x1FDFFF),
            "Synthetic Bosch EDC16C34 32-bit BE block checksum verifier");
    }

    // Test 9: Module-aware DTC & Service reference lookup
    {
        std::string throttle = BuildServiceReferenceResponse("{\"query\":\"VCC-136945-1\",\"limit\":1}");
        std::string limited = BuildServiceReferenceResponse("{\"limit\":1000}");
        chk(GetJsonInt(limited, "total", 0) == 80 && throttle.find("VCC-136945-1") != std::string::npos,
            "Service reference 80-record catalog & lookup");
        chk(IsServiceReferenceRoutine("VCC-123456-1") && IsServiceReferenceRoutine("REF:VCC-136945-1") &&
            !IsServiceReferenceRoutine("eta_adapt") &&
            GetJsonString(BuildServiceReferenceOnlyResponse("VCC-123456-1"), "errorCode") == "REFERENCE_ONLY",
            "VCC reference-only routines cannot become CAN commands");
    }

    // Test 10: Synthetic MY2011-2012 PJB 0x4F (MS-CAN) B9 F0/F5 decode, JC checksum & read-only guard
    {
        std::vector<uint8_t> synF0 = {
            0x4F, 0xF9, 0xF0,
            0x00, 0x31, 0x32, 0x72, 0x15, ' ', 'A', 'A',
            0x31, 0x37, 0x64, 0x91, ' ', 'A', 'A'
        };
        std::vector<uint8_t> synF5 = {
            0x4F, 0xF9, 0xF5,
            0x00, 0x31, 0x37, 0x64, 0x83, ' ', 'A', 'A', 0x00, 0x00, 0x40, 0x00,
            0x00, 0x31, 0x39, 0x48, 0x77, ' ', 'A', 'A', 0x00, 0x00, 0xC4, 0x00,
            0x00, 0x31, 0x37, 0x63, 0x29, ' ', 'A', 'B', 0x00, 0xFC, 0x80, 0x00
        };
        std::string f0Part = DecodeVolvoBcdPartNumber(synF0, 3, 5, 8, 3);
        std::string f0Diag = DecodeVolvoBcdPartNumber(synF0, 11, 4, 15, 3);
        std::string f5Can  = DecodeVolvoBcdPartNumber(synF5, 3, 5, 8, 3);
        std::string f5App  = DecodeVolvoBcdPartNumber(synF5, 15, 5, 20, 3);
        std::string f5Loc  = DecodeVolvoBcdPartNumber(synF5, 27, 5, 32, 3);

        std::vector<uint8_t> synCc(142, 0x00);
        synCc[0] = 0x8C;
        synCc[2] = 0x28; // base sum so Byte 35=0x02 yields checksum 0x2A
        synCc[35] = 0x02;
        synCc[1] = CalculateP1CarConfigChecksum(synCc.data());
        bool cks02 = (synCc[1] == 0x2A);
        synCc[35] = 0x06;
        uint8_t cks06 = CalculateP1CarConfigChecksum(synCc.data());

        chk(f0Part == "31327215 AA" && f0Diag == "31376491 AA" &&
            f5Can == "31376483 AA" && f5App == "31394877 AA" && f5Loc == "31376329 AB" &&
            cks02 && cks06 == 0x2E,
            "MY2011-2012 PJB 0x4F B9 F0/F5 BCD+ASCII decode & CarConfig JC 0x02->0x06 checksum (0x2A->0x2E)");

        // Transport-layer read-only allowlist verification (blocks 0xB8/0xBE/0xAF/0xB2/0xFF/UDS writes before adapter)
        bool d2AllowOk = IsD2RequestAllowedInReadOnly({ 0xB9, 0xF0 }) &&
                         IsD2RequestAllowedInReadOnly({ 0xB9, 0xF5 }) &&
                         IsD2RequestAllowedInReadOnly({ 0xB9, 0xFC }) &&
                         IsD2RequestAllowedInReadOnly({ 0xAE, 0x11 }) &&
                         IsD2RequestAllowedInReadOnly({ 0xA6, 0x01 }) &&
                         !IsD2RequestAllowedInReadOnly({ 0xB8 }) &&
                         !IsD2RequestAllowedInReadOnly({ 0xBE, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06 }) &&
                         !IsD2RequestAllowedInReadOnly({ 0xAF }) &&
                         !IsD2RequestAllowedInReadOnly({ 0xAF, 0x11 }) &&
                         !IsD2RequestAllowedInReadOnly({ 0xB2, 0x01 }) &&
                         !IsD2RequestAllowedInReadOnly({ 0xFF, 0x86 }) &&
                         !IsD2RequestAllowedInReadOnly({});
        bool isoAllowOk = IsIsoTpRequestAllowedInReadOnly({ 0x22, 0xF1, 0x90 }) &&
                          IsIsoTpRequestAllowedInReadOnly({ 0x09, 0x02 }) &&
                          IsIsoTpRequestAllowedInReadOnly({ 0x19, 0x02, 0xFF }) &&
                          IsIsoTpRequestAllowedInReadOnly({ 0x3E, 0x00 }) &&
                          !IsIsoTpRequestAllowedInReadOnly({ 0x04 }) &&
                          !IsIsoTpRequestAllowedInReadOnly({ 0x14, 0xFF, 0xFF, 0xFF }) &&
                          !IsIsoTpRequestAllowedInReadOnly({ 0x27, 0x01 }) &&
                          !IsIsoTpRequestAllowedInReadOnly({ 0x2E, 0xF1, 0x90, 0x00 }) &&
                          !IsIsoTpRequestAllowedInReadOnly({ 0x31, 0x01, 0x00 }) &&
                          !IsIsoTpRequestAllowedInReadOnly({ 0x11, 0x01 });
        chk(d2AllowOk && isoAllowOk,
            "Read-only transport allowlist permits B9/AE/A6/22/09/19 and blocks 0xB8/0xBE/0xAF/0xB2/0xFF/UDS writes");

        // Strict exact 142-byte + 0x8C header + checksum + repeatable double-read checks
        synCc[35] = 0x02;
        synCc[1] = 0x2A;
        std::vector<uint8_t> ccTrunc(synCc.begin(), synCc.begin() + 141);
        std::vector<uint8_t> ccOver = synCc; ccOver.push_back(0x00);
        std::vector<uint8_t> ccBadHdr = synCc; ccBadHdr[0] = 0x00;
        std::vector<uint8_t> ccBadCks = synCc; ccBadCks[1] = 0x2B;
        std::vector<uint8_t> ccMismatch = synCc; ccMismatch[35] = 0x06; ccMismatch[1] = 0x2E;
        uint8_t st = 0, ca = 0; std::string vErr;
        bool integrityOk = ValidateStrictP1CarConfigPayload(synCc, st, ca, vErr) &&
                           !ValidateStrictP1CarConfigPayload(ccTrunc, st, ca, vErr) &&
                           !ValidateStrictP1CarConfigPayload(ccOver, st, ca, vErr) &&
                           !ValidateStrictP1CarConfigPayload(ccBadHdr, st, ca, vErr) &&
                           !ValidateStrictP1CarConfigPayload(ccBadCks, st, ca, vErr) &&
                           VerifyRepeatableCarConfigReads(synCc, synCc, vErr) &&
                           !VerifyRepeatableCarConfigReads(synCc, ccMismatch, vErr);
        chk(integrityOk,
            "Strict 142-byte CarConfig validation & repeatable double-read rejection");
    }

    std::cout << (failures == 0 ? "ALL_SELFTESTS_PASSED\n" : "SELFTEST_FAILURES_DETECTED\n");
    return (failures == 0) ? 0 : 1;
}

// REST API Request Router
void HandleApiRequest(SOCKET sock, const std::string& endpoint, const std::string& body) {
    std::string jsonResp = "{}";

    bool sblCanBypassBusy = (endpoint == "/api/list_devices" || endpoint == "/api/lookup_dtc" ||
                             endpoint == "/api/service_reference" ||
                             endpoint == "/api/sbl_job_status" || endpoint == "/api/sbl_list_backups" ||
                             endpoint == "/api/sbl_file_content" || endpoint == "/api/sbl_import_file" ||
                             endpoint == "/api/sbl_diff_compare" || endpoint == "/api/sbl_fix_checksums" ||
                             endpoint == "/api/cem_p1_load_external" || endpoint == "/api/cem_p1_patch_external" ||
                             (endpoint == "/api/read_coding" && GetJsonBool(body, "useLocalBackup", false)) ||
                             (endpoint == "/api/write_p1_carconfig" && GetJsonBool(body, "dryRun", false)) ||
                             (endpoint == "/api/sbl_write" && GetJsonBool(body, "dryRun", false)));
    if (g_sblBusy.load() && !sblCanBypassBusy) {
        SendHttpResponse(sock, "application/json",
            "{\"success\":false,\"errorCode\":\"SBL_BUSY\",\"error\":\"RAM-SBL bellek işlemi devam ediyor (ECU CAN veri yolu kilitli). Lütfen işlemin bitmesini bekleyin.\"}");
        return;
    }

    // Session-wide Read-Only Lock (defense-in-depth above transport allowlist)
    bool isMutatingOrArbitrary = (endpoint == "/api/clear_dtc" || endpoint == "/api/write_ima" ||
                                  endpoint == "/api/write_vin" || endpoint == "/api/service_routine" ||
                                  endpoint == "/api/actuator" || endpoint == "/api/terminal_send" ||
                                  endpoint == "/api/write_coding" || endpoint == "/api/immo_operation" ||
                                  endpoint == "/api/sbl_probe" || endpoint == "/api/sbl_read" ||
                                  (endpoint == "/api/write_p1_carconfig" && !GetJsonBool(body, "dryRun", false)) ||
                                  (endpoint == "/api/sbl_write" && !GetJsonBool(body, "dryRun", false)));
    if (isMutatingOrArbitrary) {
        bool roLocked = false;
        std::string roReason;
        {
            std::lock_guard<std::mutex> vlk(g_vciMutex);
            roLocked = g_vci.readOnlySession;
            roReason = g_vci.readOnlyReason;
        }
        if (roLocked) {
            SendHttpResponse(sock, "application/json",
                "{\"success\":false,\"errorCode\":\"READ_ONLY_SESSION_LOCK\",\"readOnlySession\":true,\"readOnlyReason\":\"" +
                EscapeJson(roReason) +
                "\",\"error\":\"READ_ONLY_SESSION_LOCK: Oturum salt-okunur modda kilitli (" +
                EscapeJson(roReason) +
                "). Yazma, silme, aktüasyon, ham CAN terminali ve programlama komutları engellendi.\"}");
            return;
        }
    }

    if (endpoint == "/api/service_reference") {
        jsonResp = BuildServiceReferenceResponse(body);
    }
    // 1. Device Enumeration
    else if (endpoint == "/api/list_devices") {
        std::vector<RegistryDevice> devs = EnumerateJ2534Devices();
        std::ostringstream ss;
        ss << "{\"success\":true,\"devices\":[";
        for (size_t i = 0; i < devs.size(); i++) {
            if (i > 0) ss << ",";
            ss << "{\"id\":\"" << EscapeJson(devs[i].functionLibrary) << "\",\"name\":\"" << EscapeJson(devs[i].name) << "\",\"vendor\":\"" << EscapeJson(devs[i].vendor) << "\"}";
        }
        ss << "]}";
        jsonResp = ss.str();
    }
    // 2. Hardware Connection
    else if (endpoint == "/api/connect") {
        std::string target = GetJsonString(body, "device");
        std::string prof = GetJsonString(body, "profile");
        bool requestedReadOnly = GetJsonBool(body, "readOnly", false);
        
        // Auto-select physical J2534 hardware (Teensy/top device first unless Mongoose explicitly requested)
        if (target.empty() || target == "auto") {
            std::vector<RegistryDevice> devs = EnumerateJ2534Devices();
            if (!devs.empty()) {
                target = devs[0].functionLibrary;
            }
        } else if (target == "mongoose") {
            std::vector<RegistryDevice> devs = EnumerateJ2534Devices();
            for (const auto& d : devs) {
                if (d.name.find("Mongoose") != std::string::npos || d.functionLibrary.find("monpj432") != std::string::npos) {
                    target = d.functionLibrary;
                    break;
                }
            }
        }

        std::string msg;
        double volt = 0.0;
        bool ok = false;
        if (target.empty() || target == "auto" || target == "mongoose") {
            msg = "Fiziksel J2534 cihazı bulunamadı (Otomatik simülatör geçişi devre dışı).";
        } else {
            ok = ConnectVci(target, prof, msg, volt, requestedReadOnly);
        }

        std::string snapPlat, snapCemType, snapVin;
        uint32_t snapCemPart = 30765471;
        int snapShuffle = 0;
        uint32_t snapBaud = 500000;
        {
            std::lock_guard<std::mutex> lock(g_carMutex);
            g_car.activeProfile = prof;
            if (!ok || g_car.vin.empty()) {
                g_car.activePlatform = "P1";
                g_car.cemPartNumber = 30765471;
                g_car.cemType = "Volvo P1 CEM (C30/S40/V50/C70/V40)";
            }
            g_car.shuffleOrder = 0;
            g_car.baudRate = 500000;
            snapPlat = g_car.activePlatform;
            snapCemType = g_car.cemType;
            snapCemPart = g_car.cemPartNumber;
            snapShuffle = g_car.shuffleOrder;
            snapBaud = g_car.baudRate;
            snapVin = g_car.vin;
        }

        bool snapHasMs = false, snapHasK = false, snapKeepAlive = false, snapP2Relay = false, snapRoSession = false;
        std::string snapRoReason;
        {
            std::lock_guard<std::mutex> vlk(g_vciMutex);
            snapHasMs = g_vci.hasMsCan;
            snapHasK = g_vci.hasKLine;
            snapKeepAlive = g_vci.keepAliveActive;
            snapP2Relay = g_vci.p2RelayActive;
            snapRoSession = g_vci.readOnlySession;
            snapRoReason = g_vci.readOnlyReason;
        }
        std::string protoMode = (snapPlat == "P3") ? "UDS (ISO 15765) + OBD-II" : "Volvo D2-on-CAN (0x000FFFFE) + UDS + OBD-II";

        std::ostringstream ss;
        ss << "{\"success\":" << (ok ? "true" : "false")
           << ",\"voltage\":" << std::fixed << std::setprecision(1) << volt
           << ",\"hasMsCan\":" << (snapHasMs ? "true" : "false")
           << ",\"hasKLine\":" << (snapHasK ? "true" : "false")
           << ",\"keepAliveActive\":" << (snapKeepAlive ? "true" : "false")
           << ",\"p2RelayActive\":" << (snapP2Relay ? "true" : "false")
           << ",\"readOnlySession\":" << (snapRoSession ? "true" : "false")
           << ",\"readOnlyReason\":\"" << EscapeJson(snapRoReason) << "\""
           << ",\"protocolMode\":\"" << EscapeJson(protoMode) << "\""
           << ",\"platform\":\"" << EscapeJson(snapPlat) << "\""
           << ",\"cemType\":\"" << EscapeJson(snapCemType) << "\""
           << ",\"cemPartNumber\":" << snapCemPart
           << ",\"shuffleOrder\":" << snapShuffle
           << ",\"baudRate\":" << snapBaud
           << ",\"vin\":\"" << EscapeJson(snapVin) << "\""
           << ",\"message\":\"" << EscapeJson(msg) << "\"}";
        jsonResp = ss.str();
    }
    // 3. System Scan (Real Multi-ECU UDS 0x19 02 AF + OBD Mode 03/07)
    else if (endpoint == "/api/scan") {
        std::vector<std::pair<std::string, std::string>> foundDtcs;
        std::vector<std::string> respondedModules;
        bool hasHardware = false;

        {
            std::lock_guard<std::mutex> lock(g_vciMutex);
            if (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan) {
                hasHardware = true;

                // Helper to avoid duplicate DTCs per module
                auto addDtc = [&](const std::string& code, const std::string& mod) {
                    for (const auto& existing : foundDtcs) {
                        if (existing.first == code && existing.second == mod) return;
                    }
                    foundDtcs.push_back({ code, mod });
                };

                auto markResponded = [&](const std::string& mod) {
                    if (std::find(respondedModules.begin(), respondedModules.end(), mod) == respondedModules.end()) {
                        respondedModules.push_back(mod);
                    }
                };

                // A. Query OBD-II Mode 03 & Mode 07 on ECM (29-bit broadcast, 11-bit broadcast, and 0x7E0)
                auto queryObdMode = [&](uint8_t mode, uint8_t respSid) {
                    const uint32_t txIds[3] = { 0x18DB33F1, 0x7DF, 0x7E0 };
                    const uint32_t rxIds[3] = { 0x18DA0000, 0x7E8, 0x7E8 };
                    for (int t = 0; t < 3; t++) {
                        std::vector<uint8_t> rx;
                        if (SendReceiveIsoTp_Locked(txIds[t], rxIds[t], { mode }, rx, 250) && !rx.empty() && rx[0] == respSid) {
                            markResponded("ECM");
                            // Support both ISO 15765-4 format ([43, count, H1, L1, ...]) and non-count format ([43, H1, L1, ...])
                            size_t startIdx = 1;
                            if (rx.size() >= 2 && (rx.size() - 2) % 2 == 0 && (size_t)rx[1] * 2 <= (rx.size() - 2)) {
                                startIdx = 2;
                            }
                            for (size_t idx = startIdx; idx + 1 < rx.size(); idx += 2) {
                                uint8_t b1 = rx[idx], b2 = rx[idx + 1];
                                if (b1 == 0 && b2 == 0) continue;
                                char pfx = 'P';
                                if ((b1 & 0xC0) == 0x40) pfx = 'C';
                                else if ((b1 & 0xC0) == 0x80) pfx = 'B';
                                else if ((b1 & 0xC0) == 0xC0) pfx = 'U';
                                char codeBuf[16];
                                sprintf(codeBuf, "%c%02X%02X", pfx, (b1 & 0x3F), b2);
                                addDtc(codeBuf, "ECM");
                            }
                            break;
                        }
                    }
                };
                queryObdMode(0x03, 0x43);
                queryObdMode(0x07, 0x47);

                // B. Query Volvo P1/P2 Modules via Native D2-on-CAN (0x000FFFFE, Services 0xAE 0x11 / 0x01 / 0x02 / 0x03) on HS-CAN & MS-CAN
                SendD2KeepAliveBurst_Locked();
                struct D2Target { const char* name; uint8_t nodeId; bool msCan; };
                const D2Target d2Targets[] = {
                    // HS-CAN (500 kbps)
                    { "ECM", 0x7A, false }, { "ECM", 0x11, false },
                    { "BCM", 0x01, false },
                    { "TCM", 0x6E, false },
                    { "CEM", 0x40, false }, { "CEM", 0x50, false },
                    { "SAS", 0x02, false }, { "SAS", 0x1C, false },
                    { "DEM", 0x1A, false },
                    { "EPS", 0x30, false },
                    { "SWM", 0x49, false }, { "SWM", 0x48, false },
                    { "ADM", 0x0B, false }, { "ADM", 0x7B, false },
                    // MS-CAN (125 kbps, Pins 3 & 11 via J2534-2 CAN_PS / DiCE)
                    { "CEM", 0x4F, true }, // Read-only DTC probe for MY2011-2012 P1 PJB (never added to /api/clear_dtc)
                    { "DIM", 0x51, true },
                    { "CCM", 0x29, true },
                    { "SRS", 0x58, true },
                    { "DDM", 0x43, true },
                    { "PDM", 0x44, true }, { "PDM", 0x45, true },
                    { "REM", 0x46, true },
                    { "UEM", 0x47, true },
                    { "ICM", 0x54, true },
                    { "PAM", 0x63, true },
                    { "PSM", 0x2E, true },
                    { "KVM", 0x57, true },
                    { "IAM", 0x72, true }, { "IAM", 0x64, true },
                    { "AUD", 0x6D, true }
                };
                auto parseD2WordDtcs = [&](const char* modName, const std::vector<uint8_t>& resp, uint8_t subFn) {
                    size_t dtcOff = (resp.size() >= 3 && resp[2] == subFn) ? 3 : 2;
                    for (size_t idx = dtcOff; idx + 1 < resp.size(); idx += 2) {
                        uint16_t dtc16 = (uint16_t)((resp[idx] << 8) | resp[idx + 1]);
                        if (dtc16 == 0x0000 || dtc16 == 0xFFFF) continue;
                        char codeBuf[32];
                        sprintf(codeBuf, "%s-%04X", modName, dtc16);
                        addDtc(codeBuf, modName);
                    }
                };
                // AE03ServiceResponseHandler bitfield decoder: bit index (byteIdx*8 + bit + 1) -> MOD-00XX
                auto parseD2Ae03BitfieldDtcs = [&](const char* modName, const std::vector<uint8_t>& resp) {
                    size_t startIdx = (resp.size() >= 3 && resp[2] == 0x03) ? 3 : 2;
                    for (size_t byteIdx = 0; startIdx + byteIdx < resp.size(); byteIdx++) {
                        uint8_t maskByte = resp[startIdx + byteIdx];
                        for (uint8_t bit = 0; bit < 8; bit++) {
                            if (maskByte & (1U << bit)) {
                                uint16_t dtcNum = (uint16_t)(byteIdx * 8 + bit + 1);
                                char codeBuf[32];
                                sprintf(codeBuf, "%s-%04X", modName, dtcNum);
                                addDtc(codeBuf, modName);
                            }
                        }
                    }
                };
                for (const auto& t : d2Targets) {
                    if (t.msCan && !g_vci.hasMsCan) continue;
                    // Skip MS-CAN PJB 0x4F fallback if HS-CAN CEM (0x40/0x50) already responded
                    if (t.nodeId == 0x4F && t.msCan &&
                        std::find(respondedModules.begin(), respondedModules.end(), "CEM") != respondedModules.end()) {
                        continue;
                    }
                    std::vector<uint8_t> d2rx;
                    // Probe Volvo P1 2-byte DTC readout (0xAE 0x11) first
                    if (SendReceiveD2_Locked(t.msCan, t.nodeId, { 0xAE, 0x11 }, d2rx, 220) && d2rx.size() >= 2) {
                        if (d2rx[1] == 0xEE) {
                            if (t.nodeId == 0x4F && t.msCan) LatchReadOnlySession_Locked("PJB_0x4F_MS_CAN");
                            markResponded(t.name);
                            parseD2WordDtcs(t.name, d2rx, 0x11);
                            continue;
                        } else if (d2rx[1] == 0x7F) {
                            if (t.nodeId == 0x4F && t.msCan) LatchReadOnlySession_Locked("PJB_0x4F_MS_CAN");
                            markResponded(t.name);
                        }
                    }
                    d2rx.clear();
                    if (SendReceiveD2_Locked(t.msCan, t.nodeId, { 0xAE, 0x01 }, d2rx, 150) && d2rx.size() >= 2) {
                        if (d2rx[1] == 0xEE) {
                            markResponded(t.name);
                            parseD2WordDtcs(t.name, d2rx, 0x01);
                        } else if (d2rx[1] == 0x7F) {
                            // ECU responded on D2 bus; probe alternative 0xAE 0x02 and 0xAE 0x03 (bitfield)
                            markResponded(t.name);
                            std::vector<uint8_t> d2rx2;
                            if (SendReceiveD2_Locked(t.msCan, t.nodeId, { 0xAE, 0x02 }, d2rx2, 130) && d2rx2.size() >= 2 && d2rx2[1] == 0xEE) {
                                parseD2WordDtcs(t.name, d2rx2, 0x02);
                            } else {
                                std::vector<uint8_t> d2rx3;
                                if (SendReceiveD2_Locked(t.msCan, t.nodeId, { 0xAE, 0x03 }, d2rx3, 130) && d2rx3.size() >= 2 && d2rx3[1] == 0xEE) {
                                    parseD2Ae03BitfieldDtcs(t.name, d2rx3);
                                }
                            }
                        }
                    }
                }

                // C. Query Volvo P3/EUCD & UDS Modules via ISO 14229 ReadDTCByStatusMask (0x19 02 AF) on HS-CAN & MS-CAN
                struct UdsTarget { const char* name; uint32_t txId; uint32_t rxId; bool msCan; };
                const UdsTarget udsTargets[] = {
                    // HS-CAN (500 kbps)
                    { "ECM", 0x7E0, 0x7E8, false },
                    { "TCM", 0x7E1, 0x7E9, false },
                    { "CEM", 0x726, 0x72E, false },
                    { "BCM", 0x760, 0x768, false },
                    { "SRS", 0x737, 0x73F, false },
                    { "DIM", 0x720, 0x728, false },
                    { "SAS", 0x762, 0x76A, false },
                    { "DEM", 0x792, 0x79A, false },
                    // MS-CAN (125 kbps, Pins 3 & 11)
                    { "CCM", 0x733, 0x73B, true },
                    { "DDM", 0x740, 0x748, true },
                    { "PDM", 0x741, 0x749, true },
                    { "PAM", 0x736, 0x73E, true },
                    { "KVM", 0x731, 0x739, true }
                };
                for (const auto& t : udsTargets) {
                    if (t.msCan && !g_vci.hasMsCan) continue;
                    std::vector<uint8_t> rx;
                    if (SendReceiveIsoTpOnBus_Locked(t.msCan, t.txId, t.rxId, { 0x19, 0x02, 0xAF }, rx, 180)) {
                        if (!rx.empty() && rx[0] == 0x59) {
                            markResponded(t.name);
                            // UDS 0x59 02 <statusAvailMask> [DTC_H, DTC_M, DTC_L, Status]...
                            for (size_t idx = 3; idx + 3 < rx.size(); idx += 4) {
                                uint32_t dtcRaw = (rx[idx] << 16) | (rx[idx + 1] << 8) | rx[idx + 2];
                                if (dtcRaw == 0) continue;
                                char codeBuf[32];
                                sprintf(codeBuf, "%s-%04X", t.name, (dtcRaw >> 8) & 0xFFFF);
                                addDtc(codeBuf, t.name);
                            }
                        } else if (!rx.empty() && rx[0] == 0x7F) {
                            markResponded(t.name);
                        }
                    }
                }
            }
        }

        if (!hasHardware) {
            jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
        } else if (respondedModules.empty()) {
            jsonResp = "{\"success\":false,\"error\":\"CAN hattında hiçbir modül yanıt vermedi. Kontak Konum II açık ve OBD bağlantısı sağlam olmalıdır.\"}";
        } else {
            std::ostringstream ss;
            ss << "{\"success\":true,\"respondedModules\":[";
            for (size_t i = 0; i < respondedModules.size(); i++) {
                if (i > 0) ss << ",";
                ss << "\"" << respondedModules[i] << "\"";
            }
            ss << "],\"dtcs\":[";
            auto describeObdFallback = [](const std::string& code) -> std::string {
                if (code.length() == 5 && (code[0] == 'P' || code[0] == 'C' || code[0] == 'B' || code[0] == 'U')) {
                    if (code[0] == 'U') return "Standart OBD-II Ağ / CAN İletişim Arızası (" + code + ")";
                    if (code[0] == 'C') return "Standart OBD-II Şasi / ABS / Fren Arızası (" + code + ")";
                    if (code[0] == 'B') return "Standart OBD-II Gövde / Konfor Arızası (" + code + ")";
                    if (code[1] == '0' || code[1] == '2') {
                        if (code[2] == '1') return "Standart OBD-II Yakıt & Hava Ölçüm Sistemi (" + code + ")";
                        if (code[2] == '2') return "Standart OBD-II Enjeksiyon / Yakıt Sistemi (" + code + ")";
                        if (code[2] == '3') return "Standart OBD-II Ateşleme / Kızdırma Sistemi (" + code + ")";
                        if (code[2] == '4') return "Standart OBD-II Yardımcı Emisyon / EGR / DPF (" + code + ")";
                        if (code[2] == '5') return "Standart OBD-II Araç Hızı / Rölanti Kontrolü (" + code + ")";
                        if (code[2] == '6') return "Standart OBD-II ECM / Dahili Kontrol Devresi (" + code + ")";
                        if (code[2] == '7' || code[2] == '8') return "Standart OBD-II Şanzıman Kontrol Sistemi (" + code + ")";
                    }
                    return "Standart OBD-II Güç Aktarma Arıza Kodu (" + code + ")";
                }
                return "Teşhis Arıza Kodu (Katalogda özel açıklama yok)";
            };
            for (size_t i = 0; i < foundDtcs.size(); i++) {
                if (i > 0) ss << ",";
                std::string code = foundDtcs[i].first;
                std::string mod = foundDtcs[i].second;
                ResolvedDtcReference reference = ResolveDtcReference(code, mod);
                std::string descTr = reference.found ? reference.descTr : describeObdFallback(code);
                std::string descEn = reference.found ? reference.descEn :
                    ((code.length() == 5 && (code[0] == 'P' || code[0] == 'C' || code[0] == 'B' || code[0] == 'U'))
                        ? "Standard OBD-II diagnostic trouble code (" + code + ")"
                        : "Diagnostic trouble code (no specific catalog description)");
                ss << "{\"code\":\"" << EscapeJson(code) << "\",\"module\":\"" << EscapeJson(mod) << "\""
                   << ",\"desc\":\"" << EscapeJson(descTr) << "\""
                   << ",\"descTr\":\"" << EscapeJson(descTr) << "\",\"descEn\":\"" << EscapeJson(descEn) << "\""
                   << ",\"ref\":\"" << EscapeJson(reference.ref) << "\""
                   << ",\"source\":\"" << EscapeJson(reference.found ? reference.source : "OBD_GENERIC") << "\""
                   << ",\"matchCount\":" << reference.matches.size() << "}";
            }
            ss << "],\"message\":\"" << respondedModules.size() << " modül yanıt verdi; " << foundDtcs.size() << " arıza kodu bulundu.\"}";
            jsonResp = ss.str();
        }
    }
    // 4. Global DTC Clear (Real OBD Mode 04 + UDS 0x14 FF FF FF on ECM, CEM, BCM with Ack Verification)
    else if (endpoint == "/api/clear_dtc") {
        bool hasHardware = false;
        int ackCount = 0;
        std::vector<std::string> clearedModules;
        auto addCleared = [&](const std::string& mod) {
            if (std::find(clearedModules.begin(), clearedModules.end(), mod) == clearedModules.end()) {
                clearedModules.push_back(mod);
            }
        };
        {
            std::lock_guard<std::mutex> lock(g_vciMutex);
            hasHardware = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
            if (hasHardware) {
                std::vector<uint8_t> rx;
                // 1. OBD Mode 04 (29-bit & 11-bit -> ECM)
                if (SendReceiveIsoTp_Locked(0x18DB33F1, 0x18DA0000, { 0x04 }, rx, 300) && !rx.empty() && rx[0] == 0x44) {
                    ackCount++;
                    addCleared("ECM");
                } else if (SendReceiveIsoTp_Locked(0x7DF, 0x7E8, { 0x04 }, rx, 300) && !rx.empty() && rx[0] == 0x44) {
                    ackCount++;
                    addCleared("ECM");
                }

                // 2. Volvo D2 Service 0xAF (Clear DTCs -> 0xEF Ack) on HS-CAN & MS-CAN
                SendD2KeepAliveBurst_Locked();
                struct D2ClearTarget { const char* name; uint8_t nodeId; bool msCan; };
                const D2ClearTarget d2Clear[] = {
                    { "ECM", 0x7A, false }, { "ECM", 0x11, false }, { "BCM", 0x01, false },
                    { "TCM", 0x6E, false }, { "CEM", 0x40, false }, { "CEM", 0x50, false },
                    { "SAS", 0x02, false }, { "SAS", 0x1C, false }, { "DEM", 0x1A, false },
                    { "EPS", 0x30, false }, { "SWM", 0x49, false }, { "SWM", 0x48, false },
                    { "ADM", 0x0B, false }, { "ADM", 0x7B, false },
                    { "DIM", 0x51, true },  { "CCM", 0x29, true },  { "SRS", 0x58, true },
                    { "DDM", 0x43, true },  { "PDM", 0x44, true },  { "PDM", 0x45, true },  { "REM", 0x46, true },
                    { "UEM", 0x47, true },  { "ICM", 0x54, true },  { "PAM", 0x63, true },
                    { "PSM", 0x2E, true },  { "KVM", 0x57, true },
                    { "IAM", 0x72, true },  { "IAM", 0x64, true },  { "AUD", 0x6D, true }
                };
                for (const auto& t : d2Clear) {
                    if (t.msCan && !g_vci.hasMsCan) continue;
                    bool clearedThis = false;
                    for (int attempt = 0; attempt < 3; attempt++) {
                        std::vector<uint8_t> d2rx;
                        if (SendReceiveD2_Locked(t.msCan, t.nodeId, { 0xAF, 0x11 }, d2rx, 200) &&
                            d2rx.size() >= 2 && d2rx[1] == 0xEF) {
                            clearedThis = true;
                            break;
                        }
                        if (d2rx.size() >= 4 && d2rx[1] == 0x7F && d2rx[2] == 0xAF &&
                            (d2rx[3] == 0x83 || d2rx[3] == 0x21) && attempt + 1 < 3) {
                            SendD2KeepAliveBurst_Locked();
                            std::this_thread::sleep_for(std::chrono::milliseconds(250));
                            continue;
                        }
                        break;
                    }
                    if (!clearedThis) {
                        std::vector<uint8_t> d2rx;
                        if (SendReceiveD2_Locked(t.msCan, t.nodeId, { 0xAF }, d2rx, 160) &&
                            d2rx.size() >= 2 && d2rx[1] == 0xEF) {
                            clearedThis = true;
                        }
                    }
                    if (clearedThis) {
                        ackCount++;
                        addCleared(t.name);
                    }
                }

                // 3. UDS 0x14 FF FF FF (0x54 Ack) on HS-CAN & MS-CAN
                struct UdsClearTarget { const char* name; uint32_t txId; uint32_t rxId; bool msCan; };
                const UdsClearTarget udsClear[] = {
                    { "ECM", 0x7E0, 0x7E8, false }, { "TCM", 0x7E1, 0x7E9, false },
                    { "CEM", 0x726, 0x72E, false }, { "BCM", 0x760, 0x768, false },
                    { "SRS", 0x737, 0x73F, false }, { "DIM", 0x720, 0x728, false },
                    { "SAS", 0x762, 0x76A, false }, { "DEM", 0x792, 0x79A, false },
                    { "CCM", 0x733, 0x73B, true },  { "DDM", 0x740, 0x748, true },
                    { "PDM", 0x741, 0x749, true },  { "PAM", 0x736, 0x73E, true },
                    { "KVM", 0x731, 0x739, true }
                };
                for (const auto& t : udsClear) {
                    if (t.msCan && !g_vci.hasMsCan) continue;
                    if (SendReceiveIsoTpOnBus_Locked(t.msCan, t.txId, t.rxId, { 0x14, 0xFF, 0xFF, 0xFF }, rx, 200) && !rx.empty() && rx[0] == 0x54) {
                        ackCount++;
                        addCleared(t.name);
                    }
                }
            }
        }
        if (!hasHardware) {
            jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
        } else if (ackCount == 0) {
            jsonResp = "{\"success\":false,\"error\":\"Arıza silme komutu (OBD Mode 04 / D2 0xAF / UDS 0x14) hiçbir ECU tarafından onaylanmadı (Zaman aşımı veya reddedildi).\"}";
        } else {
            std::ostringstream cs;
            cs << "[";
            for (size_t i = 0; i < clearedModules.size(); i++) {
                if (i > 0) cs << ",";
                cs << "\"" << clearedModules[i] << "\"";
            }
            cs << "]";
            jsonResp = "{\"success\":true,\"ackModules\":" + std::to_string(clearedModules.size()) +
                       ",\"clearedModules\":" + cs.str() +
                       ",\"message\":\"Arıza kodları silme komutu onaylanan modüllerde tamamlandı (" + std::to_string(clearedModules.size()) + " modül).\"}";
        }
    }
    // 5. Freeze-Frame Snapshot Readout (Real OBD-II Mode 02)
    else if (endpoint == "/api/freeze_frame") {
        bool hasHardware = false;
        std::string ffCode = "";
        bool hasData = false;
        double rpm = 0.0, load = 0.0, coolant = 0.0, rail = 0.0, speed = 0.0, batt = 0.0;
        {
            std::lock_guard<std::mutex> lock(g_vciMutex);
            hasHardware = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
            if (hasHardware) {
                auto queryFfPid = [&](uint8_t pid, std::vector<uint8_t>& rxOut) -> bool {
                    if (SendReceiveIsoTp_Locked(0x7E0, 0x7E8, { 0x02, pid, 0x00 }, rxOut, 150) && rxOut.size() >= 4 && rxOut[0] == 0x42 && rxOut[1] == pid) return true;
                    if (SendReceiveIsoTp_Locked(0x18DB33F1, 0x18DA0000, { 0x02, pid, 0x00 }, rxOut, 150) && rxOut.size() >= 4 && rxOut[0] == 0x42 && rxOut[1] == pid) return true;
                    return false;
                };
                std::vector<uint8_t> rx;
                if (queryFfPid(0x02, rx) && rx.size() >= 5 && (rx[3] != 0 || rx[4] != 0)) {
                    uint8_t b1 = rx[3], b2 = rx[4];
                    char pfx = 'P';
                    if ((b1 & 0xC0) == 0x40) pfx = 'C';
                    else if ((b1 & 0xC0) == 0x80) pfx = 'B';
                    else if ((b1 & 0xC0) == 0xC0) pfx = 'U';
                    char buf[16];
                    sprintf(buf, "%c%02X%02X", pfx, (b1 & 0x3F), b2);
                    ffCode = buf;
                    hasData = true;

                    if (queryFfPid(0x0C, rx) && rx.size() >= 5) rpm = ((rx[3] * 256) + rx[4]) / 4.0;
                    if (queryFfPid(0x04, rx) && rx.size() >= 4) load = rx[3] * 100.0 / 255.0;
                    if (queryFfPid(0x05, rx) && rx.size() >= 4) coolant = (double)rx[3] - 40.0;
                    if (queryFfPid(0x23, rx) && rx.size() >= 5) rail = ((rx[3] * 256) + rx[4]) * 0.1;
                    if (queryFfPid(0x0D, rx) && rx.size() >= 4) speed = (double)rx[3];
                    if (queryFfPid(0x42, rx) && rx.size() >= 5) batt = ((rx[3] * 256) + rx[4]) / 1000.0;
                }
            }
        }
        if (!hasHardware) {
            jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
        } else if (!hasData) {
            jsonResp = "{\"success\":false,\"error\":\"Araç ECU hafızasında kayıtlı aktif Freeze-Frame (Arıza Anı) verisi bulunamadı.\"}";
        } else {
            std::ostringstream ss;
            ss << "{\"success\":true,\"snapshot\":{";
            ss << "\"code\":\"" << ffCode << "\",";
            ss << "\"rpm\":" << (int)rpm << ",";
            ss << "\"load_pct\":" << std::fixed << std::setprecision(1) << load << ",";
            ss << "\"coolant_temp\":" << (int)coolant << ",";
            ss << "\"fuel_pressure_bar\":" << std::fixed << std::setprecision(1) << rail << ",";
            ss << "\"speed_kmh\":" << (int)speed << ",";
            ss << "\"battery_v\":" << std::fixed << std::setprecision(1) << batt;
            ss << "}}";
            jsonResp = ss.str();
        }
    }
    // 6. DTC Reference Database Lookup (SERVICE variants, then verified legacy descriptions)
    else if (endpoint == "/api/lookup_dtc") {
        jsonResp = BuildDtcLookupResponse(body);
    }
    // 7. Live Data Telemetry Stream (100% REAL VEHICLE PIDs - No synthetic derivation)
    else if (endpoint == "/api/live_data") {
        bool hasHardware = false;
        {
            std::lock_guard<std::mutex> lock(g_vciMutex);
            hasHardware = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
        }

        if (!hasHardware) {
            jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
        } else {
            std::string reqMode = GetJsonString(body, "mode");
            bool fastMode = (reqMode == "tuning" || reqMode == "fast");
            ULONGLONG tStart = GetTickCount64();
            std::vector<uint8_t> rx;

            bool hasRpm = false, hasSpeed = false, hasCoolant = false, hasIat = false;
            bool hasAmbient = false, hasBatt = false, hasRail = false, hasBoost = false;
            bool hasLoad = false, hasThrottle = false, hasMaf = false, hasPedal = false;

            double rpm = 0.0, speed = 0.0, coolant = 0.0, iat = 0.0;
            double ambient = 0.0, batt = 0.0, rail = 0.0, boost = 0.0;
            double load = 0.0, throttle = 0.0, maf = 0.0, pedal = 0.0;

            // Core tuning PIDs (always queried in both standard and fast tuning mode)
            if (QueryObd2Pid(0x0C, rx) && rx.size() >= 5) { rpm = ((rx[3] * 256) + rx[4]) / 4.0; hasRpm = true; }
            if (QueryObd2Pid(0x0D, rx) && rx.size() >= 4) { speed = (double)rx[3]; hasSpeed = true; }
            if (QueryObd2Pid(0x0B, rx) && rx.size() >= 4) { boost = (double)rx[3] * 10.0; hasBoost = true; }
            if (QueryObd2Pid(0x23, rx) && rx.size() >= 5) { rail = ((rx[3] * 256) + rx[4]) * 0.1; hasRail = true; }
            if (QueryObd2Pid(0x10, rx) && rx.size() >= 5) { maf = ((rx[3] * 256) + rx[4]) / 100.0; hasMaf = true; }
            if (QueryObd2Pid(0x49, rx) && rx.size() >= 4) { pedal = (double)rx[3] * 100.0 / 255.0; hasPedal = true; }
            if (QueryObd2Pid(0x0F, rx) && rx.size() >= 4) { iat = (double)rx[3] - 40.0; hasIat = true; }

            if (!fastMode) {
                if (QueryObd2Pid(0x05, rx) && rx.size() >= 4) { coolant = (double)rx[3] - 40.0; hasCoolant = true; }
                if (QueryObd2Pid(0x46, rx) && rx.size() >= 4) { ambient = (double)rx[3] - 40.0; hasAmbient = true; }
                if (QueryObd2Pid(0x42, rx) && rx.size() >= 5) { batt = ((rx[3] * 256) + rx[4]) / 1000.0; hasBatt = true; }
                if (QueryObd2Pid(0x04, rx) && rx.size() >= 4) { load = (double)rx[3] * 100.0 / 255.0; hasLoad = true; }
                if (QueryObd2Pid(0x11, rx) && rx.size() >= 4) { throttle = (double)rx[3] * 100.0 / 255.0; hasThrottle = true; }
            }

            ULONGLONG pollMs = GetTickCount64() - tStart;
            std::ostringstream ss;
            ss << "{\"success\":true,\"mode\":\"" << (fastMode ? "tuning" : "full") << "\",\"poll_ms\":" << pollMs << ",\"metrics\":{";
            if (hasRpm) ss << "\"rpm\":" << (int)rpm << ","; else ss << "\"rpm\":null,";
            if (hasSpeed) ss << "\"speed_kmh\":" << (int)speed << ","; else ss << "\"speed_kmh\":null,";
            if (hasCoolant) ss << "\"coolant_temp\":" << (int)coolant << ","; else ss << "\"coolant_temp\":null,";
            if (hasAmbient) ss << "\"ambient_temp\":" << (int)ambient << ","; else ss << "\"ambient_temp\":null,";
            if (hasIat) ss << "\"intake_temp\":" << (int)iat << ","; else ss << "\"intake_temp\":null,";
            if (hasBatt) ss << "\"battery_voltage\":" << std::fixed << std::setprecision(1) << batt << ","; else ss << "\"battery_voltage\":null,";
            if (hasRail) ss << "\"rail_pressure\":" << std::fixed << std::setprecision(1) << rail << ","; else ss << "\"rail_pressure\":null,";
            if (hasBoost) ss << "\"boost_actual\":" << (int)boost << ","; else ss << "\"boost_actual\":null,";
            if (hasMaf) ss << "\"maf_gps\":" << std::fixed << std::setprecision(2) << maf << ","; else ss << "\"maf_gps\":null,";
            if (hasPedal) ss << "\"pedal_pos\":" << std::fixed << std::setprecision(1) << pedal << ","; else ss << "\"pedal_pos\":null,";
            if (hasLoad) ss << "\"engine_load\":" << std::fixed << std::setprecision(1) << load << ","; else ss << "\"engine_load\":null,";
            if (hasThrottle) ss << "\"throttle_pos\":" << std::fixed << std::setprecision(1) << throttle << ","; else ss << "\"throttle_pos\":null,";
            ss << "\"boost_target\":null,";
            ss << "\"fuel_temp\":null,";
            ss << "\"dpf_soot\":null,";
            ss << "\"dpf_diff_press\":null,";
            ss << "\"dpf_temp\":null,";
            ss << "\"trans_temp\":null,";
            ss << "\"gear_engaged\":null";
            ss << "}}";
            jsonResp = ss.str();
        }
    }
    // 8. Injector IMA Coding (Requires Real ECM UDS Response)
    else if (endpoint == "/api/read_ima") {
        bool hasHardware = false;
        std::vector<uint8_t> rx;
        bool ok = false;
        {
            std::lock_guard<std::mutex> lock(g_vciMutex);
            hasHardware = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
            if (hasHardware) {
                // Attempt Bosch EDC16 UDS DID 0xF1C1 / 0x0201 query on ECM 0x7E0
                ok = SendReceiveIsoTp_Locked(0x7E0, 0x7E8, { 0x22, 0x02, 0x01 }, rx, 250) && !rx.empty() && rx[0] == 0x62;
            }
        }
        if (!hasHardware) {
            jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
        } else if (!ok) {
            std::string nrc = FormatUdsNrc(rx);
            jsonResp = "{\"success\":false,\"error\":\"Enjektör IMA kodları ECM'den okunamadı" + (nrc.empty() ? " (ECU yanıt vermedi / özel UDS DID gerekiyor)." : (" (" + nrc + ").")) + "\"}";
        } else {
            std::string rawHex;
            for (size_t i = 3; i < rx.size(); i++) {
                if (i > 3) rawHex += " ";
                char b[4]; sprintf(b, "%02X", rx[i]);
                rawHex += b;
            }
            jsonResp = "{\"success\":true,\"rawImaHex\":\"" + rawHex + "\",\"ima\":[\"\",\"\",\"\",\"\"],\"message\":\"Ham IMA verisi okundu.\"}";
        }
    }
    else if (endpoint == "/api/write_ima") {
        bool hasHardware = false;
        std::vector<uint8_t> rx;
        bool ok = false;
        {
            std::lock_guard<std::mutex> lock(g_vciMutex);
            hasHardware = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
            if (hasHardware) {
                std::vector<uint8_t> req = { 0x2E, 0x02, 0x01 };
                for (int i = 1; i <= 5; i++) {
                    std::string code = GetJsonString(body, "cyl" + std::to_string(i));
                    if (!code.empty()) {
                        for (char c : code) req.push_back((uint8_t)c);
                    }
                }
                if (req.size() > 3) {
                    ok = SendReceiveIsoTp_Locked(0x7E0, 0x7E8, req, rx, 350) && !rx.empty() && rx[0] == 0x6E;
                }
            }
        }
        if (!hasHardware) {
            jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
        } else if (!ok) {
            std::string nrc = FormatUdsNrc(rx);
            jsonResp = "{\"success\":false,\"error\":\"Enjektör IMA yazma işlemi ECM tarafından onaylanmadı" + (nrc.empty() ? " (Güvenlik erişimi veya zaman aşımı)." : (" (" + nrc + ").")) + "\"}";
        } else {
            jsonResp = "{\"success\":true,\"message\":\"Enjektör IMA kodları ECM EEPROM'a yazıldı (0x6E onaylandı).\"}";
        }
    }
    // 9. VIN Read / Write (Real UDS 0x22 / 0x2E F1 90 + OBD Mode 09)
    else if (endpoint == "/api/read_vin") {
        std::string currentVin = "";
        {
            std::lock_guard<std::mutex> lock(g_vciMutex);
            if (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan) {
                currentVin = ReadPhysicalVin_Locked();
            }
        }
        if (!currentVin.empty()) {
            std::lock_guard<std::mutex> clk(g_carMutex);
            g_car.vin = currentVin;
            jsonResp = "{\"success\":true,\"vin\":\"" + currentVin + "\"}";
        } else {
            jsonResp = "{\"success\":false,\"error\":\"Araçtan şasi (VIN) numarası okunamadı. Kontak Konum II açık ve donanım bağlı olmalıdır.\"}";
        }
    }
    else if (endpoint == "/api/write_vin") {
        std::string newVin = GetJsonString(body, "vin");
        if (newVin.length() != 17) {
            jsonResp = "{\"success\":false,\"error\":\"VIN tam olarak 17 karakter olmalıdır.\"}";
        } else {
            bool hasHardware = false;
            bool ok = false;
            std::vector<uint8_t> rx;
            {
                std::lock_guard<std::mutex> lock(g_vciMutex);
                hasHardware = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
                if (hasHardware) {
                    std::vector<uint8_t> req = { 0x2E, 0xF1, 0x90 };
                    for (char c : newVin) req.push_back((uint8_t)c);
                    ok = SendReceiveIsoTp_Locked(0x7E0, 0x7E8, req, rx, 400) && !rx.empty() && rx[0] == 0x6E;
                }
            }
            if (!hasHardware) {
                jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
            } else if (!ok) {
                std::string nrc = FormatUdsNrc(rx);
                jsonResp = "{\"success\":false,\"error\":\"VIN yazma işlemi ECU tarafından reddedildi veya zaman aşımına uğradı" + (nrc.empty() ? "." : (" (" + nrc + ").")) + "\"}";
            } else {
                std::lock_guard<std::mutex> lock(g_carMutex);
                g_car.vin = newVin;
                jsonResp = "{\"success\":true,\"message\":\"VIN başarıyla ECU'ya yazıldı (0x6E onaylandı).\"}";
            }
        }
    }
    // 9b. Auto-Detect Vehicle Model from Real VIN
    else if (endpoint == "/api/auto_detect") {
        std::string vin = "";
        {
            std::lock_guard<std::mutex> lock(g_carMutex);
            vin = g_car.vin;
        }
        if (vin.empty()) {
            std::lock_guard<std::mutex> lock(g_vciMutex);
            if (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan) {
                vin = ReadPhysicalVin_Locked();
                if (!vin.empty()) {
                    std::lock_guard<std::mutex> clk(g_carMutex);
                    g_car.vin = vin;
                }
            }
        }

        if (vin.empty()) {
            jsonResp = "{\"success\":false,\"error\":\"Araçtan şasi (VIN) numarası okunamadı. Lütfen donanımı bağlayın ve kontağı Konum II yapın.\"}";
        } else {
            std::string model, platform, engineType, fuel;
            int cylinders, year;
            bool hasEPB, hasDPF, hasAWD, hasBMS;
            DecodeVolvoVinInfo(vin, model, platform, engineType, fuel, cylinders, hasEPB, hasDPF, hasAWD, hasBMS, year);
            {
                std::lock_guard<std::mutex> lock(g_carMutex);
                g_car.activePlatform = platform;
            }

            std::ostringstream ss;
            ss << "{\"success\":true"
               << ",\"vin\":\"" << vin << "\""
               << ",\"model\":\"" << model << "\""
               << ",\"platform\":\"" << platform << "\""
               << ",\"engineType\":\"" << engineType << "\""
               << ",\"fuel\":\"" << fuel << "\""
               << ",\"cylinders\":" << cylinders
               << ",\"year\":" << year
               << ",\"hasEPB\":" << (hasEPB ? "true" : "false")
               << ",\"hasDPF\":" << (hasDPF ? "true" : "false")
               << ",\"hasAWD\":" << (hasAWD ? "true" : "false")
               << ",\"hasBMS\":" << (hasBMS ? "true" : "false")
               << "}";
            jsonResp = ss.str();
        }
    }
    // 10. Service Routines (Dual-Bus HS/MS-CAN UDS 0x31 + Volvo D2 0xB2 with Ack Verification)
    else if (endpoint == "/api/service_routine") {
        bool hasHardware = false;
        bool hasMsCan = false;
        std::string routine = GetJsonString(body, "routine");
        if (IsServiceReferenceRoutine(routine)) {
            SendHttpResponse(sock, "application/json", BuildServiceReferenceOnlyResponse(routine));
            return;
        }
        std::string plat, vin;
        {
            std::lock_guard<std::mutex> lock(g_carMutex);
            plat = g_car.activePlatform;
            vin = g_car.vin;
        }

        if (routine == "epb_open" || routine == "epb_close") {
            if (plat != "P3") {
                jsonResp = "{\"success\":false,\"error\":\"NOT_APPLICABLE: Elektronik Park Freni (EPB) yalnızca P3 platformunda bulunur. Bu araç mekanik el freni kullanır.\"}";
                SendHttpResponse(sock, "application/json", jsonResp);
                return;
            }
        } else if (!vin.empty() && (routine == "dpf_regen" || routine == "fuel_bleed" || routine == "eta_adapt" || routine == "dem_oil")) {
            std::string m, p, et, fuel;
            int cyl = 4, yr = 2010;
            bool epb = false, dpf = true, awd = false, bms = false;
            DecodeVolvoVinInfo(vin, m, p, et, fuel, cyl, epb, dpf, awd, bms, yr);
            if (routine == "dpf_regen" && (fuel == "Petrol" || !dpf)) {
                jsonResp = "{\"success\":false,\"error\":\"NOT_APPLICABLE: DPF servis rejenerasyonu benzinli veya DPF'siz araçlarda kullanılamaz.\"}";
                SendHttpResponse(sock, "application/json", jsonResp);
                return;
            }
            if (routine == "fuel_bleed" && fuel == "Petrol") {
                jsonResp = "{\"success\":false,\"error\":\"NOT_APPLICABLE: Dizel yakıt sistemi hava alma rutini benzinli araçlarda kullanılamaz.\"}";
                SendHttpResponse(sock, "application/json", jsonResp);
                return;
            }
            if (routine == "eta_adapt" && fuel == "Diesel") {
                jsonResp = "{\"success\":false,\"error\":\"NOT_APPLICABLE: Gaz kelebeği (ETA) adaptasyonu benzinli motorlar içindir.\"}";
                SendHttpResponse(sock, "application/json", jsonResp);
                return;
            }
            if (routine == "dem_oil" && !awd) {
                jsonResp = "{\"success\":false,\"error\":\"NOT_APPLICABLE: Bu araç AWD (Haldex DEM) donanımına sahip görünmüyor.\"}";
                SendHttpResponse(sock, "application/json", jsonResp);
                return;
            }
        }

        bool useMsCan = false;
        uint8_t d2Node = 0;
        uint32_t txId = 0x7E0, rxId = 0x7E8;
        std::vector<uint8_t> cmd;
        if (routine == "dpf_regen") { txId = 0x7E0; rxId = 0x7E8; cmd = { 0x31, 0x01, 0x02, 0x01 }; }
        else if (routine == "sri_reset") { txId = 0x726; rxId = 0x72E; cmd = { 0x31, 0x01, 0xFF, 0x00 }; }
        else if (routine == "epb_open") { txId = 0x760; rxId = 0x768; cmd = { 0x31, 0x01, 0xD0, 0x01 }; }
        else if (routine == "epb_close") { txId = 0x760; rxId = 0x768; cmd = { 0x31, 0x01, 0xD0, 0x02 }; }
        else if (routine == "sas_calib") { txId = 0x760; rxId = 0x768; cmd = { 0x31, 0x01, 0x30, 0x00 }; }
        else if (routine == "bms_reset") { txId = 0x726; rxId = 0x72E; cmd = { 0x31, 0x01, 0x04, 0x01 }; }
        else if (routine == "tcm_adapt") { txId = 0x7E1; rxId = 0x7E9; cmd = { 0x31, 0x01, 0x01, 0x01 }; }
        else if (routine == "fuel_bleed") { txId = 0x7E0; rxId = 0x7E8; cmd = { 0x31, 0x01, 0x03, 0x01 }; }
        else if (routine == "eta_adapt") { txId = 0x7E0; rxId = 0x7E8; cmd = { 0x31, 0x01, 0x05, 0x01 }; }
        else if (routine == "dem_oil") { txId = 0x792; rxId = 0x79A; cmd = { 0x31, 0x01, 0x06, 0x01 }; }
        else if (routine == "ccm_calib") { useMsCan = true; d2Node = 0x29; txId = 0x733; rxId = 0x73B; cmd = { 0x31, 0x01, 0x01, 0x01 }; }

        if (cmd.empty()) {
            jsonResp = "{\"success\":false,\"error\":\"Bilinmeyen servis rutini: [" + EscapeJson(routine) + "].\"}";
            SendHttpResponse(sock, "application/json", jsonResp);
            return;
        }

        std::vector<uint8_t> rx;
        bool ok = false;
        bool okViaD2 = false;
        {
            std::lock_guard<std::mutex> lock(g_vciMutex);
            hasHardware = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
            hasMsCan = g_vci.hasMsCan;
            if (hasHardware && (!useMsCan || hasMsCan)) {
                std::vector<uint8_t> sessRx;
                SendReceiveIsoTpOnBus_Locked(useMsCan, txId, rxId, { 0x10, 0x03 }, sessRx, 200);
                ok = SendReceiveIsoTpOnBus_Locked(useMsCan, txId, rxId, cmd, rx, 350) && !rx.empty() && rx[0] == 0x71;
                if (!ok && d2Node != 0) {
                    std::vector<uint8_t> d2rx;
                    if (SendReceiveD2_Locked(useMsCan, d2Node, { 0xB2, 0x01 }, d2rx, 300) && d2rx.size() >= 2 && d2rx[1] == 0xF2) {
                        ok = true;
                        okViaD2 = true;
                    }
                }
            }
        }
        if (!hasHardware) {
            jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
        } else if (useMsCan && !hasMsCan) {
            jsonResp = "{\"success\":false,\"error\":\"NOT_SUPPORTED_ON_BUS: CCM klima modülü MS-CAN (125 kbps, Pin 3/11) hattındadır; bağlı adaptörde MS-CAN kanalı açılamadı.\"}";
        } else if (!ok) {
            std::string nrc = FormatUdsNrc(rx);
            jsonResp = "{\"success\":false,\"error\":\"Servis rutini [" + EscapeJson(routine) + "] ECU tarafından onaylanmadı" + (nrc.empty() ? " (Zaman aşımı veya yanıt alınamadı)." : (" (" + nrc + ").")) + "\"}";
        } else {
            jsonResp = "{\"success\":true,\"routine\":\"" + EscapeJson(routine) + "\",\"message\":\"Servis rutini [" + EscapeJson(routine) + "] ECU tarafından onaylandı (" + (okViaD2 ? "Volvo D2 0xF2" : "UDS 0x71") + ").\"}";
        }
    }
    // 11. Actuator Test (Dual-Bus HS/MS-CAN UDS 0x2F + Volvo D2 0xB2)
    else if (endpoint == "/api/actuator") {
        bool hasHardware = false;
        bool hasMsCan = false;
        std::string name = GetJsonString(body, "name");
        std::string action = GetJsonString(body, "action");
        std::string ecu = GetJsonString(body, "ecu");
        std::string hexSpec = GetJsonString(body, "hex");

        bool useMsCan = false;
        uint8_t d2Node = 0;
        bool d2MsCan = false;
        uint32_t txId = 0, rxId = 0;
        if (ecu == "ECM" || ecu.empty()) { txId = 0x7E0; rxId = 0x7E8; }
        else if (ecu == "CEM") { txId = 0x726; rxId = 0x72E; }
        else if (ecu == "BCM") { txId = 0x760; rxId = 0x768; }
        else if (ecu == "TCM") { txId = 0x7E1; rxId = 0x7E9; }
        else if (ecu == "DIM") { txId = 0x720; rxId = 0x728; useMsCan = false; d2Node = 0x51; d2MsCan = true; }
        else if (ecu == "CCM") { txId = 0x733; rxId = 0x73B; useMsCan = true; d2Node = 0x29; d2MsCan = true; }
        else {
            jsonResp = "{\"success\":false,\"error\":\"Desteklenmeyen aktüatör ECU hedefi: [" + EscapeJson(ecu) + "].\"}";
            SendHttpResponse(sock, "application/json", jsonResp);
            return;
        }

        // Case-insensitive OFF/STOP detection -> 0x00 ReturnControlToECU, ON -> 0x03 ShortTermAdjustment
        std::string actLower = action;
        std::transform(actLower.begin(), actLower.end(), actLower.begin(), [](unsigned char c){ return (char)std::tolower(c); });
        uint8_t ctrlOption = (actLower.find("stop") != std::string::npos || actLower.find("off") != std::string::npos) ? 0x00 : 0x03;

        // Derive per-actuator UDS 0x2F IOID from hexSpec (e.g. "... / 2F 02 03" -> 0x0002) or actuator name
        uint16_t ioid = 0x0101;
        size_t pos2f = hexSpec.find("2F");
        if (pos2f == std::string::npos) pos2f = hexSpec.find("2f");
        if (pos2f != std::string::npos) {
            std::istringstream hss(hexSpec.substr(pos2f + 2));
            std::string bHi, bLo;
            if (hss >> bHi >> bLo) {
                uint8_t hi = (uint8_t)strtoul(bHi.c_str(), NULL, 16);
                uint8_t lo = (uint8_t)strtoul(bLo.c_str(), NULL, 16);
                ioid = (uint16_t)((hi << 8) | lo);
            }
        } else {
            if (name.find("Fan") != std::string::npos) ioid = 0x0102;
            else if (name.find("Fuel Pump") != std::string::npos) ioid = 0x0201;
            else if (name.find("EGR") != std::string::npos) ioid = 0x1064;
            else if (name.find("Turbo") != std::string::npos) ioid = 0x1264;
            else if (name.find("Horn") != std::string::npos) ioid = 0x3001;
            else if (name.find("Headlamp") != std::string::npos) ioid = 0x3101;
            else if (name.find("ABS") != std::string::npos) ioid = 0x4001;
        }

        std::vector<uint8_t> rx;
        bool ok = false;
        bool okViaD2 = false;
        {
            std::lock_guard<std::mutex> lock(g_vciMutex);
            hasHardware = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
            hasMsCan = g_vci.hasMsCan;
            if (hasHardware && (!useMsCan || hasMsCan)) {
                std::vector<uint8_t> sessRx;
                SendReceiveIsoTpOnBus_Locked(useMsCan, txId, rxId, { 0x10, 0x03 }, sessRx, 150);
                uint8_t hi = (uint8_t)((ioid >> 8) & 0xFF);
                uint8_t lo = (uint8_t)(ioid & 0xFF);
                std::vector<uint8_t> cmd = (ctrlOption == 0x00)
                    ? std::vector<uint8_t>{ 0x2F, hi, lo, 0x00 }
                    : std::vector<uint8_t>{ 0x2F, hi, lo, 0x03, 0xFF };
                ok = SendReceiveIsoTpOnBus_Locked(useMsCan, txId, rxId, cmd, rx, 250) && !rx.empty() && rx[0] == 0x6F;
                if (!ok && d2Node != 0 && (!d2MsCan || hasMsCan)) {
                    std::vector<uint8_t> d2rx;
                    if (SendReceiveD2_Locked(d2MsCan, d2Node, { 0xB2, hi, lo, ctrlOption }, d2rx, 250) && d2rx.size() >= 2 && d2rx[1] == 0xF2) {
                        ok = true;
                        okViaD2 = true;
                    }
                }
            }
        }
        if (!hasHardware) {
            jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
        } else if (useMsCan && !hasMsCan) {
            jsonResp = "{\"success\":false,\"error\":\"NOT_SUPPORTED_ON_BUS: [" + EscapeJson(ecu) + "] modülü MS-CAN (125 kbps, Pin 3/11) hattındadır; bağlı adaptörde MS-CAN kanalı açılamadı.\"}";
        } else if (!ok) {
            std::string nrc = FormatUdsNrc(rx);
            jsonResp = "{\"success\":false,\"error\":\"Aktüatör komutu [" + EscapeJson(name) + "] ECU tarafından onaylanmadı" + (nrc.empty() ? " (Zaman aşımı veya yanıt alınamadı)." : (" (" + nrc + ").")) + "\"}";
        } else {
            jsonResp = "{\"success\":true,\"actuator\":\"" + EscapeJson(name) + "\",\"status\":\"" + EscapeJson(action) + "\",\"message\":\"Aktüatör komutu ECU tarafından onaylandı (" + (okViaD2 ? "Volvo D2 0xF2" : "UDS 0x6F") + ").\"}";
        }
    }
    // 12. ECU Identity Readout (Dual-Bus HS/MS-CAN UDS 0x22 + Volvo D2 0xB9 Fallback)
    else if (endpoint == "/api/read_ident" || endpoint == "/api/read_all_ident") {
        struct IdentTarget {
            const char* name;
            uint32_t udsTx;
            uint32_t udsRx;
            bool udsMsCan;
            uint8_t d2Node1;
            uint8_t d2Node2;
            bool d2MsCan;
        };
        const IdentTarget allTargets[] = {
            { "ECM", 0x7E0, 0x7E8, false, 0x7A, 0x11, false },
            { "CEM", 0x726, 0x72E, false, 0x40, 0x50, false },
            { "TCM", 0x7E1, 0x7E9, false, 0x6E, 0x00, false },
            { "BCM", 0x760, 0x768, false, 0x01, 0x00, false },
            { "SRS", 0x737, 0x73F, false, 0x58, 0x00, true  },
            { "DIM", 0x720, 0x728, false, 0x51, 0x00, true  },
            { "SAS", 0x762, 0x76A, false, 0x02, 0x1C, false },
            { "DEM", 0x792, 0x79A, false, 0x1A, 0x00, false },
            { "CCM", 0x733, 0x73B, true,  0x29, 0x00, true  },
            { "DDM", 0x740, 0x748, true,  0x43, 0x00, true  },
            { "PDM", 0x741, 0x749, true,  0x44, 0x45, true  },
            { "KVM", 0x731, 0x739, true,  0x57, 0x00, true  },
            { "EPS", 0x730, 0x738, false, 0x30, 0x00, false },
            { "ICM", 0x725, 0x72D, true,  0x54, 0x00, true  },
            { "PAM", 0x736, 0x73E, true,  0x63, 0x62, true  },
            { "SWM", 0x710, 0x718, false, 0x49, 0x48, false },
            { "ADM", 0x7E2, 0x7EA, false, 0x0B, 0x7B, false },
            { "IAM", 0x727, 0x72F, true,  0x72, 0x64, true  },
            { "AUD", 0x782, 0x78A, true,  0x6D, 0x00, true  }
        };

        auto formatIdentBytes = [](const std::vector<uint8_t>& buf, size_t startIdx) -> std::string {
            std::string ascii;
            size_t printable = 0, total = 0;
            for (size_t i = startIdx; i < buf.size(); i++) {
                uint8_t c = buf[i];
                if (c == 0x00 || c == 0xFF) continue;
                total++;
                if (c >= 0x20 && c <= 0x7E) {
                    printable++;
                    ascii += (char)c;
                }
            }
            while (!ascii.empty() && ascii.front() == ' ') ascii.erase(ascii.begin());
            while (!ascii.empty() && ascii.back() == ' ') ascii.pop_back();
            if (!ascii.empty() && printable * 2 >= total) return ascii;
            std::string hex;
            for (size_t i = startIdx; i < buf.size() && i < startIdx + 16; i++) {
                if (i > startIdx) hex += " ";
                char b[4]; sprintf(b, "%02X", buf[i]);
                hex += b;
            }
            return hex;
        };

        auto queryOneIdent_Locked = [&](const IdentTarget& t, std::string& partNumber, std::string& hwVer, std::string& swVer, std::string& serial, int timeoutMs) -> bool {
            bool alive = false;
            // 1. Try UDS 0x22 on target's bus
            if (!t.udsMsCan || g_vci.hasMsCan) {
                auto readUdsDid = [&](uint16_t did) -> std::string {
                    std::vector<uint8_t> rx;
                    uint8_t hi = (uint8_t)((did >> 8) & 0xFF), lo = (uint8_t)(did & 0xFF);
                    if (SendReceiveIsoTpOnBus_Locked(t.udsMsCan, t.udsTx, t.udsRx, { 0x22, hi, lo }, rx, timeoutMs) && rx.size() > 3 && rx[0] == 0x62) {
                        alive = true;
                        return formatIdentBytes(rx, 3);
                    }
                    return "";
                };
                partNumber = readUdsDid(0xF187);
                if (partNumber.empty()) partNumber = readUdsDid(0xF111);
                if (alive) {
                    hwVer = readUdsDid(0xF191);
                    if (hwVer.empty()) hwVer = readUdsDid(0xF193);
                    swVer = readUdsDid(0xF195);
                    if (swVer.empty()) swVer = readUdsDid(0xF194);
                    serial = readUdsDid(0xF18C);
                    if (serial.empty()) serial = readUdsDid(0xF190);
                    return true;
                }
            }
            // 2. Fall back to Volvo D2-on-CAN 0xB9 (Read Identification Block) on target's D2 bus
            if (!t.d2MsCan || g_vci.hasMsCan) {
                auto decodeVolvoBcdPart = [](const std::vector<uint8_t>& buf, size_t bcdOff, size_t bcdLen, size_t asciiOff, size_t asciiLen) -> std::string {
                    return DecodeVolvoBcdPartNumber(buf, bcdOff, bcdLen, asciiOff, asciiLen);
                };

                auto queryD2IdentNode = [&](bool useMsCan, uint8_t nodeAddr, const std::string& d2HwLabel) -> bool {
                    std::vector<uint8_t> d2rxF0;
                    if (SendReceiveD2_Locked(useMsCan, nodeAddr, { 0xB9, 0xF0 }, d2rxF0, timeoutMs) && d2rxF0.size() >= 11 && d2rxF0[1] == 0xF9) {
                        alive = true;
                        partNumber = decodeVolvoBcdPart(d2rxF0, 3, 5, 8, 3);
                        if (partNumber.empty()) partNumber = formatIdentBytes(d2rxF0, 3);
                        std::string diagNo = (d2rxF0.size() >= 18) ? decodeVolvoBcdPart(d2rxF0, 11, 4, 15, 3) : "";

                        std::vector<uint8_t> d2rxF5;
                        std::string swParts;
                        if (SendReceiveD2_Locked(useMsCan, nodeAddr, { 0xB9, 0xF5 }, d2rxF5, timeoutMs) && d2rxF5.size() >= 11 && d2rxF5[1] == 0xF9) {
                            for (size_t off = 3; off + 8 <= d2rxF5.size(); off += 12) {
                                std::string swItem = decodeVolvoBcdPart(d2rxF5, off, 5, off + 5, 3);
                                if (!swItem.empty()) {
                                    if (!swParts.empty()) swParts += ", ";
                                    swParts += swItem;
                                }
                            }
                        }
                        if (!diagNo.empty() && !swParts.empty()) swVer = diagNo + " | SW: " + swParts;
                        else if (!diagNo.empty()) swVer = diagNo;
                        else swVer = swParts;

                        std::vector<uint8_t> d2rxSer;
                        if (SendReceiveD2_Locked(useMsCan, nodeAddr, { 0xB9, 0xFA }, d2rxSer, timeoutMs) && d2rxSer.size() > 3 && d2rxSer[1] == 0xF9) {
                            serial = formatIdentBytes(d2rxSer, 3);
                        } else if (SendReceiveD2_Locked(useMsCan, nodeAddr, { 0xB9, 0xF8 }, d2rxSer, timeoutMs) && d2rxSer.size() > 3 && d2rxSer[1] == 0xF9) {
                            serial = formatIdentBytes(d2rxSer, 3);
                        }
                        hwVer = d2HwLabel;
                        return true;
                    }

                    auto readD2Block = [&](uint8_t blk) -> std::string {
                        std::vector<uint8_t> d2rx;
                        if (SendReceiveD2_Locked(useMsCan, nodeAddr, { 0xB9, blk }, d2rx, timeoutMs) && d2rx.size() > 3 && d2rx[1] == 0xF9) {
                            alive = true;
                            return formatIdentBytes(d2rx, 3);
                        }
                        return "";
                    };
                    partNumber = readD2Block(0x00);
                    if (partNumber.empty()) partNumber = readD2Block(0xF1);
                    if (alive) {
                        swVer = readD2Block(0x01);
                        if (swVer.empty()) swVer = readD2Block(0xF1);
                        hwVer = d2HwLabel;
                        return true;
                    }
                    return false;
                };

                const uint8_t nodes[2] = { t.d2Node1, t.d2Node2 };
                for (int n = 0; n < 2; n++) {
                    if (nodes[n] == 0) continue;
                    char nodeHex[8]; sprintf(nodeHex, "%02X", nodes[n]);
                    std::string d2HwLabel = std::string("D2 Node 0x") + nodeHex + (t.d2MsCan ? " (MS-CAN)" : " (HS-CAN)");
                    if (queryD2IdentNode(t.d2MsCan, nodes[n], d2HwLabel)) return true;
                }
                // Read-only MS-CAN fallback for MY2011-2012 P1 PJB (0x4F) when HS-CAN CEM (0x40/0x50) does not answer
                if (!alive && strcmp(t.name, "CEM") == 0 && g_vci.hasMsCan) {
                    if (queryD2IdentNode(true, 0x4F, "D2 Node 0x4F (MS-CAN · PJB Read-Only)")) {
                        LatchReadOnlySession_Locked("PJB_0x4F_MS_CAN");
                        return true;
                    }
                }
            }
            return false;
        };

        if (endpoint == "/api/read_ident") {
            std::string ecu = GetJsonString(body, "ecu");
            if (ecu.empty()) ecu = "ECM";

            const IdentTarget* foundTarget = NULL;
            for (const auto& t : allTargets) {
                if (ecu == t.name) { foundTarget = &t; break; }
            }
            if (!foundTarget) {
                jsonResp = "{\"success\":false,\"error\":\"Desteklenmeyen ECU kimlik hedefi: [" + EscapeJson(ecu) + "].\"}";
                SendHttpResponse(sock, "application/json", jsonResp);
                return;
            }

            bool hasHardware = false;
            bool anyResponded = false;
            std::string partNumber = "", hwVer = "", swVer = "", serial = "";
            {
                std::lock_guard<std::mutex> lock(g_vciMutex);
                hasHardware = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
                if (hasHardware) {
                    anyResponded = queryOneIdent_Locked(*foundTarget, partNumber, hwVer, swVer, serial, 240);
                }
            }
            if (!hasHardware) {
                jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
            } else if (!anyResponded) {
                jsonResp = "{\"success\":false,\"error\":\"[" + EscapeJson(ecu) + "] modülü UDS 0x22 veya Volvo D2 0xB9 kimlik sorgusuna yanıt vermedi.\"}";
            } else {
                std::ostringstream ss;
                ss << "{\"success\":true,\"ident\":{";
                ss << "\"module\":\"" << EscapeJson(ecu) << "\",";
                ss << "\"partNumber\":\"" << EscapeJson(partNumber.empty() ? "N/A" : partNumber) << "\",";
                ss << "\"hwVersion\":\"" << EscapeJson(hwVer.empty() ? "N/A" : hwVer) << "\",";
                ss << "\"swVersion\":\"" << EscapeJson(swVer.empty() ? "N/A" : swVer) << "\",";
                ss << "\"serial\":\"" << EscapeJson(serial.empty() ? "N/A" : serial) << "\",";
                ss << "\"date\":\"N/A\"";
                ss << "}}";
                jsonResp = ss.str();
            }
        } else {
            bool hasHardware = false;
            std::vector<std::string> modJsons;
            {
                std::lock_guard<std::mutex> lock(g_vciMutex);
                hasHardware = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
                if (hasHardware) {
                    for (const auto& t : allTargets) {
                        std::string pn, hw, sw, ser;
                        if (queryOneIdent_Locked(t, pn, hw, sw, ser, 260)) {
                            std::ostringstream ms;
                            ms << "{\"module\":\"" << t.name
                               << "\",\"partNumber\":\"" << EscapeJson(pn.empty() ? "N/A" : pn)
                               << "\",\"hw\":\"" << EscapeJson(hw.empty() ? "N/A" : hw)
                               << "\",\"sw\":\"" << EscapeJson(sw.empty() ? "N/A" : sw)
                               << "\",\"serial\":\"" << EscapeJson(ser.empty() ? "N/A" : ser) << "\"}";
                            modJsons.push_back(ms.str());
                        }
                    }
                }
            }
            if (!hasHardware) {
                jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
            } else if (modJsons.empty()) {
                jsonResp = "{\"success\":false,\"error\":\"Hiçbir modül UDS 0x22 veya Volvo D2 0xB9 kimlik sorgusuna yanıt vermedi.\"}";
            } else {
                std::ostringstream ss;
                ss << "{\"success\":true,\"modules\":[";
                for (size_t i = 0; i < modJsons.size(); i++) {
                    if (i > 0) ss << ",";
                    ss << modJsons[i];
                }
                ss << "]}";
                jsonResp = ss.str();
            }
        }
    }
    // 13. Terminal Frame Send (Dual-Bus HS-CAN 500k + MS-CAN 125k + K-Line ISO9141)
    else if (endpoint == "/api/terminal_send") {
        std::string bus = GetJsonString(body, "bus");
        std::string targetStr = GetJsonString(body, "target");
        std::string payloadStr = GetJsonString(body, "payload");

        bool isHs = (bus.empty() || bus == "HS-CAN" || bus == "HS_CAN");
        bool isMs = (bus == "MS-CAN" || bus == "MS_CAN");
        bool isKLine = (bus == "KLINE" || bus == "K-LINE" || bus == "K-Line");

        bool hasHardware = false, hasMsCan = false, hasKLine = false;
        {
            std::lock_guard<std::mutex> lock(g_vciMutex);
            hasHardware = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
            hasMsCan = g_vci.hasMsCan;
            hasKLine = g_vci.hasKLine;
        }
        if (!hasHardware) {
            jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
        } else if (!isHs && !isMs && !isKLine) {
            jsonResp = "{\"success\":false,\"error\":\"Desteklenmeyen veri yolu: [" + EscapeJson(bus) + "]. Geçerli seçenekler: HS-CAN, MS-CAN, K-Line.\"}";
        } else if (isMs && !hasMsCan) {
            jsonResp = "{\"success\":false,\"error\":\"MS-CAN (125 kbps, Pin 3/11) kanalı bu adaptörde aktif değil.\"}";
        } else if (isKLine && !hasKLine) {
            jsonResp = "{\"success\":false,\"error\":\"K-Line (ISO9141 10.4k, Pin 7) kanalı bu adaptörde aktif değil.\"}";
        } else {
            uint32_t targetId = 0x7E0;
            if (!targetStr.empty()) {
                targetId = (uint32_t)strtoul(targetStr.c_str(), NULL, 0);
            }

            std::vector<uint8_t> txBytes;
            std::istringstream iss(payloadStr);
            std::string hexByte;
            while (iss >> hexByte) {
                uint8_t b = (uint8_t)strtoul(hexByte.c_str(), NULL, 16);
                txBytes.push_back(b);
            }

            if (txBytes.empty()) {
                jsonResp = "{\"success\":false,\"error\":\"Geçerli hexadecimal veri (payload) girilmelidir.\"}";
                SendHttpResponse(sock, "application/json", jsonResp);
                return;
            }

            std::string replyHex = "";
            {
                std::lock_guard<std::mutex> lock(g_vciMutex);
                if (isKLine) {
                    DrainRxBufferOnChannel_Locked(g_vci.channelKLine);
                    PASSTHRU_MSG tx;
                    memset(&tx, 0, sizeof(tx));
                    tx.ProtocolID = ISO9141;
                    tx.DataSize = (unsigned long)(txBytes.size() > 4128 ? 4128 : txBytes.size());
                    for (unsigned long i = 0; i < tx.DataSize; i++) tx.Data[i] = txBytes[i];

                    unsigned long sent = 1;
                    if (g_vci.PassThruWriteMsgs(g_vci.channelKLine, &tx, &sent, 250) == STATUS_NOERROR) {
                        auto start = std::chrono::steady_clock::now();
                        while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count() < 350) {
                            PASSTHRU_MSG rx[10];
                            unsigned long numRx = 10;
                            if (g_vci.PassThruReadMsgs(g_vci.channelKLine, rx, &numRx, 50) == STATUS_NOERROR && numRx > 0) {
                                for (unsigned long r = 0; r < numRx; r++) {
                                    if (rx[r].DataSize == 0) continue;
                                    std::ostringstream oss;
                                    oss << "[K-Line] ";
                                    for (unsigned long b = 0; b < rx[r].DataSize; b++) {
                                        if (b > 0) oss << " ";
                                        oss << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << (int)rx[r].Data[b];
                                    }
                                    replyHex = oss.str();
                                    break;
                                }
                                if (!replyHex.empty()) break;
                            }
                        }
                    }
                } else {
                    unsigned long chan = isMs ? g_vci.channelMsCan : g_vci.channelHsCan;
                    unsigned long proto = isMs ? g_vci.msProtocol : g_vci.hsProtocol;
                    DrainRxBufferOnChannel_Locked(chan);

                    PASSTHRU_MSG tx;
                    PackCanFrame(tx, targetId, txBytes.data(), txBytes.size(), proto);

                    unsigned long sent = 1;
                    if (g_vci.PassThruWriteMsgs(chan, &tx, &sent, 200) == STATUS_NOERROR) {
                        auto start = std::chrono::steady_clock::now();
                        while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count() < 300) {
                            PASSTHRU_MSG rx[20];
                            unsigned long numRx = 20;
                            if (g_vci.PassThruReadMsgs(chan, rx, &numRx, 50) == STATUS_NOERROR && numRx > 0) {
                                for (unsigned long r = 0; r < numRx; r++) {
                                    if (rx[r].DataSize < 5) continue;
                                    uint32_t rxId = ((uint32_t)rx[r].Data[0] << 24) | ((uint32_t)rx[r].Data[1] << 16) | ((uint32_t)rx[r].Data[2] << 8) | (uint32_t)rx[r].Data[3];
                                    if (targetId == 0x000FFFFE && (rxId & 1U) == 0) continue;
                                    if (rxId == targetId) continue;
                                    std::ostringstream oss;
                                    oss << "[0x" << std::hex << std::uppercase << rxId << "] ";
                                    for (unsigned long b = 4; b < rx[r].DataSize; b++) {
                                        if (b > 4) oss << " ";
                                        oss << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << (int)rx[r].Data[b];
                                    }
                                    replyHex = oss.str();
                                    break;
                                }
                                if (!replyHex.empty()) break;
                            }
                        }
                    }
                }
            }

            if (replyHex.empty()) {
                replyHex = "Zaman Aşımı (ECU Yanıt Vermedi / Timeout)";
            }

            std::ostringstream ss;
            ss << "{\"success\":true,\"bus\":\"" << EscapeJson(bus.empty() ? "HS-CAN" : bus)
               << "\",\"target\":\"" << EscapeJson(targetStr)
               << "\",\"reply\":\"" << EscapeJson(replyHex) << "\"}";
            jsonResp = ss.str();
        }
    }
    // 14. CEM Configuration (Live D2/UDS + Verified Local Backup + Atomic P1 Sector-0 Writer)
    else if (endpoint == "/api/read_coding") {
        bool useLocalBackup = GetJsonBool(body, "useLocalBackup", false);
        bool cemResponded = false;
        bool readOnlyVariant = false;
        bool doubleReadVerified = false;
        bool pjbIntegrityFailed = false;
        std::string pjbIntegrityErr = "";
        bool sessionRo = false;
        std::string sessionRoReason = "";
        std::string sourceStr = "offline_catalog_defaults";
        std::string ccProtocol = "";
        std::string vehInfoHex = "";
        std::string backupPath = "";
        std::vector<uint8_t> rawCcBytes;

        if (!useLocalBackup) {
            std::lock_guard<std::mutex> vlock(g_vciMutex);
            if (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan) {
                // Priority 1: Volvo P1/P2 D2-on-CAN Read CarConfig (0xB9 0xFC) + Vehicle Info (0xB9 0xFB)
                SendD2KeepAliveBurst_Locked();
                const uint8_t cemNodes[2] = { 0x50, 0x40 };
                for (int i = 0; i < 2; i++) {
                    std::vector<uint8_t> rxCcd;
                    if (SendReceiveD2_Locked(false, cemNodes[i], { 0xB9, 0xFC }, rxCcd, 750) && rxCcd.size() > 5 && rxCcd[1] == 0xF9 && rxCcd[2] == 0xFC) {
                        cemResponded = true;
                        sourceStr = "cem_ecu";
                        rawCcBytes.assign(rxCcd.begin() + 3, rxCcd.end());
                        ccProtocol = (cemNodes[i] == 0x50) ? "Volvo D2 0xB9 0xFC (CEM 0x50)" : "Volvo D2 0xB9 0xFC (CEM 0x40)";

                        std::vector<uint8_t> rxInfo;
                        if (SendReceiveD2_Locked(false, cemNodes[i], { 0xB9, 0xFB }, rxInfo, 400) && rxInfo.size() > 3 && rxInfo[1] == 0xF9 && rxInfo[2] == 0xFB) {
                            for (size_t k = 3; k < rxInfo.size(); k++) {
                                char b[4]; sprintf(b, "%02X", rxInfo[k]);
                                vehInfoHex += b;
                            }
                        }
                        break;
                    }
                }

                // Priority 1b: MY2011-2012 P1 PJB fallback on MS-CAN 125 kbps (D2 0x4F, strictly read-only + exact 142B + double-read)
                if (!cemResponded && g_vci.hasMsCan) {
                    std::vector<uint8_t> rxCcd1, rxCcd2;
                    if (SendReceiveD2_Locked(true, 0x4F, { 0xB9, 0xFC }, rxCcd1, 800) &&
                        rxCcd1.size() >= 3 && rxCcd1[1] == 0xF9 && rxCcd1[2] == 0xFC) {
                        LatchReadOnlySession_Locked("PJB_0x4F_MS_CAN");
                        readOnlyVariant = true;
                        std::vector<uint8_t> cc1(rxCcd1.begin() + 3, rxCcd1.end());
                        if (!SendReceiveD2_Locked(true, 0x4F, { 0xB9, 0xFC }, rxCcd2, 800) ||
                            rxCcd2.size() < 3 || rxCcd2[1] != 0xF9 || rxCcd2[2] != 0xFC) {
                            pjbIntegrityFailed = true;
                            pjbIntegrityErr = "PJB 0x4F second B9 FC acquisition failed (required for repeatable verification).";
                        } else {
                            std::vector<uint8_t> cc2(rxCcd2.begin() + 3, rxCcd2.end());
                            std::string acqErr;
                            if (!VerifyRepeatableCarConfigReads(cc1, cc2, acqErr)) {
                                pjbIntegrityFailed = true;
                                pjbIntegrityErr = "PJB 0x4F B9 FC integrity check failed: " + acqErr;
                            } else {
                                cemResponded = true;
                                doubleReadVerified = true;
                                sourceStr = "cem_ecu";
                                rawCcBytes = cc1;
                                ccProtocol = "Volvo D2 0xB9 0xFC (PJB 0x4F · MS-CAN · READ-ONLY · 2x Verified)";

                                std::vector<uint8_t> rxInfo;
                                if (SendReceiveD2_Locked(true, 0x4F, { 0xB9, 0xFB }, rxInfo, 400) && rxInfo.size() > 3 && rxInfo[1] == 0xF9 && rxInfo[2] == 0xFB) {
                                    for (size_t k = 3; k < rxInfo.size(); k++) {
                                        char b[4]; sprintf(b, "%02X", rxInfo[k]);
                                        vehInfoHex += b;
                                    }
                                }
                            }
                        }
                    }
                }

                // Priority 2: Volvo P3 UDS ReadDataByIdentifier (0x22 F1 06 then 0x22 F1 A0) on CEM (0x726 -> 0x72E)
                if (!cemResponded && !pjbIntegrityFailed) {
                    std::vector<uint8_t> rxCcd;
                    if (SendReceiveIsoTp_Locked(0x726, 0x72E, { 0x22, 0xF1, 0x06 }, rxCcd, 500) && rxCcd.size() > 3 && rxCcd[0] == 0x62) {
                        cemResponded = true;
                        sourceStr = "cem_ecu";
                        rawCcBytes.assign(rxCcd.begin() + 3, rxCcd.end());
                        ccProtocol = "UDS 0x22 F1 06 (CEM 0x726)";
                    } else if (SendReceiveIsoTp_Locked(0x726, 0x72E, { 0x22, 0xF1, 0xA0 }, rxCcd, 500) && rxCcd.size() > 3 && rxCcd[0] == 0x62) {
                        cemResponded = true;
                        sourceStr = "cem_ecu";
                        rawCcBytes.assign(rxCcd.begin() + 3, rxCcd.end());
                        ccProtocol = "UDS 0x22 F1 A0 (CEM 0x726)";
                    }
                }
            }
        }

        {
            std::lock_guard<std::mutex> vlk(g_vciMutex);
            sessionRo = g_vci.readOnlySession;
            sessionRoReason = g_vci.readOnlyReason;
        }

        if (pjbIntegrityFailed) {
            std::ostringstream es;
            es << "{\"success\":false,\"errorCode\":\"PJB_INTEGRITY_FAILED\""
               << ",\"readOnly\":true,\"readOnlySession\":true"
               << ",\"readOnlyReason\":\"" << EscapeJson(sessionRoReason) << "\""
               << ",\"error\":\"" << EscapeJson(pjbIntegrityErr) << "\"}";
            jsonResp = es.str();
        } else {
            if (useLocalBackup || !cemResponded) {
                std::vector<uint8_t> sec0;
                std::string srcPath, srcDesc, secErr;
                if (LoadLocalP1BackupSector0(sec0, srcPath, srcDesc, secErr)) {
                    rawCcBytes.assign(sec0.begin() + 0x0100, sec0.begin() + 0x018E);
                    sourceStr = "local_backup";
                    ccProtocol = srcDesc;
                    backupPath = srcPath;
                    vehInfoHex.clear();
                    for (size_t k = 0; k < 247 && k < sec0.size(); k++) {
                        char b[4]; sprintf(b, "%02X", sec0[k]);
                        vehInfoHex += b;
                    }
                }
            }

            std::lock_guard<std::mutex> lock(g_carMutex);
            if (rawCcBytes.size() == 142 && rawCcBytes[0] == 0x8C) {
                SyncUiFeaturesFromP1CarConfig(rawCcBytes, g_car.cemFeatures);
            }

            std::ostringstream ss;
            ss << "{\"success\":true,\"source\":\"" << sourceStr << "\",";
            ss << "\"readOnly\":" << (readOnlyVariant ? "true" : "false") << ",";
            ss << "\"readOnlySession\":" << (sessionRo ? "true" : "false") << ",";
            ss << "\"readOnlyReason\":\"" << EscapeJson(sessionRoReason) << "\",";
            ss << "\"doubleReadVerified\":" << (doubleReadVerified ? "true" : "false") << ",";
            ss << "\"protocol\":\"" << EscapeJson(ccProtocol) << "\",";
            ss << "\"backupPath\":\"" << EscapeJson(backupPath) << "\",";
            AppendP1CarConfigStateFields(ss, rawCcBytes, vehInfoHex, g_car.cemFeatures,
                                         g_car.activePlatform, g_car.cemPartNumber,
                                         g_car.cemType, g_car.shuffleOrder, g_car.baudRate);
            ss << "}";
            jsonResp = ss.str();
        }
    }
    else if (endpoint == "/api/write_p1_carconfig") {
        std::string pinCode = GetJsonString(body, "pin");
        bool allowCriticalHw = GetJsonBool(body, "allowCriticalHw", false);
        bool allowUnmeasuredVoltage = GetJsonBool(body, "allowUnmeasuredVoltage", false);
        bool dryRun = GetJsonBool(body, "dryRun", false);

        std::vector<std::pair<size_t, uint8_t>> updates;
        std::string parseErr, policyErr;
        if (!ParseP1ByteUpdatesJson(body, updates, parseErr)) {
            jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(parseErr) + "\"}";
        } else if (!ValidateP1ByteUpdatesPolicy(updates, allowCriticalHw, policyErr)) {
            jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(policyErr) + "\"}";
        } else if (dryRun) {
            std::vector<uint8_t> origSector(1024, 0xFF);
            std::string baseSource = "";
            bool hasBaseline = false;
            bool baselineReadOnly = false;

            {
                std::lock_guard<std::mutex> vlock(g_vciMutex);
                if (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan) {
                    SendD2KeepAliveBurst_Locked();
                    std::vector<uint8_t> rxCcd;
                    if (SendReceiveD2_Locked(false, 0x50, { 0xB9, 0xFC }, rxCcd, 750) &&
                        rxCcd.size() >= 145 && rxCcd[1] == 0xF9 && rxCcd[2] == 0xFC && rxCcd[3] == 0x8C) {
                        memcpy(&origSector[0x0100], &rxCcd[3], 142);
                        std::vector<uint8_t> rxVi;
                        if (SendReceiveD2_Locked(false, 0x50, { 0xB9, 0xFB }, rxVi, 500) && rxVi.size() > 3 && rxVi[1] == 0xF9) {
                            size_t copyVi = ((rxVi.size() - 3) < 256) ? (rxVi.size() - 3) : 256;
                            memcpy(&origSector[0x0000], &rxVi[3], copyVi);
                        }
                        baseSource = "live_cem_0x50";
                        hasBaseline = true;
                    } else if (g_vci.hasMsCan) {
                        std::vector<uint8_t> rxCcd1, rxCcd2;
                        if (SendReceiveD2_Locked(true, 0x4F, { 0xB9, 0xFC }, rxCcd1, 800) &&
                            rxCcd1.size() >= 3 && rxCcd1[1] == 0xF9 && rxCcd1[2] == 0xFC) {
                            LatchReadOnlySession_Locked("PJB_0x4F_MS_CAN");
                            std::vector<uint8_t> cc1(rxCcd1.begin() + 3, rxCcd1.end());
                            std::string acqErr;
                            if (SendReceiveD2_Locked(true, 0x4F, { 0xB9, 0xFC }, rxCcd2, 800) &&
                                rxCcd2.size() >= 3 && rxCcd2[1] == 0xF9 && rxCcd2[2] == 0xFC) {
                                std::vector<uint8_t> cc2(rxCcd2.begin() + 3, rxCcd2.end());
                                if (VerifyRepeatableCarConfigReads(cc1, cc2, acqErr)) {
                                    memcpy(&origSector[0x0100], cc1.data(), 142);
                                    std::vector<uint8_t> rxVi;
                                    if (SendReceiveD2_Locked(true, 0x4F, { 0xB9, 0xFB }, rxVi, 500) && rxVi.size() > 3 && rxVi[1] == 0xF9) {
                                        size_t copyVi = ((rxVi.size() - 3) < 256) ? (rxVi.size() - 3) : 256;
                                        memcpy(&origSector[0x0000], &rxVi[3], copyVi);
                                    }
                                    baseSource = "live_pjb_0x4F_readonly_2x_verified";
                                    baselineReadOnly = true;
                                    hasBaseline = true;
                                } else {
                                    jsonResp = "{\"success\":false,\"errorCode\":\"PJB_INTEGRITY_FAILED\",\"readOnlySession\":true,\"error\":\"" + EscapeJson(acqErr) + "\"}";
                                }
                            } else {
                                jsonResp = "{\"success\":false,\"errorCode\":\"PJB_INTEGRITY_FAILED\",\"readOnlySession\":true,\"error\":\"PJB 0x4F second B9 FC acquisition failed during dry-run.\"}";
                            }
                        }
                    }
                }
            }

            if (!hasBaseline) {
                std::string srcPath, srcDesc, secErr;
                if (LoadLocalP1BackupSector0(origSector, srcPath, srcDesc, secErr)) {
                    baseSource = srcDesc;
                    hasBaseline = true;
                } else {
                    jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(secErr) + "\"}";
                }
            }

            if (hasBaseline) {
                std::vector<uint8_t> newSector = origSector;
                uint8_t oldChecksum = origSector[0x0101];
                std::vector<std::string> diffsJson;
                for (size_t i = 0; i < updates.size(); i++) {
                    size_t idx = updates[i].first;
                    uint8_t nv = updates[i].second;
                    uint8_t ov = origSector[0x0100 + idx];
                    if (ov != nv) {
                        newSector[0x0100 + idx] = nv;
                        P1CarConfigByteMeta meta;
                        GetP1CarConfigMeta(idx, meta);
                        char oHex[8], nHex[8], cAddr[12];
                        sprintf(oHex, "0x%02X", ov);
                        sprintf(nHex, "0x%02X", nv);
                        sprintf(cAddr, "$C1%02X", (unsigned)idx);
                        std::ostringstream ds;
                        ds << "{\"byte\":" << idx << ",\"cpuAddr\":\"" << cAddr << "\""
                           << ",\"name\":\"" << EscapeJson(meta.nameEn) << "\""
                           << ",\"nameTr\":\"" << EscapeJson(meta.nameTr) << "\""
                           << ",\"oldHex\":\"" << oHex << "\",\"newHex\":\"" << nHex << "\""
                           << ",\"oldVal\":" << (int)ov << ",\"newVal\":" << (int)nv
                           << ",\"oldDesc\":\"" << EscapeJson(DescribeP1CarConfigValueTr(idx, ov)) << "\""
                           << ",\"newDesc\":\"" << EscapeJson(DescribeP1CarConfigValueTr(idx, nv)) << "\""
                           << ",\"oldDescEn\":\"" << EscapeJson(DescribeP1CarConfigValueEn(idx, ov)) << "\""
                           << ",\"newDescEn\":\"" << EscapeJson(DescribeP1CarConfigValueEn(idx, nv)) << "\"}";
                        diffsJson.push_back(ds.str());
                    }
                }
                uint8_t newChecksum = CalculateP1CarConfigChecksum(&newSector[0x0100]);
                newSector[0x0101] = newChecksum;
                int nonBlankWords = 0;
                for (size_t off = 0; off < 1024; off += 2) {
                    if (newSector[off] != 0xFF || newSector[off + 1] != 0xFF) nonBlankWords++;
                }
                bool isoOk = (memcmp(&newSector[0x0000], &origSector[0x0000], 0x0101) == 0) &&
                             (memcmp(&newSector[0x018E], &origSector[0x018E], 1024 - 0x018E) == 0);
                char oCks[8], nCks[8];
                sprintf(oCks, "0x%02X", oldChecksum);
                sprintf(nCks, "0x%02X", newChecksum);
                std::ostringstream ss;
                ss << "{\"success\":true,\"dryRun\":true,\"baseline\":\"" << EscapeJson(baseSource) << "\","
                   << "\"readOnly\":" << (baselineReadOnly ? "true" : "false") << ","
                   << "\"changedCount\":" << diffsJson.size() << ","
                   << "\"oldChecksumHex\":\"" << oCks << "\","
                   << "\"newChecksumHex\":\"" << nCks << "\","
                   << "\"nonBlankWordsToProgram\":" << nonBlankWords << ","
                   << "\"sectorIsolationOk\":" << (isoOk ? "true" : "false") << ","
                   << "\"diffs\":[";
                for (size_t i = 0; i < diffsJson.size(); i++) {
                    if (i > 0) ss << ",";
                    ss << diffsJson[i];
                }
                ss << "],\"message\":\"Dry-Run önizleme tamamlandı (Flash'a dokunulmadı).\"}";
                jsonResp = ss.str();
            }
        } else {
            std::vector<uint8_t> pinBytes;
            {
                std::string cleanPin;
                for (char c : pinCode) {
                    if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f')) cleanPin += c;
                }
                for (size_t i = 0; i + 1 < cleanPin.size(); i += 2) {
                    pinBytes.push_back((uint8_t)strtoul(cleanPin.substr(i, 2).c_str(), NULL, 16));
                }
            }
            std::vector<uint8_t> finalCc142;
            bool ok = false;
            {
                std::lock_guard<std::mutex> vlock(g_vciMutex);
                ok = ExecuteP1Sector0CarConfigWrite_Locked(pinBytes, updates, allowCriticalHw, allowUnmeasuredVoltage, finalCc142, jsonResp);
            }
            if (ok && finalCc142.size() == 142 && finalCc142[0] == 0x8C) {
                std::lock_guard<std::mutex> clk(g_carMutex);
                SyncUiFeaturesFromP1CarConfig(finalCc142, g_car.cemFeatures);
            }
        }
    }
    else if (endpoint == "/api/write_coding") {
        std::string feature = GetJsonString(body, "feature");
        int val = GetJsonInt(body, "value", 0);
        std::string pinCode = GetJsonString(body, "pin");
        std::string reqPlat = GetJsonString(body, "platform");
        bool allowUnmeasuredVoltage = GetJsonBool(body, "allowUnmeasuredVoltage", false);

        // Parse hex PIN bytes cleanly (e.g. "AA BB CC DD EE FF" -> 6 bytes)
        std::vector<uint8_t> pinBytes;
        {
            std::string cleanPin;
            for (char c : pinCode) {
                if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f')) cleanPin += c;
            }
            for (size_t i = 0; i + 1 < cleanPin.size(); i += 2) {
                pinBytes.push_back((uint8_t)strtoul(cleanPin.substr(i, 2).c_str(), NULL, 16));
            }
        }

        // Read platform in a short non-nested lock
        std::string plat = reqPlat;
        if (plat.empty()) {
            std::lock_guard<std::mutex> lock(g_carMutex);
            plat = g_car.activePlatform;
        }

        if (plat == "P1") {
            if (!IsFeatureSupportedOnPlatform(feature, plat)) {
                std::ostringstream ss;
                ss << "{\"success\":false,\"error\":\"INCOMPATIBLE_MODEL: [" << EscapeJson(feature)
                   << "] parametresi Volvo " << EscapeJson(plat) << " platformunda desteklenmemektedir.\"}";
                jsonResp = ss.str();
            } else {
                size_t dummyIdx = 0; uint8_t dummyRaw = 0;
                if (!MapUiFeatureToP1ByteUpdate(feature, val, 0x01, dummyIdx, dummyRaw)) {
                    jsonResp = "{\"success\":false,\"error\":\"Parametre [" + EscapeJson(feature) +
                               "] henüz P1 CarConfig ($C100..$C18D) tablosunda doğrulanmış bir bayta eşlenmediği için güvenlik gereği durduruldu.\"}";
                } else {
                    std::vector<uint8_t> finalCc142;
                    bool ok = false;
                    {
                        std::lock_guard<std::mutex> vlock(g_vciMutex);
                        if (!g_vci.isConnected || g_vci.isSimulator || !g_vci.channelHsCan) {
                            jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Fiziksel CEM 0x50 bağlantısı gereklidir.\"}";
                        } else if (pinBytes.size() != 6) {
                            jsonResp = "{\"success\":false,\"error\":\"SECURITY_ACCESS_DENIED: Geçerli 6-byte (12 hex karakter) CEM PIN kodu girilmelidir.\"}";
                        } else {
                            SendD2KeepAliveBurst_Locked();
                            std::vector<uint8_t> rxCcd;
                            if (!SendReceiveD2_Locked(false, 0x50, { 0xB9, 0xFC }, rxCcd, 750) ||
                                rxCcd.size() < 145 || rxCcd[1] != 0xF9 || rxCcd[2] != 0xFC || rxCcd[3] != 0x8C) {
                                if (g_vci.hasMsCan) {
                                    std::vector<uint8_t> rxPjb;
                                    if (SendReceiveD2_Locked(true, 0x4F, { 0xB9, 0xFC }, rxPjb, 500) &&
                                        rxPjb.size() == 145 && rxPjb[1] == 0xF9 && rxPjb[2] == 0xFC) {
                                        LatchReadOnlySession_Locked("PJB_0x4F_MS_CAN");
                                        jsonResp = "{\"success\":false,\"errorCode\":\"READ_ONLY_VARIANT_LOCK\",\"readOnlySession\":true,\"readOnlyReason\":\"PJB_0x4F_MS_CAN\",\"error\":\"READ_ONLY_VARIANT_LOCK: MY2011-2012 PJB 0x4F (MS-CAN) algılandı. Oturum salt-okunur kilitlendi; canlı yazma desteklenmez.\"}";
                                    } else {
                                        jsonResp = "{\"success\":false,\"error\":\"Mevcut P1 CEM CarConfig (0xB9 0xFC) okunamadı; güvenli yazma iptal edildi.\"}";
                                    }
                                } else {
                                    jsonResp = "{\"success\":false,\"error\":\"Mevcut P1 CEM CarConfig (0xB9 0xFC) okunamadı; güvenli yazma iptal edildi.\"}";
                                }
                            } else {
                                uint8_t curRaw = (3 + dummyIdx < rxCcd.size()) ? rxCcd[3 + dummyIdx] : 0x01;
                                size_t bIdx = 0; uint8_t newRaw = 0;
                                MapUiFeatureToP1ByteUpdate(feature, val, curRaw, bIdx, newRaw);
                                ok = ExecuteP1Sector0CarConfigWrite_Locked(
                                    pinBytes, { std::make_pair(bIdx, newRaw) }, false, allowUnmeasuredVoltage, finalCc142, jsonResp);
                            }
                        }
                    }
                    if (ok && finalCc142.size() == 142 && finalCc142[0] == 0x8C) {
                        std::lock_guard<std::mutex> clk(g_carMutex);
                        SyncUiFeaturesFromP1CarConfig(finalCc142, g_car.cemFeatures);
                    }
                }
            }
        } else {

        // Measure real battery voltage directly from J2534 hardware (never trust client-supplied JSON voltage)
        bool hasHwPrecheck = false;
        double volt = 0.0;
        {
            std::lock_guard<std::mutex> vlock(g_vciMutex);
            hasHwPrecheck = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
            if (hasHwPrecheck) {
                volt = ReadHardwareBatteryVoltage_Locked();
            }
        }

        if (!hasHwPrecheck) {
            jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Fiziksel CEM bağlantısı olmadan EEPROM yazımı yapılmaz.\"}";
        } else if (pinBytes.size() != 6) {
            jsonResp = "{\"success\":false,\"error\":\"SECURITY_ACCESS_DENIED: Geçerli 6-byte (12 hex karakter) CEM PIN kodu girilmelidir.\"}";
        } else if (volt < 12.2) {
            std::ostringstream ss;
            ss << "{\"success\":false,\"error\":\"VOLTAGE_SAFETY_LOCK: Adaptörden ölçülen gerçek akü voltajı "
               << std::fixed << std::setprecision(1) << volt
               << "V (CEM EEPROM yazımı için minimum 12.2V gereklidir).\"}";
            jsonResp = ss.str();
        } else if (!IsFeatureSupportedOnPlatform(feature, plat)) {
            std::ostringstream ss;
            ss << "{\"success\":false,\"error\":\"INCOMPATIBLE_MODEL: [" << EscapeJson(feature)
               << "] parametresi Volvo " << EscapeJson(plat) << " platformunda desteklenmemektedir.\"}";
            jsonResp = ss.str();
        } else {
            bool hasHw = false;
            std::string failReason = "";
            uint16_t crc = 0;

            {
                std::lock_guard<std::mutex> vlock(g_vciMutex);
                hasHw = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
                if (!hasHw) {
                    failReason = "Araç veya J2534 donanımı bağlı değil. Fiziksel CEM bağlantısı olmadan EEPROM yazımı yapılmaz.";
                } else {
                    std::vector<uint8_t> rx;
                    bool busSilenced = false;
                    // Step 1: Read complete 512-byte active CCD block (3-byte 62 F1 A0 header + 512 bytes)
                    std::vector<uint8_t> ccdResp;
                    if (!SendReceiveIsoTp_Locked(0x726, 0x72E, { 0x22, 0xF1, 0xA0 }, ccdResp, 500) || ccdResp.size() < 515 || ccdResp[0] != 0x62) {
                        std::string nrc = FormatUdsNrc(ccdResp);
                        failReason = "CEM mevcut 512-byte Car Configuration (0x22 F1 A0) bloğu tam olarak okunamadı; güvenlik gereği yazma iptal edildi" + (nrc.empty() ? "." : (" (" + nrc + ")."));
                    }
                    // Step 2: Extended Diagnostic Session (0x10 03)
                    else if (!SendReceiveIsoTp_Locked(0x726, 0x72E, { 0x10, 0x03 }, rx, 200) || rx.empty() || rx[0] != 0x50) {
                        std::string nrc = FormatUdsNrc(rx);
                        failReason = "CEM Extended Diagnostic Session (0x10 03) açılamadı" + (nrc.empty() ? "." : (" (" + nrc + ")."));
                    }
                    // Step 3: Silence bus (0x28 01 01 -> requires 0x68 positive ack)
                    else if (!SendReceiveIsoTp_Locked(0x726, 0x72E, { 0x28, 0x01, 0x01 }, rx, 200) || rx.empty() || rx[0] != 0x68) {
                        std::string nrc = FormatUdsNrc(rx);
                        failReason = "CAN ağı susturma komutu (0x28 01 01) CEM tarafından onaylanmadı; yazma iptal edildi" + (nrc.empty() ? "." : (" (" + nrc + ")."));
                    } else {
                        busSilenced = true;

                        // Step 4: Request Seed (0x27 01) + Send PIN Key (0x27 02)
                        if (!SendReceiveIsoTp_Locked(0x726, 0x72E, { 0x27, 0x01 }, rx, 250) || rx.size() < 4 || rx[0] != 0x67) {
                            std::string nrc = FormatUdsNrc(rx);
                            failReason = "CEM Security Seed (0x27 01) alınamadı" + (nrc.empty() ? "." : (" (" + nrc + ")."));
                        } else {
                            std::vector<uint8_t> keyReq = { 0x27, 0x02 };
                            for (uint8_t b : pinBytes) keyReq.push_back(b);

                            if (!SendReceiveIsoTp_Locked(0x726, 0x72E, keyReq, rx, 250) || rx.empty() || rx[0] != 0x67) {
                                std::string nrc = FormatUdsNrc(rx);
                                failReason = "CEM PIN doğrulaması (0x27 02) reddedildi" + (nrc.empty() ? " (Yanıt yok)." : (" (" + nrc + ")."));
                            } else {
                                // Step 5: Verify per-feature CCD byte/bit offset mapping before touching EEPROM
                                // Per-platform byte/bit offset table is not yet hardware-verified for arbitrary parameters.
                                bool hasVerifiedFeatureOffset = false;
                                if (!hasVerifiedFeatureOffset) {
                                    failReason = "Parametre [" + feature + "] için modele özel 512-byte CCD byte/bit ofset haritası henüz doğrulanmadığından kör EEPROM yazımı güvenlik gereği durduruldu (0x22 F1 A0 okuma ve 0x27 PIN doğrulama başarılı).";
                                } else {
                                    // Step 6: Build 512-byte block (skip 3-byte 62 F1 A0 header), apply mapped offset, compute CRC16-CCITT, and write (0x2E F1 A0)
                                    std::vector<uint8_t> block(ccdResp.begin() + 3, ccdResp.begin() + 515);
                                    crc = CalculateCrc16Ccitt(block.data(), block.size() - 2);
                                    block[block.size() - 2] = (uint8_t)((crc >> 8) & 0xFF);
                                    block[block.size() - 1] = (uint8_t)(crc & 0xFF);

                                    std::vector<uint8_t> writeReq = { 0x2E, 0xF1, 0xA0 };
                                    writeReq.insert(writeReq.end(), block.begin(), block.end());

                                    if (!SendReceiveIsoTp_Locked(0x726, 0x72E, writeReq, rx, 1200) || rx.empty() || rx[0] != 0x6E) {
                                        std::string nrc = FormatUdsNrc(rx);
                                        failReason = "CEM EEPROM yazma komutu (0x2E F1 A0) başarısız oldu" + (nrc.empty() ? " (Zaman aşımı)." : (" (" + nrc + ")."));
                                    }
                                    // Step 7: Resume Bus (0x28 00 01 -> 0x68) & Hard Reset (0x11 01 -> 0x51)
                                    else if (!SendReceiveIsoTp_Locked(0x726, 0x72E, { 0x28, 0x00, 0x01 }, rx, 200) || rx.empty() || rx[0] != 0x68) {
                                        std::string nrc = FormatUdsNrc(rx);
                                        failReason = "CEM EEPROM yazıldı fakat ağ iletişimini açma komutu (0x28 00 01) onaylanmadı" + (nrc.empty() ? "." : (" (" + nrc + ")."));
                                    } else {
                                        busSilenced = false;
                                        if (!SendReceiveIsoTp_Locked(0x726, 0x72E, { 0x11, 0x01 }, rx, 300) || rx.empty() || rx[0] != 0x51) {
                                            std::string nrc = FormatUdsNrc(rx);
                                            failReason = "CEM Hard Reset komutu (0x11 01) pozitif yanıt vermedi" + (nrc.empty() ? "." : (" (" + nrc + ")."));
                                        }
                                    }
                                }
                            }
                        }

                        // Always restore bus communication if interrupted while silenced and verify its 0x68 ack
                        if (busSilenced) {
                            if (!SendReceiveIsoTp_Locked(0x726, 0x72E, { 0x28, 0x00, 0x01 }, rx, 200) || rx.empty() || rx[0] != 0x68) {
                                failReason += " (Uyarı: çıkışta ağ iletişimini açma komutu [0x28 00 01] doğrulanamadı.)";
                            }
                        }
                    }
                }
            }

            if (!failReason.empty()) {
                jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(failReason) + "\"}";
            } else {
                {
                    std::lock_guard<std::mutex> clk(g_carMutex);
                    g_car.cemFeatures[feature] = val;
                }
                std::ostringstream ss;
                ss << "{\"success\":true,";
                ss << "\"feature\":\"" << feature << "\",";
                ss << "\"value\":" << val << ",";
                ss << "\"platform\":\"" << plat << "\",";
                ss << "\"voltage\":" << std::fixed << std::setprecision(1) << volt << ",";
                ss << "\"crc16\":\"0x" << std::hex << std::uppercase << std::setw(4) << std::setfill('0') << crc << "\",";
                ss << "\"securityStatus\":\"SECURITY_ACCESS_GRANTED (0x67)\",";
                ss << "\"steps\":[";
                ss << "\"1. Akü Voltaj Kontrolü: " << std::fixed << std::setprecision(1) << volt << "V >= 12.2V (Onaylandı)\",";
                ss << "\"2. Mevcut 512-byte CCD bloğu CEM'den okundu (0x22 F1 A0)\",";
                ss << "\"3. CAN Hattı Susturuldu (0x28 01 01) & CEM PIN Doğrulandı (0x27 02 -> 0x67)\",";
                ss << "\"4. Tam blok CRC16-CCITT hesaplandı -> CRC: 0x" << std::hex << std::uppercase << std::setw(4) << std::setfill('0') << crc << "\",";
                ss << "\"5. Doğrulanmış CCD Bloğu CEM EEPROM'a yazıldı (0x2E F1 A0 -> 0x6E)\",";
                ss << "\"6. İletişim açıldı (0x28 00 01) ve CEM Hard Reset gönderildi (0x11 01)\"";
                ss << "],";
                ss << "\"message\":\"CEM Araç Yapılandırması ECU tarafından onaylanarak yazıldı (0x6E).\"}";
                jsonResp = ss.str();
            }
        }
        }
    }
    // 15. Immobilizer / PIN (Requires Real CEM / KVM UDS Response)
    else if (endpoint == "/api/immo_operation") {
        bool hasHardware = false;
        std::string op = GetJsonString(body, "op");
        std::string pin = GetJsonString(body, "pin");

        std::vector<uint8_t> pinBytes;
        {
            std::string cleanPin;
            for (char c : pin) {
                if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f')) cleanPin += c;
            }
            for (size_t i = 0; i + 1 < cleanPin.size(); i += 2) {
                pinBytes.push_back((uint8_t)strtoul(cleanPin.substr(i, 2).c_str(), NULL, 16));
            }
        }

        std::vector<uint8_t> rx;
        bool ok = false;
        std::string okMsg = "";
        std::string errMsg = "";

        {
            std::lock_guard<std::mutex> lock(g_vciMutex);
            hasHardware = (g_vci.isConnected && !g_vci.isSimulator && g_vci.channelHsCan);
            if (hasHardware) {
                if (op == "crack_cem_pin") {
                    errMsg = "PIN kurtarma J2534 yerine ayrı Teensy 4.x + CAN donanımıyla yapılır. 5. sekmedeki 'CEM PIN Kurtarma (Teensy VC1)' panelini kullanın; UPA-USB verisi PIN hesaplamaz.";
                } else if (op == "verify_pin") {
                    if (pinBytes.size() != 6) {
                        errMsg = "Geçerli 6-byte (12 hex karakter) CEM PIN kodu girilmelidir.";
                    } else if (!SendReceiveIsoTp_Locked(0x726, 0x72E, { 0x27, 0x01 }, rx, 250) || rx.empty() || rx[0] != 0x67) {
                        std::string nrc = FormatUdsNrc(rx);
                        errMsg = "CEM Security Seed (0x27 01) alınamadı" + (nrc.empty() ? "." : (" (" + nrc + ")."));
                    } else {
                        std::vector<uint8_t> keyReq = { 0x27, 0x02 };
                        for (uint8_t b : pinBytes) keyReq.push_back(b);
                        if (SendReceiveIsoTp_Locked(0x726, 0x72E, keyReq, rx, 250) && !rx.empty() && rx[0] == 0x67) {
                            ok = true;
                            okMsg = "CEM Güvenlik Erişimi (0x27 02 -> 0x67) ECU tarafından doğrulandı.";
                        } else {
                            std::string nrc = FormatUdsNrc(rx);
                            errMsg = "CEM PIN doğrulaması reddedildi" + (nrc.empty() ? " (Zaman aşımı)." : (" (" + nrc + ")."));
                        }
                    }
                } else if (op == "read_key_count" || op == "read_transponder" || op == "antenna_test" || op == "steering_status") {
                    // Send real UDS 0x22 read-only diagnostic check to CEM 0x726
                    uint16_t did = (op == "read_key_count") ? 0xD001 : (op == "read_transponder") ? 0xD002 : (op == "antenna_test") ? 0xD003 : 0xD004;
                    if (SendReceiveIsoTp_Locked(0x726, 0x72E, { 0x22, (uint8_t)(did >> 8), (uint8_t)(did & 0xFF) }, rx, 250) && rx.size() > 3 && rx[0] == 0x62) {
                        ok = true;
                        std::string hex;
                        for (size_t i = 3; i < rx.size(); i++) { char b[4]; sprintf(b, "%02X ", rx[i]); hex += b; }
                        okMsg = "CEM [" + op + "] ham yanıtı (0x62): " + hex;
                    } else {
                        std::string nrc = FormatUdsNrc(rx);
                        errMsg = "CEM [" + op + "] sorgusuna yanıt vermedi" + (nrc.empty() ? " (Özel DID veya erişim kilidi)." : (" (" + nrc + ")."));
                    }
                } else {
                    if (pinBytes.size() != 6) {
                        errMsg = "Bu işlem için geçerli 6-byte CEM PIN kodu girilmelidir.";
                    } else {
                        errMsg = "Bu yazma işlemi güvenli modda ECU PIN + RoutineControl doğrulaması gerektirir; donanım düzeyinde henüz aktif değildir.";
                    }
                }
            }
        }

        if (!hasHardware) {
            jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
        } else if (!ok) {
            jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(errMsg) + "\"}";
        } else {
            jsonResp = "{\"success\":true,\"message\":\"" + EscapeJson(okMsg) + "\"}";
        }
    }
    // 16. RAM-SBL ECU Memory Read & Guarded Write (DIM 0x51, CEM 0x50 HS-CAN, CEML 0x40 MS-CAN)
    else if (endpoint == "/api/sbl_probe") {
        std::string targetKey = GetJsonString(body, "target");
        std::string pinCode = GetJsonString(body, "pin");
        std::vector<uint8_t> pinBytes = ParseHexPinBytes(pinCode);
        SblEcuTargetSpec spec;
        if (!GetSblTargetSpec(targetKey, spec)) {
            jsonResp = "{\"success\":false,\"error\":\"Geçersiz ECU hedefi (dim / cem_hs / cem_ls / ecm_hs).\"}";
        } else {
            bool preOk = true;
            {
                std::lock_guard<std::mutex> vlock(g_vciMutex);
                if (!g_vci.isConnected || g_vci.isSimulator || !g_vci.channelHsCan) {
                    jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
                    preOk = false;
                } else if (spec.useMsCan && (!g_vci.hasMsCan || !g_vci.channelMsCan)) {
                    jsonResp = "{\"success\":false,\"error\":\"MS-CAN (125 kbps, Pin 3/11) kanalı bu adaptörde aktif değil.\"}";
                    preOk = false;
                } else if (spec.needsPin && pinBytes.size() != 6) {
                    jsonResp = "{\"success\":false,\"errorCode\":\"SECURITY_ACCESS_DENIED\",\"error\":\"CEM 0x50 için geçerli 6-byte (12 hex) PIN kodu girilmelidir.\"}";
                    preOk = false;
                }
            }
            if (preOk) {
                std::string startErr;
                if (StartSblProbeJob(targetKey, pinBytes, startErr)) {
                    std::lock_guard<std::mutex> lk(g_sblJobMutex);
                    jsonResp = "{\"success\":true,\"started\":true,\"jobId\":" + std::to_string(g_sblJob.jobId) + "}";
                } else {
                    jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(startErr) + "\"}";
                }
            }
        }
    }
    else if (endpoint == "/api/sbl_read") {
        std::string targetKey = GetJsonString(body, "target");
        std::string memKind = GetJsonString(body, "memKind");
        if (memKind.empty()) memKind = (targetKey == "ecm_hs") ? "flash" : "eeprom";
        std::string pinCode = GetJsonString(body, "pin");
        std::vector<uint8_t> pinBytes = ParseHexPinBytes(pinCode);
        SblEcuTargetSpec spec;
        if (!GetSblTargetSpec(targetKey, spec)) {
            jsonResp = "{\"success\":false,\"error\":\"Geçersiz ECU hedefi (dim / cem_hs / cem_ls / ecm_hs).\"}";
        } else if (targetKey == "ecm_hs" && memKind != "flash" && memKind != "cal" && memKind != "all") {
            jsonResp = "{\"success\":false,\"error\":\"ECM için geçersiz bellek türü (flash / cal).\"}";
        } else if (targetKey != "ecm_hs" && memKind != "eeprom" && memKind != "flash" && memKind != "all") {
            jsonResp = "{\"success\":false,\"error\":\"Geçersiz bellek türü (eeprom / flash / all).\"}";
        } else {
            bool preOk = true;
            {
                std::lock_guard<std::mutex> vlock(g_vciMutex);
                if (!g_vci.isConnected || g_vci.isSimulator || !g_vci.channelHsCan) {
                    jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil. Lütfen önce bağlanın.\"}";
                    preOk = false;
                } else if (spec.useMsCan && (!g_vci.hasMsCan || !g_vci.channelMsCan)) {
                    jsonResp = "{\"success\":false,\"error\":\"MS-CAN (125 kbps, Pin 3/11) kanalı bu adaptörde aktif değil.\"}";
                    preOk = false;
                } else if (spec.needsPin && pinBytes.size() != 6) {
                    jsonResp = "{\"success\":false,\"errorCode\":\"SECURITY_ACCESS_DENIED\",\"error\":\"CEM 0x50 için geçerli 6-byte (12 hex) PIN kodu girilmelidir.\"}";
                    preOk = false;
                }
            }
            if (preOk) {
                std::string startErr;
                if (StartSblReadJob(targetKey, memKind, pinBytes, startErr)) {
                    std::lock_guard<std::mutex> lk(g_sblJobMutex);
                    jsonResp = "{\"success\":true,\"started\":true,\"jobId\":" + std::to_string(g_sblJob.jobId) + "}";
                } else {
                    jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(startErr) + "\"}";
                }
            }
        }
    }
    else if (endpoint == "/api/sbl_write") {
        std::string targetKey = GetJsonString(body, "target");
        std::string memKind = GetJsonString(body, "memKind");
        std::string pinCode = GetJsonString(body, "pin");
        std::string dataB64 = GetJsonString(body, "dataBase64");
        std::string fileName = UnescapeJsonString(GetJsonString(body, "fileName"));
        bool allowUnmeasuredVoltage = GetJsonBool(body, "allowUnmeasuredVoltage", false);
        bool autoFixChecksums = GetJsonBool(body, "autoFixChecksums", true);
        bool dryRun = GetJsonBool(body, "dryRun", false);
        std::string fastRefRelPath = UnescapeJsonString(GetJsonString(body, "fastRefRelPath"));

        std::vector<uint8_t> uploadedData;
        SblEcuTargetSpec spec;
        if (!GetSblTargetSpec(targetKey, spec)) {
            jsonResp = "{\"success\":false,\"error\":\"Geçersiz ECU hedefi (dim / cem_hs / cem_ls / ecm_hs).\"}";
        } else if (targetKey == "ecm_hs" && memKind != "flash" && memKind != "cal") {
            jsonResp = "{\"success\":false,\"error\":\"ECM yazma için bellek türü 'flash' (2.0 MB) veya 'cal' (256 KB) olmalıdır.\"}";
        } else if (targetKey != "ecm_hs" && memKind != "eeprom" && memKind != "flash") {
            jsonResp = "{\"success\":false,\"error\":\"Yazma için bellek türü 'eeprom' veya 'flash' olmalıdır.\"}";
        } else if (dataB64.empty() || !Base64Decode(dataB64, uploadedData) || uploadedData.empty()) {
            jsonResp = "{\"success\":false,\"error\":\"Geçerli Base64 .bin/.fls dosya verisi sağlanmalıdır.\"}";
        } else {
            std::string dryJson;
            bool dryOk = ValidateSblDryRunImage(targetKey, memKind, uploadedData, fileName, dryJson);
            std::string dryCode = dryOk ? "" : GetJsonString(dryJson, "errorCode");
            if (!dryOk && !( !dryRun && autoFixChecksums && dryCode == "CHECKSUM_MISMATCH" )) {
                jsonResp = dryJson;
            } else if (dryRun) {
                jsonResp = dryJson;
            } else {
                std::vector<uint8_t> pinBytes = ParseHexPinBytes(pinCode);
                bool preOk = true;
                {
                    std::lock_guard<std::mutex> vlock(g_vciMutex);
                    if (!g_vci.isConnected || g_vci.isSimulator || !g_vci.channelHsCan) {
                        jsonResp = "{\"success\":false,\"error\":\"Araç veya J2534 donanımı bağlı değil.\"}";
                        preOk = false;
                    } else if (spec.useMsCan && (!g_vci.hasMsCan || !g_vci.channelMsCan)) {
                        jsonResp = "{\"success\":false,\"error\":\"MS-CAN (125 kbps, Pin 3/11) kanalı bu adaptörde aktif değil.\"}";
                        preOk = false;
                    } else if (spec.needsPin && pinBytes.size() != 6) {
                        jsonResp = "{\"success\":false,\"errorCode\":\"SECURITY_ACCESS_DENIED\",\"error\":\"CEM 0x50 için geçerli 6-byte (12 hex) PIN kodu girilmelidir.\"}";
                        preOk = false;
                    } else {
                        double volt = ReadHardwareBatteryVoltage_Locked();
                        if (volt > 0.0 && volt < 12.2) {
                            std::ostringstream vs;
                            vs << "{\"success\":false,\"errorCode\":\"VOLTAGE_SAFETY_LOCK\",\"error\":\"Ölçülen akü voltajı "
                               << std::fixed << std::setprecision(1) << volt << "V (< 12.2V). Flash/EEPROM yazma durduruldu.\"}";
                            jsonResp = vs.str();
                            preOk = false;
                        } else if (volt <= 0.0 && !allowUnmeasuredVoltage) {
                            jsonResp = "{\"success\":false,\"errorCode\":\"VOLTAGE_UNMEASURED\",\"error\":\"Adaptör Pin-16 akü voltajı ölçemedi (0.0V / Teensy VBATT yok). Harici akü şarj cihazı (>=12.5V) bağlıysa onayla devam edin.\"}";
                            preOk = false;
                        }
                    }
                }
                if (preOk) {
                    std::string startErr;
                    if (StartSblWriteJob(targetKey, memKind, pinBytes, uploadedData, fileName, allowUnmeasuredVoltage, autoFixChecksums, fastRefRelPath, startErr)) {
                        std::lock_guard<std::mutex> lk(g_sblJobMutex);
                        jsonResp = "{\"success\":true,\"started\":true,\"jobId\":" + std::to_string(g_sblJob.jobId) + "}";
                    } else {
                        jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(startErr) + "\"}";
                    }
                }
            }
        }
    }
    else if (endpoint == "/api/sbl_job_status") {
        std::lock_guard<std::mutex> lk(g_sblJobMutex);
        std::ostringstream ss;
        ss << "{\"success\":true,\"busy\":" << (g_sblBusy.load() ? "true" : "false")
           << ",\"jobId\":" << g_sblJob.jobId
           << ",\"running\":" << (g_sblJob.running ? "true" : "false")
           << ",\"finished\":" << (g_sblJob.finished ? "true" : "false")
           << ",\"ok\":" << (g_sblJob.ok ? "true" : "false")
           << ",\"op\":\"" << EscapeJson(g_sblJob.op)
           << "\",\"target\":\"" << EscapeJson(g_sblJob.target)
           << "\",\"memKind\":\"" << EscapeJson(g_sblJob.memKind)
           << "\",\"progress\":" << g_sblJob.progress
           << ",\"stage\":\"" << EscapeJson(g_sblJob.stage)
           << "\",\"error\":\"" << EscapeJson(g_sblJob.error)
           << "\",\"errorCode\":\"" << EscapeJson(g_sblJob.errorCode)
           << "\",\"hwNo\":\"" << EscapeJson(g_sblJob.hwNo)
           << "\",\"chip\":\"" << EscapeJson(g_sblJob.chip)
           << "\",\"partId\":\"" << EscapeJson(g_sblJob.partId)
           << "\",\"memsiz0\":\"" << EscapeJson(g_sblJob.memsiz0)
           << "\",\"memsiz1\":\"" << EscapeJson(g_sblJob.memsiz1)
           << "\",\"fprot\":\"" << EscapeJson(g_sblJob.fprot)
           << "\",\"eprot\":\"" << EscapeJson(g_sblJob.eprot)
           << "\",\"fclkdiv\":\"" << EscapeJson(g_sblJob.fclkdiv)
           << "\",\"eclkdiv\":\"" << EscapeJson(g_sblJob.eclkdiv)
           << "\",\"logs\":[";
        for (size_t i = 0; i < g_sblJob.logs.size(); i++) {
            if (i > 0) ss << ",";
            ss << "\"" << EscapeJson(g_sblJob.logs[i]) << "\"";
        }
        ss << "],\"result\":" << (g_sblJob.resultJson.empty() ? "null" : g_sblJob.resultJson) << "}";
        jsonResp = ss.str();
    }
    else if (endpoint == "/api/sbl_list_backups") {
        std::string rootDir = GetBackupsRootDir();
        std::vector<SblBackupFileEntry> files;
        ScanBackupsDirRecursive(rootDir, "", 0, files);
        std::sort(files.begin(), files.end(), [](const SblBackupFileEntry& a, const SblBackupFileEntry& b) {
            return a.sortTime > b.sortTime;
        });
        std::ostringstream ss;
        ss << "{\"success\":true,\"rootDir\":\"" << EscapeJson(rootDir) << "\",\"files\":[";
        for (size_t i = 0; i < files.size(); i++) {
            if (i > 0) ss << ",";
            ss << "{\"relPath\":\"" << EscapeJson(files[i].relPath)
               << "\",\"name\":\"" << EscapeJson(files[i].name)
               << "\",\"size\":" << files[i].size
               << ",\"modified\":\"" << EscapeJson(files[i].modified) << "\"}";
        }
        ss << "]}";
        jsonResp = ss.str();
    }
    else if (endpoint == "/api/sbl_file_content") {
        std::string rawRel = GetJsonString(body, "relPath");
        std::string normRel, fullPath, pathErr;
        if (!ValidateBackupRelPath(rawRel, normRel, fullPath, pathErr)) {
            jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(pathErr) + "\"}";
        } else {
            std::ifstream ifs(fullPath, std::ios::binary | std::ios::ate);
            if (!ifs.is_open()) {
                jsonResp = "{\"success\":false,\"error\":\"Dosya açılamadı.\"}";
            } else {
                std::streamoff sz = ifs.tellg();
                if (sz <= 0 || sz > 4194304) {
                    jsonResp = "{\"success\":false,\"error\":\"Dosya boyutu izin verilen sınırın (4 MB) dışında.\"}";
                } else {
                    ifs.seekg(0, std::ios::beg);
                    std::vector<uint8_t> raw((size_t)sz);
                    ifs.read((char*)raw.data(), sz);
                    std::string sha = Sha256Hex(raw.data(), raw.size());
                    std::string b64 = Base64Encode(raw.data(), raw.size());
                    size_t slPos = normRel.find_last_of('/');
                    std::string fname = (slPos == std::string::npos) ? normRel : normRel.substr(slPos + 1);
                    std::ostringstream ss;
                    ss << "{\"success\":true,\"relPath\":\"" << EscapeJson(normRel)
                       << "\",\"name\":\"" << EscapeJson(fname)
                       << "\",\"size\":" << raw.size()
                       << ",\"sha256\":\"" << sha
                       << "\",\"dataBase64\":\"" << b64 << "\"}";
                    jsonResp = ss.str();
                }
            }
        }
    }
    else if (endpoint == "/api/sbl_import_file") {
        std::string targetReq = GetJsonString(body, "target");
        std::string preferredTarget = GetJsonString(body, "preferredTarget");
        std::string memKindReq = GetJsonString(body, "memKind");
        std::string fileName = UnescapeJsonString(GetJsonString(body, "fileName"));
        std::string dataB64 = GetJsonString(body, "dataBase64");
        bool saveToBackups = GetJsonBool(body, "saveToBackups", false);

        std::vector<uint8_t> raw;
        if (dataB64.empty() || !Base64Decode(dataB64, raw) || raw.empty()) {
            jsonResp = "{\"success\":false,\"error\":\"Geçerli Base64 dosya verisi sağlanmalıdır.\"}";
        } else {
            std::string fmtProbe = DetectExternalImageFormat(raw, fileName);
            size_t maxRaw = (fmtProbe == "RAW_BIN") ? 4194304U : 8388608U;
            if (raw.size() > maxRaw) {
                jsonResp = "{\"success\":false,\"error\":\"Dosya boyutu izin verilen sınırı aşıyor (ham .bin/.fls için 4 MB, .hex/.s19 için 8 MB).\"}";
            } else {
                ResolvedExternalEcuImage resImg;
                if (!ResolveExternalEcuImage(raw, fileName, targetReq, preferredTarget, memKindReq, resImg)) {
                    jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(resImg.error) + "\"}";
                } else if (resImg.isPartialP1CarConfig) {
                    jsonResp = "{\"success\":false,\"isPartialP1CarConfig\":true,\"imageKind\":\"" +
                               EscapeJson(resImg.imageKind) +
                               "\",\"error\":\"Bu dosya kısmi P1 CEM CarConfig verisidir (" +
                               std::to_string(resImg.flatData.size()) +
                               " B). Tam çip yazma için uygun değil; lütfen 5. Sekmede 'Dış CEM Dosyası Aç' ile açın.\"}";
                } else {
                    std::string dryJson;
                    bool dryOk = ValidateSblDryRunImage(resImg.targetKey, resImg.memKind, resImg.flatData, fileName, dryJson);

                    std::string savedRelPath = "";
                    bool saveOk = true;
                    std::string saveErr;
                    if (saveToBackups) {
                        SblEcuTargetSpec sp;
                        std::string tgtTag = GetSblTargetSpec(resImg.targetKey, sp) ? sp.fileTag : resImg.targetKey;
                        std::string memTag = (resImg.memKind == "flash") ? "FLASH" : ((resImg.memKind == "cal") ? "CAL" : "EEPROM");
                        saveOk = SaveImportedBackupFile(tgtTag, memTag, fileName, resImg.flatData, savedRelPath, saveErr);
                    }

                    if (!saveOk) {
                        jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(saveErr) + "\"}";
                    } else {
                        std::string outName = fileName;
                        if (resImg.format != "RAW_BIN") {
                            size_t dt = outName.find_last_of('.');
                            if (dt != std::string::npos) outName = outName.substr(0, dt);
                            outName += ".bin";
                        }
                        std::string sha256 = Sha256Hex(resImg.flatData.data(), resImg.flatData.size());
                        std::string b64Out = Base64Encode(resImg.flatData.data(), resImg.flatData.size());

                        std::ostringstream ss;
                        ss << "{\"success\":true"
                           << ",\"fileName\":\"" << EscapeJson(fileName)
                           << "\",\"normalizedName\":\"" << EscapeJson(outName)
                           << "\",\"format\":\"" << EscapeJson(resImg.format)
                           << "\",\"addressing\":\"" << EscapeJson(resImg.addressing)
                           << "\",\"imageKind\":\"" << EscapeJson(resImg.imageKind)
                           << "\",\"target\":\"" << EscapeJson(resImg.targetKey)
                           << "\",\"memKind\":\"" << EscapeJson(resImg.memKind)
                           << "\",\"chip\":\"" << EscapeJson(resImg.chipName)
                           << "\",\"size\":" << resImg.flatData.size()
                           << ",\"mappedBytes\":" << resImg.mappedBytes
                           << ",\"sha256\":\"" << sha256
                           << "\",\"hasP1CarConfig\":" << (resImg.hasP1CarConfig ? "true" : "false")
                           << ",\"dryRunOk\":" << (dryOk ? "true" : "false")
                           << ",\"dryRun\":" << (dryJson.empty() ? "null" : dryJson)
                           << ",\"savedRelPath\":\"" << EscapeJson(savedRelPath)
                           << "\",\"dataBase64\":\"" << b64Out << "\"}";
                        jsonResp = ss.str();
                    }
                }
            }
        }
    }
    else if (endpoint == "/api/cem_p1_load_external") {
        std::string fileName = UnescapeJsonString(GetJsonString(body, "fileName"));
        std::string dataB64 = GetJsonString(body, "dataBase64");

        std::vector<uint8_t> raw;
        if (dataB64.empty() || !Base64Decode(dataB64, raw) || raw.empty()) {
            jsonResp = "{\"success\":false,\"error\":\"Geçerli Base64 CEM dosya verisi sağlanmalıdır.\"}";
        } else {
            std::vector<uint8_t> normData;
            std::string fmt, addrMode, imageKind, normErr;
            size_t ccOff = 0;
            if (!NormalizeExternalP1CemInput(raw, fileName, normData, fmt, addrMode, imageKind, ccOff, normErr)) {
                jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(normErr) + "\"}";
            } else {
                std::vector<uint8_t> ccBytes(normData.begin() + (ptrdiff_t)ccOff,
                                             normData.begin() + (ptrdiff_t)(ccOff + 142));
                std::string vehInfoHex;
                if (ccOff >= 0x0100) {
                    for (size_t k = ccOff - 0x0100; k < ccOff - 0x0100 + 247 && k < ccOff; k++) {
                        char b[4]; sprintf(b, "%02X", normData[k]);
                        vehInfoHex += b;
                    }
                }

                bool isFullFlash = (imageKind == "flash_256k" || imageKind == "flash_384k");
                std::string fsecHex = "";
                bool fsecValid = true;
                if (isFullFlash) {
                    uint8_t fsec = normData[normData.size() - 0xF1];
                    char fb[8]; sprintf(fb, "0x%02X", fsec);
                    fsecHex = fb;
                    fsecValid = (fsec == 0xFE);
                }

                std::map<std::string, int> featCopy;
                {
                    std::lock_guard<std::mutex> lock(g_carMutex);
                    featCopy = g_car.cemFeatures;
                }
                SyncUiFeaturesFromP1CarConfig(ccBytes, featCopy);

                std::string normFileName = fileName;
                if (fmt != "RAW_BIN") {
                    size_t dt = normFileName.find_last_of('.');
                    if (dt != std::string::npos) normFileName = normFileName.substr(0, dt);
                    normFileName += ".bin";
                }
                std::string sha256 = Sha256Hex(normData.data(), normData.size());
                std::string protoDesc = "Dış Dosya (" + fmt + " · " + addrMode + " · " + imageKind + ")";

                std::ostringstream ss;
                ss << "{\"success\":true,\"source\":\"external_file\""
                   << ",\"protocol\":\"" << EscapeJson(protoDesc)
                   << "\",\"backupPath\":\"" << EscapeJson(fileName)
                   << "\",\"fileName\":\"" << EscapeJson(fileName)
                   << "\",\"normalizedName\":\"" << EscapeJson(normFileName)
                   << "\",\"format\":\"" << EscapeJson(fmt)
                   << "\",\"addressing\":\"" << EscapeJson(addrMode)
                   << "\",\"imageKind\":\"" << EscapeJson(imageKind)
                   << "\",\"size\":" << normData.size()
                   << ",\"ccOffset\":" << ccOff
                   << ",\"fsecHex\":\"" << EscapeJson(fsecHex)
                   << "\",\"fsecValid\":" << (fsecValid ? "true" : "false")
                   << ",\"sha256\":\"" << sha256
                   << "\",\"normalizedDataBase64\":\"" << Base64Encode(normData.data(), normData.size()) << "\",";
                AppendP1CarConfigStateFields(ss, ccBytes, vehInfoHex, featCopy,
                                             "P1", 31254749, "Volvo P1 CEM (External File)", 0, 500000);
                ss << "}";
                jsonResp = ss.str();
            }
        }
    }
    else if (endpoint == "/api/cem_p1_patch_external") {
        std::string fileName = UnescapeJsonString(GetJsonString(body, "fileName"));
        std::string dataB64 = GetJsonString(body, "dataBase64");
        bool allowCriticalHw = GetJsonBool(body, "allowCriticalHw", false);
        bool dryRun = GetJsonBool(body, "dryRun", false);
        bool saveToBackups = GetJsonBool(body, "saveToBackups", false);

        std::vector<std::pair<size_t, uint8_t>> updates;
        std::string parseErr;
        std::vector<uint8_t> raw;
        if (!ParseP1ByteUpdatesJson(body, updates, parseErr)) {
            jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(parseErr) + "\"}";
        } else if (dataB64.empty() || !Base64Decode(dataB64, raw) || raw.empty()) {
            jsonResp = "{\"success\":false,\"error\":\"Geçerli Base64 CEM dosya verisi sağlanmalıdır.\"}";
        } else {
            std::vector<uint8_t> normData;
            std::string fmt, addrMode, imageKind, normErr;
            size_t ccOff = 0;
            if (!NormalizeExternalP1CemInput(raw, fileName, normData, fmt, addrMode, imageKind, ccOff, normErr)) {
                jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(normErr) + "\"}";
            } else {
                PatchExternalP1CemImage(normData, fileName, updates, allowCriticalHw, dryRun, saveToBackups, jsonResp);
            }
        }
    }
    else if (endpoint == "/api/sbl_diff_compare") {
        std::string targetKey = GetJsonString(body, "target");
        std::string memKind = GetJsonString(body, "memKind");
        std::string baseRel = GetJsonString(body, "baselineRelPath");
        std::string fileName = UnescapeJsonString(GetJsonString(body, "fileName"));
        std::string dataB64 = GetJsonString(body, "dataBase64");

        std::vector<uint8_t> bufData, baseData;
        std::string normRel, fullPath, pathErr, rdErr;
        if (dataB64.empty() || !Base64Decode(dataB64, bufData) || bufData.empty()) {
            jsonResp = "{\"success\":false,\"error\":\"Karşılaştırma için geçerli tampon .bin verisi sağlanmalıdır.\"}";
        } else if (!ValidateBackupRelPath(baseRel, normRel, fullPath, pathErr)) {
            jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(pathErr) + "\"}";
        } else if (!ReadBinaryFileExact(fullPath, 4194304, baseData, rdErr)) {
            jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(rdErr) + "\"}";
        } else if (baseData.size() != bufData.size()) {
            jsonResp = "{\"success\":false,\"error\":\"Boyut uyumsuz: referans yedek (" + std::to_string(baseData.size()) +
                       " B) ile tampondaki dosya (" + std::to_string(bufData.size()) + " B) aynı boyutta olmalıdır.\"}";
        } else {
            bool isEcm2Mb = (bufData.size() == 2097152U);
            bool isEcmCal = (targetKey == "ecm_hs" && bufData.size() == 262144U);
            bool isFlash = (memKind == "flash" || memKind == "cal") || (bufData.size() > 4096U);
            if (targetKey.empty()) targetKey = isEcm2Mb ? "ecm_hs" : ((bufData.size() == 2048U) ? "dim" : "cem_hs");
            std::string effMem = isEcmCal ? "cal" : (isFlash ? "flash" : "eeprom");
            const size_t sectorSize = (isEcm2Mb || isEcmCal) ? 512U : (isFlash ? 1024U : 4U);
            auto isProtectedOff = [&](size_t off) -> bool {
                if (isEcm2Mb) return off < 0x040000U;
                if (isEcmCal || !isFlash || bufData.size() < 2048U) return false;
                return off >= (bufData.size() - 2048U);
            };

            struct DiffRange { size_t start; size_t len; bool inPbl; };
            std::vector<DiffRange> ranges;
            std::set<size_t> touchedSectors;
            size_t totalDiffBytes = 0;
            size_t pblDiffBytes = 0;

            size_t i = 0;
            while (i < bufData.size()) {
                if (baseData[i] != bufData[i]) {
                    size_t st = i;
                    while (i < bufData.size() && baseData[i] != bufData[i]) {
                        totalDiffBytes++;
                        if (isProtectedOff(i)) pblDiffBytes++;
                        else touchedSectors.insert(i / sectorSize);
                        i++;
                    }
                    ranges.push_back({ st, i - st, isProtectedOff(st) });
                } else {
                    i++;
                }
            }

            SblChecksumReport cksRep;
            AnalyzeSblImageChecksums(targetKey, isFlash, bufData, &baseData, cksRep);

            char ccsBuf[8] = "--", cccBuf[8] = "--", rsBuf[12] = "--", rcBuf[12] = "--";
            if (cksRep.hasCarConfig) {
                sprintf(ccsBuf, "0x%02X", cksRep.ccStored);
                sprintf(cccBuf, "0x%02X", cksRep.ccCalc);
            }
            if (cksRep.hasRomChecksum) {
                sprintf(rsBuf, "0x%04X", cksRep.romStored);
                sprintf(rcBuf, "0x%04X", cksRep.romCalc);
            }

            auto fmtBytesHex = [](const std::vector<uint8_t>& v, size_t off, size_t len) -> std::string {
                size_t cap = (len > 16) ? 16 : len;
                std::string out;
                for (size_t k = 0; k < cap; k++) {
                    char hb[4]; sprintf(hb, "%02X", v[off + k]);
                    if (k > 0) out += " ";
                    out += hb;
                }
                if (len > 16) out += " ...";
                return out;
            };

            size_t emitCnt = (ranges.size() > 64) ? 64 : ranges.size();
            std::ostringstream ss;
            ss << "{\"success\":true"
               << ",\"target\":\"" << EscapeJson(targetKey)
               << "\",\"memKind\":\"" << effMem
               << "\",\"baselineRelPath\":\"" << EscapeJson(normRel)
               << "\",\"fileName\":\"" << EscapeJson(fileName)
               << "\",\"size\":" << bufData.size()
               << ",\"identical\":" << (totalDiffBytes == 0 ? "true" : "false")
               << ",\"changedBytes\":" << totalDiffBytes
               << ",\"changedSectors\":" << touchedSectors.size()
               << ",\"sectorSize\":" << sectorSize
               << ",\"pblProtectedDiffBytes\":" << pblDiffBytes
               << ",\"baselineSha256\":\"" << Sha256Hex(baseData.data(), baseData.size())
               << "\",\"bufferSha256\":\"" << Sha256Hex(bufData.data(), bufData.size())
               << "\",\"hasCarConfig\":" << (cksRep.hasCarConfig ? "true" : "false")
               << ",\"carConfigValid\":" << (cksRep.carConfigValid ? "true" : "false")
               << ",\"carConfigStoredHex\":\"" << ccsBuf
               << "\",\"carConfigCalcHex\":\"" << cccBuf
               << "\",\"hasRomChecksum\":" << (cksRep.hasRomChecksum ? "true" : "false")
               << ",\"romValid\":" << (cksRep.romValid ? "true" : "false")
               << ",\"romBaselineVerified\":" << (cksRep.romBaselineVerified ? "true" : "false")
               << ",\"romStoredHex\":\"" << rsBuf
               << "\",\"romCalcHex\":\"" << rcBuf
               << "\",\"totalDiffRanges\":" << ranges.size()
               << ",\"diffRanges\":[";
            for (size_t r = 0; r < emitCnt; r++) {
                if (r > 0) ss << ",";
                char ob[16]; sprintf(ob, "0x%06X", (unsigned)ranges[r].start);
                ss << "{\"offset\":" << ranges[r].start
                   << ",\"offsetHex\":\"" << ob
                   << "\",\"length\":" << ranges[r].len
                   << ",\"inPblTail\":" << (ranges[r].inPbl ? "true" : "false")
                   << ",\"origHex\":\"" << fmtBytesHex(baseData, ranges[r].start, ranges[r].len)
                   << "\",\"newHex\":\"" << fmtBytesHex(bufData, ranges[r].start, ranges[r].len) << "\"}";
            }
            ss << "]}";
            jsonResp = ss.str();
        }
    }
    else if (endpoint == "/api/sbl_fix_checksums") {
        std::string targetKey = GetJsonString(body, "target");
        std::string memKind = GetJsonString(body, "memKind");
        std::string baseRel = GetJsonString(body, "baselineRelPath");
        std::string fileName = UnescapeJsonString(GetJsonString(body, "fileName"));
        std::string dataB64 = GetJsonString(body, "dataBase64");

        std::vector<uint8_t> bufData, baseData;
        bool hasBase = false;
        if (dataB64.empty() || !Base64Decode(dataB64, bufData) || bufData.empty()) {
            jsonResp = "{\"success\":false,\"error\":\"Checksum düzeltmesi için geçerli Base64 .bin verisi sağlanmalıdır.\"}";
        } else {
            bool baseOk = true;
            if (!baseRel.empty()) {
                std::string normRel, fullPath, pathErr, rdErr;
                if (!ValidateBackupRelPath(baseRel, normRel, fullPath, pathErr)) {
                    jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(pathErr) + "\"}";
                    baseOk = false;
                } else if (!ReadBinaryFileExact(fullPath, 4194304, baseData, rdErr)) {
                    jsonResp = "{\"success\":false,\"error\":\"" + EscapeJson(rdErr) + "\"}";
                    baseOk = false;
                } else if (baseData.size() == bufData.size()) {
                    hasBase = true;
                }
            }
            if (baseOk) {
                bool isFlash = (memKind == "flash") || (bufData.size() > 4096);
                std::string effMem = isFlash ? "flash" : "eeprom";
                if (targetKey.empty()) targetKey = (bufData.size() == 2048) ? "dim" : "cem_hs";

                SblChecksumReport beforeRep, afterRep;
                std::vector<std::string> actions;
                bool changed = ApplyVerifiedSblChecksums(targetKey, isFlash, bufData, hasBase ? &baseData : NULL, beforeRep, actions);
                AnalyzeSblImageChecksums(targetKey, isFlash, bufData, hasBase ? &baseData : NULL, afterRep);

                std::string dryJson;
                bool dryOk = ValidateSblDryRunImage(targetKey, effMem, bufData, fileName, dryJson);

                char ccsBuf[8] = "--", cccBuf[8] = "--", rsBuf[12] = "--", rcBuf[12] = "--";
                if (afterRep.hasCarConfig) {
                    sprintf(ccsBuf, "0x%02X", afterRep.ccStored);
                    sprintf(cccBuf, "0x%02X", afterRep.ccCalc);
                }
                if (afterRep.hasRomChecksum) {
                    sprintf(rsBuf, "0x%04X", afterRep.romStored);
                    sprintf(rcBuf, "0x%04X", afterRep.romCalc);
                }
                bool applicable = (beforeRep.hasCarConfig || beforeRep.hasRomChecksum);
                std::string msg = !applicable
                    ? "Bu ECU/bellek türü için doğrulanmış otomatik Flash checksum kuralı uygulanmaz (yalnızca P1 CEM HS Flash desteklenir)."
                    : (changed ? "CEM checksum değerleri güncellendi ve doğrulandı." : "Tüm doğrulanmış CEM checksum değerleri zaten geçerli.");

                std::ostringstream ss;
                ss << "{\"success\":true"
                   << ",\"applicable\":" << (applicable ? "true" : "false")
                   << ",\"changed\":" << (changed ? "true" : "false")
                   << ",\"carConfigValid\":" << (afterRep.carConfigValid ? "true" : "false")
                   << ",\"carConfigStoredHex\":\"" << ccsBuf
                   << "\",\"carConfigCalcHex\":\"" << cccBuf
                   << "\",\"romValid\":" << (afterRep.romValid ? "true" : "false")
                   << ",\"romBaselineVerified\":" << (beforeRep.romBaselineVerified ? "true" : "false")
                   << ",\"romStoredHex\":\"" << rsBuf
                   << "\",\"romCalcHex\":\"" << rcBuf
                   << "\",\"sha256\":\"" << Sha256Hex(bufData.data(), bufData.size())
                   << "\",\"dryRunOk\":" << (dryOk ? "true" : "false")
                   << ",\"dryRun\":" << (dryJson.empty() ? "null" : dryJson)
                   << ",\"actions\":[";
                for (size_t k = 0; k < actions.size(); k++) {
                    if (k > 0) ss << ",";
                    ss << "\"" << EscapeJson(actions[k]) << "\"";
                }
                ss << "],\"message\":\"" << EscapeJson(msg)
                   << "\",\"dataBase64\":\"" << Base64Encode(bufData.data(), bufData.size()) << "\"}";
                jsonResp = ss.str();
            }
        }
    }
    else {
        SendHttpResponse(sock, "application/json", "{\"success\":false,\"error\":\"Bilinmeyen API uç noktası.\"}", "HTTP/1.1 404 Not Found");
        return;
    }

    SendHttpResponse(sock, "application/json", jsonResp);
}

// Client HTTP Connection Processor (Handles fragmented TCP bodies via Content-Length + OPTIONS preflight)
void ProcessClient(SOCKET clientSock) {
    DWORD rcvTimeout = 15000;
    setsockopt(clientSock, SOL_SOCKET, SO_RCVTIMEO, (const char*)&rcvTimeout, sizeof(rcvTimeout));

    std::string request;
    char buf[4096];
    size_t headerEnd = std::string::npos;
    size_t sepLen = 0;
    size_t contentLength = 0;
    const size_t MAX_REQ_BYTES = 12 * 1024 * 1024;

    while (request.size() < MAX_REQ_BYTES) {
        int recvd = recv(clientSock, buf, sizeof(buf), 0);
        if (recvd <= 0) break;
        request.append(buf, (size_t)recvd);

        if (headerEnd == std::string::npos) {
            size_t p = request.find("\r\n\r\n");
            if (p != std::string::npos) {
                headerEnd = p;
                sepLen = 4;
            } else {
                p = request.find("\n\n");
                if (p != std::string::npos) {
                    headerEnd = p;
                    sepLen = 2;
                }
            }
            if (headerEnd != std::string::npos) {
                std::string hdrLower = request.substr(0, headerEnd);
                std::transform(hdrLower.begin(), hdrLower.end(), hdrLower.begin(), [](unsigned char c){ return (char)std::tolower(c); });
                size_t clPos = hdrLower.find("content-length:");
                if (clPos != std::string::npos) {
                    size_t vPos = clPos + 15;
                    while (vPos < hdrLower.size() && (hdrLower[vPos] == ' ' || hdrLower[vPos] == '\t')) vPos++;
                    contentLength = (size_t)strtoul(hdrLower.c_str() + vPos, NULL, 10);
                    if (contentLength > MAX_REQ_BYTES) contentLength = MAX_REQ_BYTES;
                }
            }
        }

        if (headerEnd != std::string::npos) {
            size_t bodyBytes = request.size() - (headerEnd + sepLen);
            if (bodyBytes >= contentLength) break;
        }
    }

    if (request.empty()) {
        closesocket(clientSock);
        return;
    }

    size_t firstSpace = request.find(' ');
    if (firstSpace == std::string::npos) {
        closesocket(clientSock);
        return;
    }
    size_t secondSpace = request.find(' ', firstSpace + 1);
    if (secondSpace == std::string::npos) {
        closesocket(clientSock);
        return;
    }

    std::string method = request.substr(0, firstSpace);
    std::string path = request.substr(firstSpace + 1, secondSpace - (firstSpace + 1));
    size_t qPos = path.find('?');
    if (qPos != std::string::npos) path = path.substr(0, qPos);

    if (method == "OPTIONS") {
        SendHttpResponse(clientSock, "text/plain", "", "HTTP/1.1 204 No Content");
        closesocket(clientSock);
        return;
    }

    std::string reqBody = "";
    if (headerEnd != std::string::npos) {
        reqBody = request.substr(headerEnd + sepLen);
        if (contentLength > 0 && reqBody.size() > contentLength) {
            reqBody.resize(contentLength);
        }
    }

    if (path.rfind("/api/", 0) == 0) {
        HandleApiRequest(clientSock, path, reqBody);
    } else {
        std::string html = LoadHtmlFile();
        SendHttpResponse(clientSock, "text/html", html);
    }

    closesocket(clientSock);
}

static BOOL WINAPI ConsoleExitHandler(DWORD ctrlType) {
    if (ctrlType == CTRL_C_EVENT || ctrlType == CTRL_BREAK_EVENT || ctrlType == CTRL_CLOSE_EVENT || ctrlType == CTRL_SHUTDOWN_EVENT) {
        DisconnectVci();
    }
    return FALSE;
}

int main(int argc, char* argv[]) {
    SetConsoleOutputCP(CP_UTF8);
    bool noBrowser = false;
    int port = 8090;
    for (int i = 1; i < argc; i++) {
        std::string arg = argv[i];
        if (arg == "--selftest") return RunOfflineSelfTests();
        if (arg == "--no-browser") noBrowser = true;
        if (arg == "--port") {
            if (i + 1 >= argc) {
                std::cerr << "Missing port value.\n";
                return 2;
            }
            int requested = atoi(argv[++i]);
            if (requested < 1024 || requested > 65535) {
                std::cerr << "Invalid port.\n";
                return 2;
            }
            port = requested;
        }
    }
    SetConsoleCtrlHandler(ConsoleExitHandler, TRUE);
    std::cout << "=================================================================\n";
    std::cout << "  Volvo PassThru CEM v2.30.02 · Full 6-Tab Open Source (GPL-3.0) \n";
    std::cout << "  by Kaan Yıldırım · https://kaanyildirim.com/\n";
    std::cout << "  GitHub: https://github.com/AyemKaan/volvo-passthru-cem\n";
    std::cout << "  Dual-Bus HS/MS-CAN (Pin 3/11) + K-Line + D2-on-CAN + RAM-SBL   \n";
    std::cout << "  License: GNU GPL-3.0\n";
    std::cout << "=================================================================\n\n";

    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        std::cerr << "[-] WSAStartup failed.\n";
        return 1;
    }

    SOCKET listenSock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (listenSock == INVALID_SOCKET) {
        std::cerr << "[-] Socket creation failed.\n";
        WSACleanup();
        return 1;
    }

    int opt = 1;
    setsockopt(listenSock, SOL_SOCKET, SO_REUSEADDR, (const char*)&opt, sizeof(opt));

    const int PORT = port;
    sockaddr_in srvAddr;
    srvAddr.sin_family = AF_INET;
    srvAddr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    srvAddr.sin_port = htons(PORT);

    if (bind(listenSock, (sockaddr*)&srvAddr, sizeof(srvAddr)) == SOCKET_ERROR) {
        std::cerr << "[-] Bind to port " << PORT << " failed. Is another instance running?\n";
        closesocket(listenSock);
        WSACleanup();
        return 1;
    }

    if (listen(listenSock, SOMAXCONN) == SOCKET_ERROR) {
        std::cerr << "[-] Listen failed.\n";
        closesocket(listenSock);
        WSACleanup();
        return 1;
    }

    std::cout << "[+] Diagnostic server online at: http://127.0.0.1:" << PORT << "/\n";
    std::cout << "[+] Available PassThru devices detected in Windows Registry:\n";

    std::vector<RegistryDevice> devs = EnumerateJ2534Devices();
    for (size_t i = 0; i < devs.size(); i++) {
        std::cout << "    [" << (i + 1) << "] " << devs[i].name << " (" << devs[i].vendor << ")\n";
    }
    if (!noBrowser) {
        std::cout << "\n[+] Opening web user interface in default browser...\n";
        std::string srvUrl = "http://127.0.0.1:" + std::to_string(PORT) + "/";
        ShellExecuteA(NULL, "open", srvUrl.c_str(), NULL, NULL, SW_SHOWNORMAL);
    } else {
        std::cout << "\n[+] Running in headless mode (--no-browser).\n";
    }
    std::cout << "[*] Ready and listening for diagnostic sessions. Press Ctrl+C to terminate.\n\n";

    while (true) {
        SOCKET clientSock = accept(listenSock, NULL, NULL);
        if (clientSock != INVALID_SOCKET) {
            std::thread(ProcessClient, clientSock).detach();
        }
    }

    closesocket(listenSock);
    WSACleanup();
    return 0;
}
