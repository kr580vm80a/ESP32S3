#include "cursor_engine.h"
#include "ble_server.h"
#include "keyboard_engine.h"
#include "logi_bolt.h"
#include "usb_manager.h"
#include "usb_device_engine.h"
#include "led_indicator.h"
#include <cmath>

static float subpixelX = 0.0f;
static float subpixelY = 0.0f;
static float effectiveSubpixelX = 0.0f;
static float effectiveSubpixelY = 0.0f;
static TaskHandle_t bootCalibTaskHandle = NULL;
static bool s_wasBoundless = true;

void resetSubpixelAccumulators() {
    subpixelX = 0.0f;
    subpixelY = 0.0f;
    effectiveSubpixelX = 0.0f;
    effectiveSubpixelY = 0.0f;
    updateSmartAccumulatorProfile();
    clearTextConverterHistory();
}

volatile uint32_t g_lastUserActivityMs = 0;

volatile SmartAccumulatorConfig g_smartAccumConfig = { true, 1, 0 };

uint16_t getActivePcConnItvl() {
    if (isForeignUsbOverrideActive()) return 1; // USB 1000Hz (1ms)
    if (monitorCount == 0 || currentMonitorIndex >= monitorCount) {
        if (usb_manager_is_pc_connected()) return 1;
        for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
            if (kvmClients[i].active && kvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE) {
                ble_gap_conn_desc d;
                if (ble_gap_conn_find(kvmClients[i].conn_id, &d) == 0) return d.conn_itvl;
            }
        }
        return 6;
    }
    MonitorConfig& curMon = monitors[currentMonitorIndex];
    uint16_t handle = getTargetConnHandle(curMon.mac);
    if (handle == CONN_HANDLE_USB_DEVICE) return 1; // USB 1000Hz (1ms)
    if (handle != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_conn_desc d;
        if (ble_gap_conn_find(handle, &d) == 0) {
            return d.conn_itvl;
        }
    }
    return 6;
}

void updateSmartAccumulatorProfile() {
    uint16_t pcItvl = getActivePcConnItvl();
    uint16_t mouseItvl = logi_bolt_is_mouse_connected() ? 6 : getBleMouseConnItvl();

    if (pcItvl <= mouseItvl || (pcItvl - mouseItvl <= 1)) {
        // Scenario 2: Speeds match or PC is faster -> 1:1 Direct Bypass
        g_smartAccumConfig.bypass = true;
        g_smartAccumConfig.ratio = 1;
        g_smartAccumConfig.minIntervalMs = 0;
    } else {
        // Scenario 1: Mouse is faster than PC -> Smart Accumulator active
        g_smartAccumConfig.bypass = false;
        g_smartAccumConfig.ratio = (pcItvl + (mouseItvl / 2)) / mouseItvl;
        if (g_smartAccumConfig.ratio < 2) g_smartAccumConfig.ratio = 2;
        uint32_t intervalMs = (pcItvl * 5) / 4;
        g_smartAccumConfig.minIntervalMs = (intervalMs > 1) ? (intervalMs - 1) : 1;
    }

    // logPrint("[SMART ACCUM] Mode: %s | Ratio: %d:1 | Target Itvl: %ums (Mouse: %.2fms [%d], PC: %.2fms [%d])",
    //          g_smartAccumConfig.bypass ? "BYPASS (⚡ 1:1 Direct)" : "ACCUMULATE (📦)",
    //          g_smartAccumConfig.ratio,
    //          g_smartAccumConfig.minIntervalMs,
    //          mouseItvl * 1.25f, mouseItvl,
    //          pcItvl * 1.25f, pcItvl);
}

MonitorConfig& primaryMonitor(const String& targetMac) {
    int primaryIndex = 0;
    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].isPrimary && monitors[i].mac.equals(targetMac)) {
            primaryIndex = i;
            break;
        }
    }
    return monitors[primaryIndex];
}

void sendAbsPosWindows(uint16_t connHandle, uint16_t absX, uint16_t absY) {
    uint8_t absReport[4] = {
        (uint8_t)(absX & 0xFF),
        (uint8_t)((absX >> 8) & 0xFF),
        (uint8_t)(absY & 0xFF),
        (uint8_t)((absY >> 8) & 0xFF)
    };
    sendHidReport(absInputChar, connHandle, absReport, sizeof(absReport));
    // logPrint("Sent Window position at (%ld, %ld), Virtual: (%ld, %ld)", absX, absY, virtualX, virtualY);
}

void sendRelative12Bit(uint16_t connHandle, int32_t dx, int32_t dy, uint8_t buttons, int8_t scroll, int8_t hScroll) {
    if (connHandle == CONN_HANDLE_USB_DEVICE) {
        usb_device_send_mouse(buttons, dx, dy, scroll, hScroll);
        return;
    }
    do {
        int16_t curDx = (int16_t)constrain(dx, -2047, 2047);
        int16_t curDy = (int16_t)constrain(dy, -2047, 2047);
        uint16_t uX = (uint16_t)(curDx & 0x0FFF);
        uint16_t uY = (uint16_t)(curDy & 0x0FFF);
        uint8_t rep[6] = {
            (uint8_t)(buttons & 0x1F),
            (uint8_t)(uX & 0xFF),
            (uint8_t)(((uX >> 8) & 0x0F) | ((uY & 0x0F) << 4)),
            (uint8_t)((uY >> 4) & 0xFF),
            (uint8_t)constrain(scroll, -127, 127),
            (uint8_t)constrain(hScroll, -127, 127)
        };
        sendHidReport(inputChar, connHandle, rep, sizeof(rep));
        dx -= curDx;
        dy -= curDy;
        scroll = 0;
        hScroll = 0;
    } while (dx != 0 || dy != 0);
}

void sendAbsoluteCoordinatesWindows(uint16_t connHandle, int monIndex, long targetGlobalX, long targetGlobalY, const char* contextLabel) {
    MonitorConfig& targetMon = monitors[monIndex];
    if (targetMon.isPrimary) {
        long relX = constrain(targetGlobalX - targetMon.x, 0, targetMon.width);
        long relY = constrain(targetGlobalY - targetMon.y, 0, targetMon.height);
        uint16_t absX = (uint16_t)round(((float)relX / (float)targetMon.width) * 32767.0f);
        uint16_t absY = (uint16_t)round(((float)relY / (float)targetMon.height) * 32767.0f);
        uint8_t absReport[4] = {
            (uint8_t)(absX & 0xFF),
            (uint8_t)((absX >> 8) & 0xFF),
            (uint8_t)(absY & 0xFF),
            (uint8_t)((absY >> 8) & 0xFF)
        };
        sendHidReport(absInputChar, connHandle, absReport, sizeof(absReport));
        logPrint("[%s] Sent Windows position to PC %s at (%ld, %ld) [Rel: %ld, %ld -> Norm: %u, %u] on Mon #%d (%s)",
                contextLabel, targetMon.mac.c_str(), targetGlobalX, targetGlobalY, relX, relY, absX, absY, targetMon.id, targetMon.name.c_str());
        return;
    }
    MonitorConfig& primaryMon = primaryMonitor(targetMon.mac);
    int shift = 20;
    int jumpX = 0, jumpY = 0;
    int step1X = 0, step1Y = 0;
    int shiftX = 0, shiftY = 0;
    if (targetGlobalY < primaryMon.y) {
        jumpY = primaryMon.y;
        if (targetGlobalX <= (primaryMon.x)) {
            // use top left corner
            jumpX = primaryMon.x + shift;
            step1Y = -1;
            shiftX = -shift;
            shiftY = 1;
        } else if (targetGlobalX >= (primaryMon.x + primaryMon.width - 1)) {
            // use top right corner
            jumpX = primaryMon.x + primaryMon.width - 1 - shift;
            step1Y = -1;
            shiftX = shift;
            shiftY = 1;
        } else {
            // use top middle
            jumpX = targetGlobalX;
            jumpY = primaryMon.y;
        }
    } else if (targetGlobalY > (primaryMon.y + primaryMon.height - 1)) {
        jumpY = primaryMon.y + primaryMon.height - 1;
        if (targetGlobalX <= (primaryMon.x)) {
            // use bottom left corner
            jumpX = primaryMon.x + shift;
            step1Y = 1;
            shiftX = -shift;
            shiftY = -1;
        } else if (targetGlobalX >= (primaryMon.x + primaryMon.width - 1)) {
            // use bottom right corner
            jumpX = primaryMon.x + primaryMon.width - 1 - shift;
            step1Y = 1;
            shiftX = shift;
            shiftY = -1;
        } else {
            // use bottom middle
            jumpX = targetGlobalX;
            jumpY = primaryMon.y + primaryMon.height - 1;
        }
    } else {
        if (targetGlobalX < primaryMon.x) {
            jumpX = primaryMon.x;
            step1X = -1;
            shiftX = 1;
        } else {
            jumpX = primaryMon.x + primaryMon.width - 1;
            step1X = 1;
            shiftX = -1;
        }
        jumpY = primaryMon.y + (primaryMon.height / 2);
    }

    uint16_t absX = (uint16_t)round(((float)(jumpX - primaryMon.x) / (float)primaryMon.width) * 32767.0f);
    uint16_t absY = (uint16_t)round(((float)(jumpY - primaryMon.y) / (float)primaryMon.height) * 32767.0f);
    sendAbsPosWindows(connHandle, absX, absY);
    delay(5);
    // logPrint("Window jump position at (%ld, %ld)", jumpX, jumpY);

    if (step1X != 0 || step1Y != 0) {
        sendRelative12Bit(connHandle, step1X, step1Y);
        delay(5);
        // logPrint("Window step position at (%ld, %ld)", step1X, step1Y);
    }

    int32_t deltaX = targetGlobalX - jumpX + shiftX;
    int32_t deltaY = targetGlobalY - jumpY + shiftY;
    // logPrint("Window move at (%ld, %ld)", deltaX, deltaY);
    sendRelative12Bit(connHandle, deltaX, deltaY);
}

// =========================================================================
// --- macOS Edge List & Multi-Monitor Transitions ---
// =========================================================================
struct Transition {
    uint16_t exitX;
    uint16_t exitY;
    int16_t stepX;
    int16_t stepY;
};

struct SharedBorder {
    int monA;
    int monB;
    Transition ab;
    Transition ba;
};

struct HomingRoute {
    uint8_t count = 0;
    Transition steps[3];
};

#define MAX_MAC_BORDERS 6
static SharedBorder borders[MAX_MAC_BORDERS];
static int borderCount = 0;
static HomingRoute macRoutes[MAX_MONITORS];

const Transition* getTransition(int fromMon, int toMon) {
    for (int i = 0; i < borderCount; i++) {
        if (borders[i].monA == fromMon && borders[i].monB == toMon) return &borders[i].ab;
        if (borders[i].monB == fromMon && borders[i].monA == toMon) return &borders[i].ba;
    }
    return nullptr;
}

static void buildEdgeListForMac(const int* macIndices, int macCount) {
    if (macCount <= 1) return;

    const int16_t STEP = 100;

    for (int i = 0; i < macCount && borderCount < MAX_MAC_BORDERS; i++) {
        for (int j = i + 1; j < macCount && borderCount < MAX_MAC_BORDERS; j++) {
            int idxA = macIndices[i];
            int idxB = macIndices[j];
            const MonitorConfig& a = monitors[idxA];
            const MonitorConfig& b = monitors[idxB];
            SharedBorder border;
            border.monA = idxA;
            border.monB = idxB;
            bool found = false;
            long v_start = (a.y > b.y) ? a.y : b.y;
            long v_end   = ((a.y + a.height) < (b.y + b.height)) ? (a.y + a.height) : (b.y + b.height);
            if (v_end > v_start) {
                long midY = (v_start + v_end) / 2;
                // B to the right of A
                if (abs((a.x + a.width) - b.x) <= 1) {
                    border.ab = { 32757, (uint16_t)(((float)(midY - a.y) / (float)a.height) * 32767.0f), STEP, 0 };
                    border.ba = { 10,    (uint16_t)(((float)(midY - b.y) / (float)b.height) * 32767.0f), (int16_t)-STEP, 0 };
                    found = true;
                }
                // B is to the left of A
                else if (abs((b.x + b.width) - a.x) <= 1) {
                    border.ab = { 10,    (uint16_t)(((float)(midY - a.y) / (float)a.height) * 32767.0f), (int16_t)-STEP, 0 };
                    border.ba = { 32757, (uint16_t)(((float)(midY - b.y) / (float)b.height) * 32767.0f), STEP, 0 };
                    found = true;
                }
            }
            long h_start = (a.x > b.x) ? a.x : b.x;
            long h_end   = ((a.x + a.width) < (b.x + b.width)) ? (a.x + a.width) : (b.x + b.width);
            if (!found) {
                if (h_end > h_start) {
                    long midX = (h_start + h_end) / 2;
                    // B below A
                    if (abs((a.y + a.height) - b.y) <= 1) {
                        border.ab = { (uint16_t)(((float)(midX - a.x) / (float)a.width) * 32767.0f), 32757, 0, STEP };
                        border.ba = { (uint16_t)(((float)(midX - b.x) / (float)b.width) * 32767.0f), 10,    0, (int16_t)-STEP };
                        found = true;
                    }
                    // B is above A
                    else if (abs((b.y + b.height) - a.y) <= 1) {
                        border.ab = { (uint16_t)(((float)(midX - a.x) / (float)a.width) * 32767.0f), 10,    0, (int16_t)-STEP };
                        border.ba = { (uint16_t)(((float)(midX - b.x) / (float)b.width) * 32767.0f), 32757, 0, STEP };
                        found = true;
                    }
                }
            }

            if (found) {
                borders[borderCount++] = border;
                // logPrint("[EdgeList] Border #%d: Mon #%d (%s) <-> Mon #%d (%s)", borderCount - 1, a.id, a.name.c_str(), b.id, b.name.c_str());
                // logPrint("   -> ab (Mon #%d -> #%d): exit(%u, %u), step(%d, %d)", a.id, b.id, border.ab.exitX, border.ab.exitY, border.ab.stepX, border.ab.stepY);
                // logPrint("   -> ba (Mon #%d -> #%d): exit(%u, %u), step(%d, %d)", b.id, a.id, border.ba.exitX, border.ba.exitY, border.ba.stepX, border.ba.stepY);
            // } else {
                // logPrint("[EdgeList] No shared border between Mon #%d and Mon #%d (v_overlap: %d, h_overlap: %d)", a.id, b.id, (v_end > v_start), (h_end > h_start));
            }
        }
    }
}

static void buildRoutesForMac(const int* macIndices, int macCount) {
    for (int t = 0; t < macCount; t++) {
        int targetMon = macIndices[t];
        HomingRoute& route = macRoutes[targetMon];
        route.count = 0;

        if (macCount <= 1) {
            // logPrint("[EdgeList] Route for Mon #%d (%s): 0 steps (Single monitor)", monitors[targetMon].id, monitors[targetMon].name.c_str());
            continue;
        }

        if (macCount == 2) {
            int other = (t == 0) ? macIndices[1] : macIndices[0];
            const Transition* step = getTransition(other, targetMon);
            if (step && route.count < 3) route.steps[route.count++] = *step;
            // logPrint("[EdgeList] Route for Target Mon #%d (%s): %d step(s) (from Mon #%d %s)",
            //          monitors[targetMon].id, monitors[targetMon].name.c_str(), route.count,
            //          monitors[other].id, monitors[other].name.c_str());
            // if (route.count > 0) {
            //     logPrint("   Step 1: exit(%u, %u), step(%d, %d)", route.steps[0].exitX, route.steps[0].exitY, route.steps[0].stepX, route.steps[0].stepY);
            // } else {
            //     logPrint("   WARNING: No transition found from Mon #%d to Mon #%d!", monitors[other].id, monitors[targetMon].id);
            // }
            continue;
        }

        if (macCount == 3) {
            int m1 = macIndices[(t + 1) % 3];
            int m2 = macIndices[(t + 2) % 3];

            const Transition* t_m1_t  = getTransition(m1, targetMon);
            const Transition* t_m2_t  = getTransition(m2, targetMon);
            const Transition* t_m1_m2 = getTransition(m1, m2);

            if (t_m1_t && !t_m2_t) {
                // Endpoint monitor: m2 -> m1 -> target (2 steps)
                const Transition* t_m2_m1 = getTransition(m2, m1);
                if (t_m2_m1 && route.count < 3) route.steps[route.count++] = *t_m2_m1;
                if (route.count < 3) route.steps[route.count++] = *t_m1_t;
            } else if (!t_m1_t && t_m2_t) {
                // Endpoint monitor: m1 -> m2 -> target (2 steps)
                const Transition* t_m1_m2_rev = getTransition(m1, m2);
                if (t_m1_m2_rev && route.count < 3) route.steps[route.count++] = *t_m1_m2_rev;
                if (route.count < 3) route.steps[route.count++] = *t_m2_t;
            } else if (t_m1_t && t_m2_t && t_m1_m2) {
                // Triangle topology (2 steps)
                if (route.count < 3) route.steps[route.count++] = *t_m1_t;
                if (route.count < 3) route.steps[route.count++] = *t_m2_t;
            } else if (t_m1_t && t_m2_t && !t_m1_m2) {
                // Check whether neighbors are on opposite sides of the same axis (collinear center: left-right or top-bottom)
                bool isCollinear = (t_m1_t->stepX != 0 && t_m2_t->stepX != 0) ||
                                   (t_m1_t->stepY != 0 && t_m2_t->stepY != 0);

                if (isCollinear) {
                    // True collinear chain center A-B-C (3 steps):
                    // 1. m2 -> target
                    if (route.count < 3) route.steps[route.count++] = *t_m2_t;
                    // 2. target -> m1
                    const Transition* t_t_m1 = getTransition(targetMon, m1);
                    if (t_t_m1 && route.count < 3) route.steps[route.count++] = *t_t_m1;
                    // 3. m1 -> target
                    if (route.count < 3) route.steps[route.count++] = *t_m1_t;
                } else {
                    // Corner / L-shape topology (orthogonal neighbors): target is not in the center of a 1D chain!
                    // Neighbors approach along different axes (e.g., one from bottom, one from left) - exactly 2 steps:
                    if (route.count < 3) route.steps[route.count++] = *t_m2_t;
                    if (route.count < 3) route.steps[route.count++] = *t_m1_t;
                }
            }

            // logPrint("[EdgeList] Route for Target Mon #%d (%s): %d step(s)", monitors[targetMon].id, monitors[targetMon].name.c_str(), route.count);
            // for (uint8_t s = 0; s < route.count; s++) {
            //     logPrint("   Step %d: exit(%u, %u), step(%d, %d)", s + 1, route.steps[s].exitX, route.steps[s].exitY, route.steps[s].stepX, route.steps[s].stepY);
            // }
        }
    }
}

void rebuildMacEdgeListRoutes() {
    borderCount = 0;
    for (int i = 0; i < MAX_MONITORS; i++) {
        macRoutes[i].count = 0;
    }

    String processedMacs[MAX_MONITORS];
    int processedCount = 0;

    // logPrint("[EdgeList] rebuildMacEdgeListRoutes(): scanning %d monitors...", monitorCount);

    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].os == OS_MAC && monitors[i].mac.length() > 0) {
            bool alreadyDone = false;
            for (int p = 0; p < processedCount; p++) {
                if (processedMacs[p].equals(monitors[i].mac)) {
                    alreadyDone = true;
                    break;
                }
            }
            if (!alreadyDone && processedCount < MAX_MONITORS) {
                processedMacs[processedCount++] = monitors[i].mac;

                int macIndices[MAX_MONITORS];
                int macCount = 0;
                for (int m = 0; m < monitorCount && macCount < MAX_MONITORS; m++) {
                    if (monitors[m].os == OS_MAC && monitors[m].mac.equals(monitors[i].mac)) {
                        macIndices[macCount++] = m;
                    }
                }

                // logPrint("[EdgeList] Mac %s has %d monitor(s):", monitors[i].mac.c_str(), macCount);
                for (int mi = 0; mi < macCount; mi++) {
                    int mIdx = macIndices[mi];
                    // logPrint("   -> Mon[%d] ID=%d '%s' [%ld,%ld %ldx%ld]%s",
                    //          mIdx, monitors[mIdx].id, monitors[mIdx].name.c_str(),
                    //          monitors[mIdx].x, monitors[mIdx].y, monitors[mIdx].width, monitors[mIdx].height,
                    //          monitors[mIdx].isPrimary ? " [Primary]" : "");
                }

                buildEdgeListForMac(macIndices, macCount);
                buildRoutesForMac(macIndices, macCount);

                // logPrint("[EdgeList] Finished for Mac %s (total borders: %d)", monitors[i].mac.c_str(), borderCount);
            }
        }
    }
}

void sendAbsoluteCoordinatesMacOs(uint16_t connHandle, int targetMonIndex, long targetGlobalX, long targetGlobalY, const char* contextLabel) {
    if (targetMonIndex < 0 || targetMonIndex >= monitorCount) return;
    MonitorConfig& targetMon = monitors[targetMonIndex];
    const HomingRoute& route = macRoutes[targetMonIndex];

    for (uint8_t i = 0; i < route.count; i++) {
        const Transition& s = route.steps[i];
        uint8_t absReport[5] = {
            0x01,
            (uint8_t)(s.exitX & 0xFF),
            (uint8_t)((s.exitX >> 8) & 0xFF),
            (uint8_t)(s.exitY & 0xFF),
            (uint8_t)((s.exitY >> 8) & 0xFF)
        };
        sendHidReport(macAbsInputChar, connHandle, absReport, sizeof(absReport));
        delay(5);
        absReport[0] = 0x00;
        sendHidReport(macAbsInputChar, connHandle, absReport, sizeof(absReport));
        delay(10);
        sendRelative12Bit(connHandle, s.stepX, s.stepY);
        delay(15);
    }

    long relX = constrain(targetGlobalX - targetMon.x, 0, targetMon.width);
    long relY = constrain(targetGlobalY - targetMon.y, 0, targetMon.height);
    uint16_t absX = (uint16_t)round(((float)relX / (float)targetMon.width) * 32767.0f);
    uint16_t absY = (uint16_t)round(((float)relY / (float)targetMon.height) * 32767.0f);
    uint8_t absReport[5] = {
        0x01,
        (uint8_t)(absX & 0xFF),
        (uint8_t)((absX >> 8) & 0xFF),
        (uint8_t)(absY & 0xFF),
        (uint8_t)((absY >> 8) & 0xFF)
    };
    sendHidReport(macAbsInputChar, connHandle, absReport, sizeof(absReport));
    delay(5);
    absReport[0] = 0x00;
    sendHidReport(macAbsInputChar, connHandle, absReport, sizeof(absReport));
}


// --- Smart Edge Reset & Positioning Function for Android ---
void sendAbsoluteCoordinatesAndroid(uint16_t connHandle, int monIndex, long targetGlobalX, long targetGlobalY, const char* contextLabel) {
    MonitorConfig& targetMon = monitors[monIndex];
    long relX = constrain(targetGlobalX - targetMon.x, 0, targetMon.width - 1);
    long relY = constrain(targetGlobalY - targetMon.y, 0, targetMon.height - 1);
    float scaleFactor = (targetMon.scale > 0) ? (targetMon.scale / 100.0f) : 1.0f;

    if (strcmp(contextLabel, "BOOT POSITION") == 0) {
        // Center position calibration
        sendRelative12Bit(connHandle, -6000, -6000);
        int32_t moveX = (int32_t)round(((float)targetMon.width / 2.0f) / scaleFactor);
        int32_t moveY = (int32_t)round(((float)targetMon.height / 2.0f) / scaleFactor);
        sendRelative12Bit(connHandle, moveX, moveY);
        logPrint("[%s] Android centered: rel (%ld, %ld), moved (%ld, %ld) on Mon #%d (%s)",
                 contextLabel, relX, relY, moveX, moveY, targetMon.id, targetMon.name.c_str());
        return;
    }

    // Determine entry border by finding the closest edge in the target monitor
    long distLeft   = relX;
    long distRight  = (targetMon.width - 1) - relX;
    long distTop    = relY;
    long distBottom = (targetMon.height - 1) - relY;

    long minDist = distLeft;
    const char* border = "LEFT";
    if (distRight < minDist) {
        minDist = distRight;
        border = "RIGHT";
    }
    if (distTop < minDist) {
        minDist = distTop;
        border = "TOP";
    }
    if (distBottom < minDist) {
        minDist = distBottom;
        border = "BOTTOM";
    }

    if (strcmp(border, "RIGHT") == 0) {
        // Entered from the RIGHT edge: pin X to right bezel, traverse Y from nearest corner
        if (relY <= targetMon.height / 2) {
            sendRelative12Bit(connHandle, 6000, -6000); // Top-Right corner
            int32_t moveY = (int32_t)round((float)relY / scaleFactor);
            sendRelative12Bit(connHandle, 100, moveY);
        } else {
            sendRelative12Bit(connHandle, 6000, 6000);  // Bottom-Right corner
            int32_t moveY = -(int32_t)round((float)distBottom / scaleFactor);
            sendRelative12Bit(connHandle, 100, moveY);
        }
    } else if (strcmp(border, "LEFT") == 0) {
        // Entered from the LEFT edge: pin X to left bezel, traverse Y from nearest corner
        if (relY <= targetMon.height / 2) {
            sendRelative12Bit(connHandle, -6000, -6000); // Top-Left corner
            int32_t moveY = (int32_t)round((float)relY / scaleFactor);
            sendRelative12Bit(connHandle, -100, moveY);
        } else {
            sendRelative12Bit(connHandle, -6000, 6000);  // Bottom-Left corner
            int32_t moveY = -(int32_t)round((float)distBottom / scaleFactor);
            sendRelative12Bit(connHandle, -100, moveY);
        }
    } else if (strcmp(border, "TOP") == 0) {
        // Entered from the TOP edge: pin Y to top bezel, traverse X from nearest corner
        if (relX <= targetMon.width / 2) {
            sendRelative12Bit(connHandle, -6000, -6000); // Top-Left corner
            int32_t moveX = (int32_t)round((float)relX / scaleFactor);
            sendRelative12Bit(connHandle, moveX, -100);
        } else {
            sendRelative12Bit(connHandle, 6000, -6000);  // Top-Right corner
            int32_t moveX = -(int32_t)round((float)distRight / scaleFactor);
            sendRelative12Bit(connHandle, moveX, -100);
        }
    } else { // BOTTOM
        // Entered from the BOTTOM edge: pin Y to bottom bezel, traverse X from nearest corner
        if (relX <= targetMon.width / 2) {
            sendRelative12Bit(connHandle, -6000, 6000);  // Bottom-Left corner
            int32_t moveX = (int32_t)round((float)relX / scaleFactor);
            sendRelative12Bit(connHandle, moveX, 100);
        } else {
            sendRelative12Bit(connHandle, 6000, 6000);   // Bottom-Right corner
            int32_t moveX = -(int32_t)round((float)distRight / scaleFactor);
            sendRelative12Bit(connHandle, moveX, 100);
        }
    }

    logPrint("[%s] Android edge reset via %s border: rel (%ld, %ld) on Mon #%d (%s)",
             contextLabel, border, relX, relY, targetMon.id, targetMon.name.c_str());
}

// --- Absolute HID Positioning Function ---
void sendAbsoluteCoordinates(uint16_t connHandle, int monIndex, long targetGlobalX, long targetGlobalY, const char* contextLabel) {
    if (monitors[monIndex].os == OS_MAC) {
        sendAbsoluteCoordinatesMacOs(connHandle, monIndex, targetGlobalX, targetGlobalY, contextLabel);
    // } else if (monitors[monIndex].os == OS_ANDROID) {
    //     sendAbsoluteCoordinatesAndroid(connHandle, monIndex, targetGlobalX, targetGlobalY, contextLabel);
    } else {
        sendAbsoluteCoordinatesWindows(connHandle, monIndex, targetGlobalX, targetGlobalY, contextLabel);
    }
}

// --- Boot Center Calibration Wrapper ---
void calibrateFirstConnectedPcToCenter(String targetMac) {
    uint16_t connHandle = getTargetConnHandle(targetMac);
    if (connHandle == BLE_HS_CONN_HANDLE_NONE) {
        isCalibrated = false;
        firstConnectedPcMac = "";
        scheduleBootCalibration();
        return;
    }

    int firstMatchIdx = -1;
    currentMonitorIndex = 0;
    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].mac.equals(targetMac)) {
            if (firstMatchIdx == -1) firstMatchIdx = i;
            if (monitors[i].isPrimary) {
                currentMonitorIndex = i;
                firstMatchIdx = i;
                break;
            }
        }
    }
    if (firstMatchIdx != -1) currentMonitorIndex = firstMatchIdx;

    MonitorConfig& mon = monitors[currentMonitorIndex];
    virtualX = mon.x + (mon.width / 2);
    virtualY = mon.y + (mon.height / 2);
    if (!isBoundlessModeActive()) {
        s_wasBoundless = false;
        sendAbsoluteCoordinates(connHandle, currentMonitorIndex, virtualX, virtualY, "BOOT POSITION");
    } else {
        logPrint("[BOOT READY] Boundless 1:1 mode on PC %s (Mon #%d: %s) -> Center jump skipped",
                 mon.mac.c_str(), mon.id, mon.name.c_str());
    }
    updateKvmPowerAndRateProfiles(mon.mac, true);
    syncPhysicalKeyboardLedsForPc(mon.mac);
    led_indicator_trigger_flash(mon.os, 300);
}

void onBleClientHidSubscribed(const String &mac, NimBLECharacteristic *pChar) {
    int clientOs = OS_WINDOWS;
    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].mac.equals(mac)) {
            clientOs = monitors[i].os;
            break;
        }
    }

    bool isReadyForAbs = false;
    if (clientOs == OS_MAC) {
        if (pChar == macAbsInputChar) isReadyForAbs = true;
    } else {
        if (pChar == absInputChar || pChar == inputChar) isReadyForAbs = true;
    }

    bool firstSubOnConn = false;
    if (isReadyForAbs) {
        for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
            if (kvmClients[i].active && kvmClients[i].mac.equals(mac)) {
                if (!kvmClients[i].hidSubscribed) {
                    firstSubOnConn = true;
                }
                kvmClients[i].hidSubscribed = true;
                kvmClients[i].isHandshaking = false;
                break;
            }
        }
    }

    if (!isReadyForAbs) return;

    if (firstSubOnConn && usb_manager_is_pc_connected()) {
        struct UsbProbeTaskArgs {
            String mac;
            int os;
        };
        UsbProbeTaskArgs* args = new UsbProbeTaskArgs{mac, clientOs};
        xTaskCreate([](void* param) {
            UsbProbeTaskArgs* a = (UsbProbeTaskArgs*)param;
            vTaskDelay(pdMS_TO_TICKS(1100)); // Wait for Windows HidBthLe Keyboard LED output pipe (~700-1050ms) to settle
            usb_device_on_ble_connect(a->mac, a->os);
            delete a;
            vTaskDelete(NULL);
        }, "usbProbeDelay", 3072, args, 1, NULL);
    }

    // Rule: The first HID-subscribed active-layout PC gets calibrated immediately (never block behind an unsubscribed link!)
    if (!isCalibrated && isMacInActiveLayout(mac)) {
        if (firstConnectedPcMac.length() == 0 || getTargetConnHandle(firstConnectedPcMac) == BLE_HS_CONN_HANDLE_NONE) {
            firstConnectedPcMac = mac;
        }

        if (firstConnectedPcMac.equals(mac)) {
            bool isMouseActive = mouseConnected || logi_bolt_is_mouse_connected();
            if (isMouseActive && monitorCount > 0) {
                logPrint("[BLE HID] First ready PC %s subscribed to %s! Waiting 1200ms for link & OS driver to settle...",
                         mac.c_str(), (clientOs == OS_MAC ? "Digitizer (Mac)" : "Abs Pointer (Win)"));
                isCalibrated = true;
                if (bootCalibTaskHandle != NULL) {
                    vTaskDelete(bootCalibTaskHandle);
                    bootCalibTaskHandle = NULL;
                }
                xTaskCreate([](void* param) {
                    String* pMac = (String*)param;
                    vTaskDelay(pdMS_TO_TICKS(1200));
                    calibrateFirstConnectedPcToCenter(*pMac);
                    delete pMac;
                    bootCalibTaskHandle = NULL;
                    vTaskDelete(NULL);
                }, "bootCalibTask", 4096, new String(mac), 1, &bootCalibTaskHandle);
            } else {
                logPrint("[BLE HID] First ready PC %s subscribed to HID, waiting for mouse before calibration.", mac.c_str());
            }
        }
    }
}

void scheduleBootCalibration() {
    bool isMouseActive = mouseConnected || logi_bolt_is_mouse_connected();
    if (monitorCount == 0 || !isMouseActive || isCalibrated) return;

    // Prefer an already HID-ready layout PC (USB-C bound or BLE active + hidSubscribed)
    if (firstConnectedPcMac.length() == 0 || getTargetConnHandle(firstConnectedPcMac) == BLE_HS_CONN_HANDLE_NONE) {
        String readyMac = "";
        if (usb_manager_is_pc_connected() && usb_device_get_bound_mac().length() > 0 &&
            isMacInActiveLayout(usb_device_get_bound_mac())) {
            readyMac = usb_device_get_bound_mac();
        } else {
            for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                if (kvmClients[i].active && kvmClients[i].hidSubscribed && isMacInActiveLayout(kvmClients[i].mac)) {
                    readyMac = kvmClients[i].mac;
                    break;
                }
            }
        }
        if (readyMac.length() > 0) {
            firstConnectedPcMac = readyMac;
        } else if (firstConnectedPcMac.length() == 0) {
            for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                if (kvmClients[i].active && isMacInActiveLayout(kvmClients[i].mac)) {
                    firstConnectedPcMac = kvmClients[i].mac;
                    break;
                }
            }
        }
    }
    if (firstConnectedPcMac.length() == 0) return;

    // 1. Wired USB-C PC is ready immediately without BLE subscriptions
    if (usb_manager_is_pc_connected() && usb_device_get_bound_mac().equals(firstConnectedPcMac)) {
        isCalibrated = true;
        calibrateFirstConnectedPcToCenter(firstConnectedPcMac);
        return;
    }

    // 2. BLE PC: verify client is subscribed to HID before attempting calibration
    if (getTargetConnHandle(firstConnectedPcMac) == BLE_HS_CONN_HANDLE_NONE) {
        static uint32_t s_lastDeferLogMs = 0;
        uint32_t now = millis();
        if (now - s_lastDeferLogMs >= 1000) {
            s_lastDeferLogMs = now;
            logPrint("[KVM ENGINE] PC %s not yet subscribed to HID. Waiting for HID subscription...", firstConnectedPcMac.c_str());
        }
        return;
    }

    logPrint("[KVM ENGINE] PC %s is subscribed and mouse is ready. Calibrating center immediately!", firstConnectedPcMac.c_str());
    isCalibrated = true;
    if (bootCalibTaskHandle != NULL) {
        vTaskDelete(bootCalibTaskHandle);
        bootCalibTaskHandle = NULL;
    }
    xTaskCreate([](void* param) {
        String* pMac = (String*)param;
        calibrateFirstConnectedPcToCenter(*pMac);
        delete pMac;
        bootCalibTaskHandle = NULL;
        vTaskDelete(NULL);
    }, "bootCalibTask", 4096, new String(firstConnectedPcMac), 1, &bootCalibTaskHandle);
}

void onLayoutConfigurationUpdated(const String& preferredMac) {
    resetSubpixelAccumulators();
    if (monitorCount <= 0) {
        currentMonitorIndex = 0;
        isCalibrated = false;
        firstConnectedPcMac = "";
        return;
    }

    // 1. Prefer the PC where the user is actively operating Web BLE (if in new layout & HID-ready),
    // 2. Otherwise keep the PC where the cursor was prior to layout reload,
    // 3. Otherwise pick the first HID-ready PC in the new layout.
    String webMac = "";
    uint16_t webConn = getWebClientConnHandle();
    if (webConn != BLE_HS_CONN_HANDLE_NONE) {
        for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
            if (kvmClients[i].active && kvmClients[i].conn_id == webConn) {
                webMac = kvmClients[i].mac;
                break;
            }
        }
    }

    String chosenMac = "";
    if (webMac.length() > 0 && isMacInActiveLayout(webMac) && getTargetConnHandle(webMac) != BLE_HS_CONN_HANDLE_NONE) {
        chosenMac = webMac;
    } else if (preferredMac.length() > 0 && isMacInActiveLayout(preferredMac) && getTargetConnHandle(preferredMac) != BLE_HS_CONN_HANDLE_NONE) {
        chosenMac = preferredMac;
    } else {
        for (int i = 0; i < monitorCount; i++) {
            if (monitors[i].mac.length() > 0 && getTargetConnHandle(monitors[i].mac) != BLE_HS_CONN_HANDLE_NONE) {
                chosenMac = monitors[i].mac;
                break;
            }
        }
    }

    if (chosenMac.length() == 0) {
        currentMonitorIndex = 0;
        virtualX = monitors[0].x + (monitors[0].width / 2);
        virtualY = monitors[0].y + (monitors[0].height / 2);
        isCalibrated = false;
        firstConnectedPcMac = "";
        return;
    }

    int targetIdx = -1;
    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].mac.equals(chosenMac)) {
            if (targetIdx == -1) targetIdx = i;
            if (monitors[i].isPrimary) {
                targetIdx = i;
                break;
            }
        }
    }
    if (targetIdx < 0) targetIdx = 0;

    currentMonitorIndex = targetIdx;
    MonitorConfig& mon = monitors[currentMonitorIndex];
    virtualX = mon.x + (mon.width / 2);
    virtualY = mon.y + (mon.height / 2);
    firstConnectedPcMac = chosenMac;
    isCalibrated = true;
    s_wasBoundless = isBoundlessModeActive();

    uint16_t connHandle = getTargetConnHandle(mon.mac);
    if (connHandle != BLE_HS_CONN_HANDLE_NONE && !s_wasBoundless) {
        sendAbsoluteCoordinates(connHandle, currentMonitorIndex, virtualX, virtualY, "LAYOUT SWITCH");
    }
    syncPhysicalKeyboardLedsForPc(mon.mac);
    led_indicator_trigger_flash(mon.os, 300);
    logPrint("[LAYOUT SWITCH] Centered cursor at (%ld, %ld) on Mon #%d (%s, PC: %s)",
             virtualX, virtualY, mon.id, mon.name.c_str(), mon.mac.c_str());
}

/**
 * @brief Translates side mouse buttons (Back/Forward) to Cmd + [ and Cmd + ] for macOS.
 * @param buttons Raw mouse buttons bitmask.
 * @param connHandle Target BLE connection handle.
 * @return Filtered buttons bitmask with Back/Forward stripped for macOS.
 */
static uint8_t handleMacSideMouseButtons(uint8_t buttons, uint16_t connHandle) {
    static uint8_t s_lastMacNavButtons = 0;
    uint8_t pressed = (buttons & (0x08 | 0x10)) & ~s_lastMacNavButtons;
    uint8_t released = ~(buttons & (0x08 | 0x10)) & s_lastMacNavButtons;
    s_lastMacNavButtons = buttons & (0x08 | 0x10);

    if (keyboardInputChar && connHandle != BLE_HS_CONN_HANDLE_NONE) {
        // Button 4 (Back): 0x08 -> Cmd + [ (0x2F)
        if (pressed & 0x08) {
            uint8_t kbReport[8] = { 0x08, 0x00, 0x2F, 0x00, 0x00, 0x00, 0x00, 0x00 };
            sendHidReport(keyboardInputChar, connHandle, kbReport, sizeof(kbReport));
            logPrint("[MAC NAV] Back button -> Sent Cmd + [");
        } else if (released & 0x08) {
            uint8_t kbReport[8] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
            sendHidReport(keyboardInputChar, connHandle, kbReport, sizeof(kbReport));
        }

        // Button 5 (Forward): 0x10 -> Cmd + ] (0x30)
        if (pressed & 0x10) {
            uint8_t kbReport[8] = { 0x08, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00 };
            sendHidReport(keyboardInputChar, connHandle, kbReport, sizeof(kbReport));
            logPrint("[MAC NAV] Forward button -> Sent Cmd + ]");
        } else if (released & 0x10) {
            uint8_t kbReport[8] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
            sendHidReport(keyboardInputChar, connHandle, kbReport, sizeof(kbReport));
        }
    }

    // Mask out Back (0x08) and Forward (0x10) for macOS so it doesn't receive unhandled mouse button clicks
    return buttons & ~(0x08 | 0x10);
}

/**
 * @brief Checks if transition to another PC is permitted.
 * Blocks crossing PC boundaries when:
 * 1. Any mouse button is pressed/held (Left, Right, Middle, Back, Forward) - e.g. dragging, selecting.
 * 2. Any keyboard key or combination (modifiers like Shift/Ctrl/Alt/Cmd or regular keys) is held.
 *
 * @param mouseButtons Bitmask of currently pressed mouse buttons.
 * @return true if switching between PCs is allowed, false if locked to the current PC.
 */
bool isPcSwitchAllowed(uint8_t mouseButtons) {
    if (mouseButtons != 0) return false;

    return (g_edgeTransition == "c")
        ? (!(kbConnected || logi_bolt_is_keyboard_connected()) || isCtrlKeyPressed())
        : !isAnyKeyboardKeyPressed();
}

// =========================================================================================
// macOS USB-C Right-Drag Geometric Gesture Recognizer
//   - Counter-Clockwise Circle (↺): Bind USB-C (1000Hz) to LEFTMOST macOS PC in layout
//   - Clockwise Circle         (↻): Bind USB-C (1000Hz) to RIGHTMOST macOS PC in layout
//   - Horizontal Zigzag       (↔↔): Unbind USB-C back to Foreign Boundless mode
// Auto-sends Esc (0x29) and waits 15ms before releasing Right Mouse Button so macOS
// dismisses its right-mouse-down context menu without activating any menu item.
// =========================================================================================
enum MacUsbGestureType {
    MAC_GESTURE_NONE = 0,
    MAC_GESTURE_CCW_LEFT,
    MAC_GESTURE_CW_RIGHT,
    MAC_GESTURE_ZIGZAG_FOREIGN
};

static bool     s_gTracking       = false;
static bool     s_gInvalidated    = false;
static uint32_t s_gStartMs        = 0;
static int32_t  s_gRelX           = 0;
static int32_t  s_gRelY           = 0;
static int32_t  s_gMinX           = 0;
static int32_t  s_gMaxX           = 0;
static int32_t  s_gMinY           = 0;
static int32_t  s_gMaxY           = 0;
static int32_t  s_gSegDx          = 0;
static int32_t  s_gSegDy          = 0;
static bool     s_gHasPrevTheta   = false;
static float    s_gPrevTheta      = 0.0f;
static float    s_gTotalAngle     = 0.0f;
static float    s_gTotalAbsAngle  = 0.0f;
static int32_t  s_gAnchorX        = 0;
static int8_t   s_gHorizDir       = 0;
static uint8_t  s_gHorizStrokes   = 0;

static void resetMacUsbGestureState() {
    s_gTracking      = false;
    s_gInvalidated   = false;
    s_gStartMs       = 0;
    s_gRelX          = 0;
    s_gRelY          = 0;
    s_gMinX          = 0;
    s_gMaxX          = 0;
    s_gMinY          = 0;
    s_gMaxY          = 0;
    s_gSegDx         = 0;
    s_gSegDy         = 0;
    s_gHasPrevTheta  = false;
    s_gPrevTheta     = 0.0f;
    s_gTotalAngle    = 0.0f;
    s_gTotalAbsAngle = 0.0f;
    s_gAnchorX       = 0;
    s_gHorizDir      = 0;
    s_gHorizStrokes  = 0;
}

static bool isTargetingUsbMacNow() {
    if (!usb_device_is_connected() || usb_device_get_detected_os() != OS_MAC) return false;
    if (isForeignUsbOverrideActive()) return true;
    if (monitorCount > 0 && currentMonitorIndex >= 0 && currentMonitorIndex < monitorCount) {
        uint16_t curConn = getTargetConnHandle(monitors[currentMonitorIndex].mac);
        if (curConn == CONN_HANDLE_USB_DEVICE) return true;
        if (isBoundlessModeActive() && curConn == BLE_HS_CONN_HANDLE_NONE) {
            for (int i = 0; i < monitorCount; i++) {
                if (monitors[i].mac.length() > 0 && getTargetConnHandle(monitors[i].mac) == CONN_HANDLE_USB_DEVICE) {
                    return true;
                }
            }
        }
    }
    return false;
}

static bool processMacUsbRightDragGesture(uint8_t buttons, int16_t dx, int16_t dy) {
    if (!isTargetingUsbMacNow()) {
        if (s_gTracking || s_gInvalidated) resetMacUsbGestureState();
        return false;
    }

    bool rightHeld = (buttons & 0x02) != 0;
    bool otherHeld = (buttons & ~0x02) != 0;

    if (otherHeld) {
        // Any multi-button chord invalidates gesture tracking until all buttons are released
        s_gInvalidated = true;
        return false;
    }

    if (rightHeld) {
        if (s_gInvalidated) return false;

        if (!s_gTracking) {
            resetMacUsbGestureState();
            s_gTracking = true;
            s_gStartMs  = millis();
        }

        s_gRelX += dx;
        s_gRelY += dy;
        if (s_gRelX < s_gMinX) s_gMinX = s_gRelX;
        if (s_gRelX > s_gMaxX) s_gMaxX = s_gRelX;
        if (s_gRelY < s_gMinY) s_gMinY = s_gRelY;
        if (s_gRelY > s_gMaxY) s_gMaxY = s_gRelY;

        // 1. Chord-resampled angular winding integration (~14px chord step)
        s_gSegDx += dx;
        s_gSegDy += dy;
        if ((s_gSegDx * s_gSegDx + s_gSegDy * s_gSegDy) >= (14 * 14)) {
            float theta = atan2f((float)s_gSegDy, (float)s_gSegDx);
            if (s_gHasPrevTheta) {
                float dTheta = theta - s_gPrevTheta;
                while (dTheta >  3.14159265f) dTheta -= 6.28318530f;
                while (dTheta <= -3.14159265f) dTheta += 6.28318530f;
                s_gTotalAbsAngle += fabsf(dTheta);
                if (fabsf(dTheta) <= 2.55f) {
                    s_gTotalAngle += dTheta;
                }
            }
            s_gPrevTheta    = theta;
            s_gHasPrevTheta = true;
            s_gSegDx        = 0;
            s_gSegDy        = 0;
        }

        // 2. Horizontal Zigzag stroke counter (hysteresis 55px per horizontal leg)
        const int32_t ZIGZAG_MIN_STROKE_PX = 55;
        if (s_gHorizDir == 1 && s_gRelX > s_gAnchorX) {
            s_gAnchorX = s_gRelX;
        } else if (s_gHorizDir == -1 && s_gRelX < s_gAnchorX) {
            s_gAnchorX = s_gRelX;
        } else {
            int32_t diffX = s_gRelX - s_gAnchorX;
            if (diffX >= ZIGZAG_MIN_STROKE_PX && s_gHorizDir != 1) {
                s_gHorizDir = 1;
                if (s_gHorizStrokes < 250) s_gHorizStrokes++;
                s_gAnchorX = s_gRelX;
            } else if (diffX <= -ZIGZAG_MIN_STROKE_PX && s_gHorizDir != -1) {
                s_gHorizDir = -1;
                if (s_gHorizStrokes < 250) s_gHorizStrokes++;
                s_gAnchorX = s_gRelX;
            }
        }
        return false; // Let cursor move naturally on screen while user draws shape
    }

    // All buttons released: reset invalidation flag if no gesture was tracking
    if (!s_gTracking) {
        s_gInvalidated = false;
        return false;
    }

    // Right Mouse Button just released -> fold final packet movement & flush remaining chord segment
    if (dx != 0 || dy != 0) {
        s_gRelX += dx;
        s_gRelY += dy;
        if (s_gRelX < s_gMinX) s_gMinX = s_gRelX;
        if (s_gRelX > s_gMaxX) s_gMaxX = s_gRelX;
        if (s_gRelY < s_gMinY) s_gMinY = s_gRelY;
        if (s_gRelY > s_gMaxY) s_gMaxY = s_gRelY;
        s_gSegDx += dx;
        s_gSegDy += dy;
    }
    if (s_gHasPrevTheta && (s_gSegDx * s_gSegDx + s_gSegDy * s_gSegDy) >= (6 * 6)) {
        float theta = atan2f((float)s_gSegDy, (float)s_gSegDx);
        float dTheta = theta - s_gPrevTheta;
        while (dTheta >  3.14159265f) dTheta -= 6.28318530f;
        while (dTheta <= -3.14159265f) dTheta += 6.28318530f;
        s_gTotalAbsAngle += fabsf(dTheta);
        if (fabsf(dTheta) <= 2.55f) {
            s_gTotalAngle += dTheta;
        }
    }

    uint32_t elapsed = millis() - s_gStartMs;
    int32_t bboxW = s_gMaxX - s_gMinX;
    int32_t bboxH = s_gMaxY - s_gMinY;
    float signedAngle = s_gTotalAngle;
    float absAngle = s_gTotalAbsAngle;
    uint8_t strokes = s_gHorizStrokes;
    bool valid = !s_gInvalidated;
    resetMacUsbGestureState();

    if (!valid || elapsed < 100 || elapsed > 5000) {
        return false;
    }

    MacUsbGestureType recognized = MAC_GESTURE_NONE;
    float monotonicity = (absAngle > 0.01f) ? (fabsf(signedAngle) / absAngle) : 0.0f;

    // Check Circle (↺ CCW < 0 | ↻ CW > 0): >= 270 deg (4.71 rad), 2D box >= 60x60, balanced aspect, consistent turn
    if (bboxW >= 60 && bboxH >= 60 &&
        bboxW <= (bboxH * 7) / 2 && bboxH <= (bboxW * 7) / 2 &&
        fabsf(signedAngle) >= 4.71f && monotonicity >= 0.72f) {
        recognized = (signedAngle < 0.0f) ? MAC_GESTURE_CCW_LEFT : MAC_GESTURE_CW_RIGHT;
    }
    // Check Horizontal Zigzag (↔↔): >= 4 horizontal strokes, wide horizontal shape, non-circular
    else if (strokes >= 4 && bboxW >= 55 && (bboxW * 10 >= bboxH * 18) && fabsf(signedAngle) < 3.8f) {
        recognized = MAC_GESTURE_ZIGZAG_FOREIGN;
    }

    if (recognized == MAC_GESTURE_NONE) {
        return false; // Normal right-click / right-drag release
    }

    // 1. Dismiss macOS right-mouse-down context menu via Esc BEFORE releasing Right Mouse Button!
    uint8_t escPress[8]   = { 0, 0, 0x29, 0, 0, 0, 0, 0 }; // HID Escape
    uint8_t escRelease[8] = { 0, 0, 0,    0, 0, 0, 0, 0 };
    usb_device_send_keyboard(escPress);
    delay(12);
    usb_device_send_keyboard(escRelease);
    delay(15);
    sendRelative12Bit(CONN_HANDLE_USB_DEVICE, 0, 0, 0, 0, 0); // Safe Right Mouse Button Up
    delay(10);

    // 2. Apply selected Mac binding or return to Foreign Boundless
    if (recognized == MAC_GESTURE_ZIGZAG_FOREIGN) {
        logPrint("[MAC GESTURE] Horizontal Zigzag (↔↔, %d strokes, %ldx%ld px) -> Returned USB-C to Foreign Boundless mode!",
                 (int)strokes, (long)bboxW, (long)bboxH);
        usb_device_unbind_to_foreign();
        s_wasBoundless = true;
        resetSubpixelAccumulators();
        led_indicator_trigger_flash(OS_MAC, 300);
        return true;
    }

    // Collect distinct macOS PCs in active layout sorted left-to-right (by primary monitor center X, then Y)
    struct LayoutMacGroup {
        String mac;
        int primaryMonIdx;
        long centerX;
        long centerY;
    };
    LayoutMacGroup macGroups[MAX_SUPPORTED_KVM_CLIENTS];
    int macGroupCount = 0;

    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].os != OS_MAC || monitors[i].mac.length() == 0 || monitors[i].mac.equals("USB")) continue;
        int existing = -1;
        for (int g = 0; g < macGroupCount; g++) {
            if (macGroups[g].mac.equals(monitors[i].mac)) {
                existing = g;
                break;
            }
        }
        if (existing == -1) {
            if (macGroupCount < MAX_SUPPORTED_KVM_CLIENTS) {
                macGroups[macGroupCount].mac = monitors[i].mac;
                macGroups[macGroupCount].primaryMonIdx = i;
                macGroups[macGroupCount].centerX = monitors[i].x + (monitors[i].width / 2);
                macGroups[macGroupCount].centerY = monitors[i].y + (monitors[i].height / 2);
                macGroupCount++;
            }
        } else if (monitors[i].isPrimary && !monitors[macGroups[existing].primaryMonIdx].isPrimary) {
            macGroups[existing].primaryMonIdx = i;
            macGroups[existing].centerX = monitors[i].x + (monitors[i].width / 2);
            macGroups[existing].centerY = monitors[i].y + (monitors[i].height / 2);
        }
    }

    for (int i = 0; i < macGroupCount - 1; i++) {
        for (int j = i + 1; j < macGroupCount; j++) {
            bool swapNeeded = (macGroups[j].centerX < macGroups[i].centerX) ||
                              (macGroups[j].centerX == macGroups[i].centerX && macGroups[j].centerY < macGroups[i].centerY);
            if (swapNeeded) {
                LayoutMacGroup tmp = macGroups[i];
                macGroups[i] = macGroups[j];
                macGroups[j] = tmp;
            }
        }
    }

    float deg = signedAngle * (180.0f / 3.14159265f);
    if (macGroupCount == 0) {
        logPrint("[MAC GESTURE] %s circle (%.0f deg) recognized, but no macOS monitor exists in active layout! Staying in Foreign Boundless.",
                 recognized == MAC_GESTURE_CCW_LEFT ? "CCW (↺)" : "CW (↻)", deg);
        return true;
    }

    int chosenIdx = (recognized == MAC_GESTURE_CCW_LEFT) ? 0 : (macGroupCount - 1);
    String chosenMac = macGroups[chosenIdx].mac;
    int monIdx = macGroups[chosenIdx].primaryMonIdx;

    usb_device_set_bound_mac(chosenMac);
    currentMonitorIndex = monIdx;
    isCalibrated = true;
    virtualX = monitors[monIdx].x + (monitors[monIdx].width / 2);
    virtualY = monitors[monIdx].y + (monitors[monIdx].height / 2);
    s_wasBoundless = isBoundlessModeActive();
    resetSubpixelAccumulators();
    syncPhysicalKeyboardLedsForPc(chosenMac);
    sendAbsoluteCoordinates(CONN_HANDLE_USB_DEVICE, currentMonitorIndex, virtualX, virtualY, "MAC GESTURE BIND");
    led_indicator_trigger_flash(OS_MAC, 300);

    String cliName = getKvmClientNameByMac(chosenMac);
    logPrint("[MAC GESTURE] %s circle (%.0f deg, %ldx%ld px) -> Bound USB-C (1000Hz) to %s macOS PC '%s' [%s] (Mon #%d: %s)",
             recognized == MAC_GESTURE_CCW_LEFT ? "CCW (↺)" : "CW (↻)",
             deg, (long)bboxW, (long)bboxH,
             recognized == MAC_GESTURE_CCW_LEFT ? "LEFT" : "RIGHT",
             cliName.length() > 0 ? cliName.c_str() : "Mac",
             chosenMac.c_str(), monitors[monIdx].id, monitors[monIdx].name.c_str());
    return true;
}

void updateVirtualCursorAndSend(uint8_t buttons, int16_t dx, int16_t dy, int8_t scroll, int8_t hScroll) {
    g_lastUserActivityMs = millis();
    if (buttons != 0) {
        clearTextConverterHistory();
    }

    if (processMacUsbRightDragGesture(buttons, dx, dy)) {
        return;
    }

    if (isBoundlessModeActive()) {
        uint16_t connHandle = BLE_HS_CONN_HANDLE_NONE;
        int targetOs = OS_WINDOWS;

        if (isForeignUsbOverrideActive()) {
            connHandle = CONN_HANDLE_USB_DEVICE;
            int uOs = usb_device_get_detected_os();
            targetOs = (uOs >= 0) ? uOs : OS_WINDOWS;
        } else if (monitorCount > 0) {
            if (currentMonitorIndex < 0 || currentMonitorIndex >= monitorCount ||
                getTargetConnHandle(monitors[currentMonitorIndex].mac) == BLE_HS_CONN_HANDLE_NONE) {
                int bestIdx = -1;
                for (int i = 0; i < monitorCount; i++) {
                    if (monitors[i].mac.length() > 0 && getTargetConnHandle(monitors[i].mac) != BLE_HS_CONN_HANDLE_NONE) {
                        if (bestIdx == -1 || monitors[i].isPrimary) {
                            bestIdx = i;
                            if (monitors[i].isPrimary) break;
                        }
                    }
                }
                if (bestIdx != -1) {
                    currentMonitorIndex = bestIdx;
                    virtualX = monitors[bestIdx].x + (monitors[bestIdx].width / 2);
                    virtualY = monitors[bestIdx].y + (monitors[bestIdx].height / 2);
                }
            }
            if (currentMonitorIndex >= 0 && currentMonitorIndex < monitorCount) {
                connHandle = getTargetConnHandle(monitors[currentMonitorIndex].mac);
                targetOs = monitors[currentMonitorIndex].os;
            }
        } else {
            for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                if (kvmClients[i].active && kvmClients[i].hidSubscribed && kvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE) {
                    connHandle = kvmClients[i].conn_id;
                    break;
                }
            }
        }

        if (!s_wasBoundless) {
            s_wasBoundless = true;
            resetSubpixelAccumulators();
            logPrint("[KVM ENGINE] 🚀 Direct Pass-Through (Boundless) mode active -> 1:1 raw mouse movement");
        }

        if (connHandle == BLE_HS_CONN_HANDLE_NONE) return;

        uint8_t sendButtons = buttons;
        if (targetOs == OS_MAC) {
            sendButtons = handleMacSideMouseButtons(buttons, connHandle);
        }
        sendRelative12Bit(connHandle, dx, dy, sendButtons, scroll, hScroll);
        return;
    }

    if (!isCalibrated) {
        scheduleBootCalibration();
        return;
    }

    if (s_wasBoundless) {
        s_wasBoundless = false;
        if (currentMonitorIndex < 0 || currentMonitorIndex >= monitorCount ||
            getTargetConnHandle(monitors[currentMonitorIndex].mac) == BLE_HS_CONN_HANDLE_NONE) {
            for (int i = 0; i < monitorCount; i++) {
                if (monitors[i].mac.length() > 0 && getTargetConnHandle(monitors[i].mac) != BLE_HS_CONN_HANDLE_NONE) {
                    currentMonitorIndex = i;
                    if (monitors[i].isPrimary) break;
                }
            }
        }
        MonitorConfig& mon = monitors[currentMonitorIndex];
        virtualX = mon.x + (mon.width / 2);
        virtualY = mon.y + (mon.height / 2);
        resetSubpixelAccumulators();
        uint16_t syncConn = getTargetConnHandle(mon.mac);
        if (syncConn != BLE_HS_CONN_HANDLE_NONE) {
            sendAbsoluteCoordinates(syncConn, currentMonitorIndex, virtualX, virtualY, "MULTI-PC SYNC");
        }
        logPrint("[KVM ENGINE] 🌐 Multi-PC mode engaged (%d layout PCs active) -> Borders enabled on Mon #%d (%s)",
                 getConnectedLayoutPcCount(), mon.id, mon.name.c_str());
    }

    MonitorConfig& currentMon = monitors[currentMonitorIndex];
    uint16_t connHandle = getTargetConnHandle(currentMon.mac);
    int16_t sendDx = dx;
    int16_t sendDy = dy;

    // --- Nested: Calibrate virtual cursor to stay within monitor bounds ---
    auto monitorEdgeCalibration = [&](int shift = 0) {
        if (virtualX < currentMon.x) { // Left edge
            virtualX = currentMon.x - shift;
            sendDx -= 127;
        }
        if (virtualY < currentMon.y) { // Top edge
            virtualY = currentMon.y - shift;
            sendDy -= 127;
        }
        if (virtualX >= currentMon.x + currentMon.width) { // Right edge
            virtualX = currentMon.x + currentMon.width - 1 + shift;
            sendDx += 127;
        }
        if (virtualY >= currentMon.y + currentMon.height) { // Bottom edge
            virtualY = currentMon.y + currentMon.height - 1 + shift;
            sendDy += 127;
        }
        led_trigger_bright_pulse(currentMon.os);
        static uint32_t lastCalibLog = 0;
        if (millis() - lastCalibLog > 500) {
            lastCalibLog = millis();
            logPrint("[CALIBRATION EDGE] Cursor at (%ld, %ld) on %s", virtualX, virtualY, currentMon.name.c_str());
        }
    };

    if (currentMon.scale != 100) {
        float scaleFactor = currentMon.scale / 100.0f;

        float rawEffX = ((float)sendDx * scaleFactor) + effectiveSubpixelX;
        float rawEffY = ((float)sendDy * scaleFactor) + effectiveSubpixelY;

        long effectiveDx = (long)truncf(rawEffX);
        long effectiveDy = (long)truncf(rawEffY);

        effectiveSubpixelX = rawEffX - (float)effectiveDx;
        effectiveSubpixelY = rawEffY - (float)effectiveDy;
        
        virtualX += effectiveDx;
        virtualY += effectiveDy;
    } else {
        virtualX += sendDx;
        virtualY += sendDy;
    }

    // Find which monitor we are currently in
    int newMonitorIndex = -1;
    for (int i = 0; i < monitorCount; i++) {
        if (virtualX >= monitors[i].x && virtualX < monitors[i].x + monitors[i].width &&
            virtualY >= monitors[i].y && virtualY < monitors[i].y + monitors[i].height) {
            newMonitorIndex = i;
            break;
        }
    }

    if (newMonitorIndex == -1) {
        monitorEdgeCalibration();
        resetSubpixelAccumulators();
    } else if (newMonitorIndex != currentMonitorIndex) {
        if (monitors[newMonitorIndex].mac.equals(currentMon.mac)) {
            currentMonitorIndex = newMonitorIndex;
            logPrint("[MONITOR SWITCH] Cursor at (%ld, %ld) crossed to Monitor #%d (%s)",
                virtualX, virtualY, monitors[newMonitorIndex].id, monitors[newMonitorIndex].name.c_str());
            led_trigger_bright_pulse(currentMon.os);
        } else {
                uint16_t targetConn = getTargetConnHandle(monitors[newMonitorIndex].mac);
                if (targetConn == BLE_HS_CONN_HANDLE_NONE || !isPcSwitchAllowed(buttons)) {
                    monitorEdgeCalibration();
                } else {
                    monitorEdgeCalibration(1);
                    // Send safe key release to old PC so no keys remain stuck
                    if (keyboardInputChar) {
                        uint8_t keyRelease[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
                        sendHidReport(keyboardInputChar, connHandle, keyRelease, sizeof(keyRelease));
                    }
                    currentMonitorIndex = newMonitorIndex;
                    const MonitorConfig& dstMon = monitors[newMonitorIndex];
                    String dstCliName = getKvmClientNameByMac(dstMon.mac);
                    if (dstCliName.length() == 0) dstCliName = dstMon.mac;
                    if (targetConn == CONN_HANDLE_USB_DEVICE) {
                        logPrint("[PC SWITCH] Cursor saved at (%ld, %ld) -> Target: USB-C (1000Hz HID) | %s PC '%s' [%s]",
                                 virtualX, virtualY, getOsDisplayName(dstMon.os), dstCliName.c_str(), dstMon.mac.c_str());
                    } else {
                        logPrint("[PC SWITCH] Cursor saved at (%ld, %ld) -> Target: BLE conn %u | %s PC '%s' [%s]",
                                 virtualX, virtualY, (unsigned)targetConn, getOsDisplayName(dstMon.os), dstCliName.c_str(), dstMon.mac.c_str());
                    }
                    // updateKvmPowerAndRateProfiles(monitors[newMonitorIndex].mac, true);
                    syncPhysicalKeyboardLedsForPc(monitors[newMonitorIndex].mac);
                    sendAbsoluteCoordinates(targetConn, newMonitorIndex, virtualX, virtualY, "PC SWITCH");
                }
        }
        resetSubpixelAccumulators();
    }

    uint8_t sendButtons = buttons;
    if (currentMon.os == OS_MAC) {
        sendButtons = handleMacSideMouseButtons(buttons, connHandle);
    }

    sendRelative12Bit(connHandle, sendDx, sendDy, sendButtons, scroll, hScroll);
}

// Process raw mouse HID report on Core 1 (called by kvm_engine_task)
void processMouseRawEvent(const uint8_t* pData, size_t length) {
    if (!pData || length < 6) return;
    // Logitech MX Master 3S standard HID mouse buttons (Bits 0..4: Left, Right, Middle, Back, Forward)
    uint8_t buttons = pData[0] & 0x1F;
    // 12-bit X extraction
    int16_t x = pData[2] | ((pData[3] & 0x0F) << 8);
    if (x & 0x800) x |= 0xF000; // Sign extend to 16-bit
    // 12-bit Y extraction
    int16_t y = (pData[3] >> 4) | (pData[4] << 4);
    if (y & 0x800) y |= 0xF000; // Sign extend to 16-bit
    int8_t scroll = (int8_t)pData[5];
    int8_t hScroll = (length > 6) ? (int8_t)pData[6] : 0;
    // logPrint("[DECODE] Raw: %02X %02X %02X %02X %02X %02X %02X -> Btn: 0x%02X, dX: %d, dY: %d, VS: %d, HS: %d | Pos: (%ld, %ld) Mon #%d (%s)",
    //             pData[0], pData[1], pData[2], pData[3], pData[4], pData[5], (length > 6 ? pData[6] : 0),
    //             buttons, x, y, scroll, hScroll, virtualX, virtualY,
    //             monitors[currentMonitorIndex].id, monitors[currentMonitorIndex].name.c_str());
    updateVirtualCursorAndSend(buttons, x, y, scroll, hScroll);
}

// Callback when HID data is received from the mouse (runs on Core 0 in nimble_host)
// Fast non-blocking handoff to Core 1 FreeRTOS queue (< 1 microsecond)
void MouseNotifyCallback(NimBLERemoteCharacteristic* pBLERemoteCharacteristic, uint8_t* pData, size_t length, bool isNotify) {
    if (!pData || length < 6 || !g_inputEventQueue) return;

    InputEvent ev;
    ev.type = INPUT_EVENT_MOUSE_RAW;
    ev.charHandle = 0;
    ev.length = (uint8_t)min((size_t)sizeof(ev.raw), length);
    memcpy(ev.raw, pData, ev.length);
    xQueueSend(g_inputEventQueue, &ev, 0);
}
