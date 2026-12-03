#include "OLED_Display.h"
#include <math.h>
#include <string.h>

const unsigned char OLED_Display::OLED_INIT_CMD[] = {
  0xAE, // 关闭显示
  0xD5, // 设置时钟分频因子,震荡频率
  0x80,
  0xA8, // 设置驱动路数
  0x1F, // 1/32 (128x32)
  0xD3, // 显示偏移
  0x00,
  0x40, // 显示开始行
  0x8D, // 电荷泵
  0x14,
  0x20, // 内存地址模式：页地址模式
  0x02,
  0xA1, // 段重定义
  0xC8, // COM 扫描方向
  0xDA, // COM 硬件引脚配置
  0x02,
  0x81, // 对比度
  0xEF,
  0xD9, // 预充电周期
  0xF1,
  0xDB, // VCOMH
  0x30,
  0xA4, // 全局显示开启
  0xA6, // 正常显示
  0xAF  // 开启显示
};

OLED_Display::OLED_Display(uint8_t sdaPin, uint8_t sclPin, uint8_t addr)
    : _addr(addr), _sdaPin(sdaPin), _sclPin(sclPin), _wire(nullptr),
      _flushActive(false), _flushPage(0), _flushCol(0),
      _lastFlushUs(0), _lastFrameMs(0),
      _tempMood(EYE_IDLE), _tempUntilMs(0), _tempBatPct(100),
      _nextBlinkMs(2500), _blinkStartMs(0), _blinking(false),
      _nextGlanceMs(4200), _glanceTarget(0), _glanceCur(0.0f), _lookCur(0.0f) {
    memset(_fb, 0, sizeof(_fb));
    memset(_sentFb, 0xFF, sizeof(_sentFb));
}

void OLED_Display::init(TwoWire *wire) {
    _wire = wire;
    for (uint8_t i = 0; i < sizeof(OLED_INIT_CMD); i++) {
        sendCommand(OLED_INIT_CMD[i]);
    }
    memset(_sentFb, 0xFF, sizeof(_sentFb));
    renderEyeMood(EYE_BOOT, millis(), 0.0f, 100);
    flushBlocking();
    _nextBlinkMs = millis() + 2600;
    _nextGlanceMs = millis() + 4500;
}

void OLED_Display::sendCommand(uint8_t command) {
    if (!_wire) return;
    _wire->beginTransmission(_addr);
    _wire->write(0x00);
    _wire->write(command);
    _wire->endTransmission();
}

void OLED_Display::sendData(uint8_t data) {
    if (!_wire) return;
    _wire->beginTransmission(_addr);
    _wire->write(0x40);
    _wire->write(data);
    _wire->endTransmission();
}

void OLED_Display::setColumn(uint8_t column) {
    sendCommand(0x10 | (column >> 4));
    sendCommand(0x00 | (column & 0x0F));
}

void OLED_Display::setPage(uint8_t page) {
    sendCommand(0xB0 + page);
}

void OLED_Display::clear() {
    fbClear();
    flushBlocking();
}

void OLED_Display::full() {
    memset(_fb, 0xFF, sizeof(_fb));
    flushBlocking();
}

void OLED_Display::displayPicture(const unsigned char *image) {
    memcpy(_fb, image, sizeof(_fb));
    flushBlocking();
}

void OLED_Display::displayReversePicture(const unsigned char *image) {
    uint8_t *dst = &_fb[0][0];
    for (size_t i = 0; i < sizeof(_fb); i++) {
        dst[i] = ~image[i];
    }
    flushBlocking();
}

void OLED_Display::blink(const unsigned char *image, uint16_t blinkCount, uint16_t onTime, uint16_t offTime) {
    for (uint16_t i = 0; i < blinkCount; i++) {
        displayReversePicture(image);
        delay(onTime);
        clear();
        delay(offTime);
    }
}

void OLED_Display::flushBlocking() {
    if (!_wire) return;
    for (uint8_t page = 0; page < OLED_PAGE_NUMBER; page++) {
        _wire->beginTransmission(_addr);
        _wire->write(0x00);
        _wire->write(0xB0 + page);
        _wire->write(0x10);
        _wire->write(0x00);
        _wire->endTransmission();

        for (uint8_t col = 0; col < OLED_COLUMN_NUMBER; col += 16) {
            _wire->beginTransmission(_addr);
            _wire->write(0x40);
            _wire->write(&_fb[page][col], 16);
            _wire->endTransmission();
        }
    }
    memcpy(_sentFb, _fb, sizeof(_fb));
    _flushActive = false;
}

void OLED_Display::flushStep() {
    if (!_wire || !_flushActive) return;
    unsigned long nowUs = micros();
    if (nowUs - _lastFlushUs < 1500) return;  // 节流：每 1.5ms 最多发 1 个 16 字节脏片（~0.5ms），保障 FOC 高频运行
    _lastFlushUs = nowUs;

    // 跳过与屏幕上完全一致的 16 字节块，减少无效 I2C 占用
    while (_flushPage < OLED_PAGE_NUMBER) {
        if (memcmp(&_fb[_flushPage][_flushCol], &_sentFb[_flushPage][_flushCol], 16) != 0) {
            _wire->beginTransmission(_addr);
            _wire->write(0x00);
            _wire->write(0xB0 + _flushPage);
            _wire->write(0x10 | (_flushCol >> 4));
            _wire->write(0x00 | (_flushCol & 0x0F));
            _wire->endTransmission();

            _wire->beginTransmission(_addr);
            _wire->write(0x40);
            _wire->write(&_fb[_flushPage][_flushCol], 16);
            _wire->endTransmission();

            memcpy(&_sentFb[_flushPage][_flushCol], &_fb[_flushPage][_flushCol], 16);

            _flushCol += 16;
            if (_flushCol >= OLED_COLUMN_NUMBER) {
                _flushCol = 0;
                _flushPage++;
            }
            if (_flushPage >= OLED_PAGE_NUMBER) {
                _flushActive = false;
            }
            return;  // 每次循环只发 1 块，绝不阻塞平衡环
        }
        _flushCol += 16;
        if (_flushCol >= OLED_COLUMN_NUMBER) {
            _flushCol = 0;
            _flushPage++;
        }
    }
    _flushActive = false;
}

void OLED_Display::fbClear() {
    memset(_fb, 0, sizeof(_fb));
}

inline void OLED_Display::fbSetPx(int x, int y, bool on) {
    if (x < 0 || x >= OLED_COLUMN_NUMBER || y < 0 || y >= OLED_LINE_NUMBER) return;
    uint8_t mask = (uint8_t)(1U << (y & 7));
    if (on) {
        _fb[y >> 3][x] |= mask;
    } else {
        _fb[y >> 3][x] &= (uint8_t)(~mask);
    }
}

void OLED_Display::fbFillRoundRect(int x, int y, int w, int h, int r, bool on) {
    if (w <= 0 || h <= 0) return;
    int maxR = (w < h ? w : h) / 2;
    if (r > maxR) r = maxR;
    int r2 = r * r;
    for (int py = y; py < y + h; py++) {
        int dy = 0;
        if (py < y + r) dy = (y + r) - py;
        else if (py >= y + h - r) dy = py - (y + h - r - 1);
        for (int px = x; px < x + w; px++) {
            int dx = 0;
            if (px < x + r) dx = (x + r) - px;
            else if (px >= x + w - r) dx = px - (x + w - r - 1);
            if (dx * dx + dy * dy <= r2) {
                fbSetPx(px, py, on);
            }
        }
    }
}

void OLED_Display::fbDrawLine(int x0, int y0, int x1, int y1, int thick, bool on) {
    int dx = abs(x1 - x0);
    int dy = abs(y1 - y0);
    int steps = (dx > dy) ? dx : dy;
    if (steps < 1) steps = 1;
    int half = thick / 2;
    for (int i = 0; i <= steps; i++) {
        int px = x0 + ((x1 - x0) * i) / steps;
        int py = y0 + ((y1 - y0) * i) / steps;
        for (int ty = -half; ty <= half; ty++) {
            for (int tx = -half; tx <= half; tx++) {
                fbSetPx(px + tx, py + ty, on);
            }
        }
    }
}

void OLED_Display::fbDrawHappyArc(int cx, int cy, int rx, int ry, int thick) {
    for (int px = cx - rx; px <= cx + rx; px++) {
        float nx = (float)(px - cx) / (float)rx;
        float inside = 1.0f - nx * nx;
        if (inside >= 0.0f) {
            int py = cy - (int)roundf(sqrtf(inside) * (float)ry);
            for (int k = 0; k < thick; k++) {
                fbSetPx(px, py + k, true);
            }
        }
    }
}

void OLED_Display::fbDrawRing(int cx, int cy, int rOuter, int rInner) {
    int ro2 = rOuter * rOuter;
    int ri2 = rInner * rInner;
    for (int dy = -rOuter; dy <= rOuter; dy++) {
        for (int dx = -rOuter; dx <= rOuter; dx++) {
            int d2 = dx * dx + dy * dy;
            if (d2 <= ro2 && d2 >= ri2) {
                fbSetPx(cx + dx, cy + dy, true);
            }
        }
    }
}

void OLED_Display::fbDrawBattery(int x, int y, uint8_t pct, bool flashEmpty) {
    // 18x9 精致电量图标
    for (int px = x; px < x + 16; px++) {
        fbSetPx(px, y, true);
        fbSetPx(px, y + 8, true);
    }
    for (int py = y; py <= y + 8; py++) {
        fbSetPx(x, py, true);
        fbSetPx(x + 15, py, true);
    }
    for (int py = y + 2; py <= y + 6; py++) {
        fbSetPx(x + 16, py, true);
        fbSetPx(x + 17, py, true);
    }
    bool showFill = !flashEmpty || (((millis() / 350) & 1) == 0);
    if (showFill) {
        int bars = (pct * 12 + 50) / 100;
        if (bars < 2 && pct > 0) bars = 2;
        if (bars > 12) bars = 12;
        for (int px = x + 2; px < x + 2 + bars; px++) {
            for (int py = y + 2; py <= y + 6; py++) {
                fbSetPx(px, py, true);
            }
        }
    }
}

void OLED_Display::fbDrawZ(int x, int y, bool big) {
    int s = big ? 6 : 4;
    for (int i = 0; i <= s; i++) {
        fbSetPx(x + i, y, true);
        fbSetPx(x + i, y + s, true);
        fbSetPx(x + s - i, y + i, true);
    }
}

void OLED_Display::setTemporaryMood(EyeMood mood, unsigned long durationMs, uint8_t batteryPct) {
    _tempMood = mood;
    _tempUntilMs = millis() + durationMs;
    _tempBatPct = batteryPct;
}

void OLED_Display::clearTemporaryMood() {
    _tempUntilMs = 0;
}

void OLED_Display::renderEyeMood(EyeMood mood, unsigned long nowMs, float steerRateDegS, uint8_t batPct) {
    fbClear();
    const int lx = 38;
    const int rx = 90;
    const int cy = 16;
    float t = nowMs * 0.001f;

    switch (mood) {
        case EYE_BOOT: {
            // 开机刚醒：舒缓半睁
            fbFillRoundRect(lx - 15, 11, 30, 10, 4, true);
            fbFillRoundRect(rx - 15, 11, 30, 10, 4, true);
            break;
        }
        case EYE_IDLE: {
            // 自然随机眨眼（每 2.8~5.2s 眨一次）+ 偶尔左右轻微张望
            if (!_blinking && (long)(nowMs - _nextBlinkMs) >= 0) {
                _blinking = true;
                _blinkStartMs = nowMs;
            }
            int h = 22;
            if (_blinking) {
                unsigned long dt = nowMs - _blinkStartMs;
                if (dt < 85) {
                    h = 22 - (int)(dt * 20 / 85);
                } else if (dt < 170) {
                    h = 2 + (int)((dt - 85) * 20 / 85);
                } else {
                    _blinking = false;
                    _nextBlinkMs = nowMs + 2800 + (nowMs * 37 % 2400);
                }
            }
            if ((long)(nowMs - _nextGlanceMs) >= 0) {
                uint8_t r = (uint8_t)((nowMs / 17) % 5);
                _glanceTarget = (r == 0) ? -6 : ((r == 1) ? 6 : 0);
                _nextGlanceMs = nowMs + ((_glanceTarget == 0) ? 3200 : 1400);
            }
            _glanceCur += (_glanceTarget - _glanceCur) * 0.25f;
            int gx = (int)roundf(_glanceCur);
            fbFillRoundRect(lx - 16 + gx, cy - h / 2, 32, h, 7, true);
            fbFillRoundRect(rx - 16 + gx, cy - h / 2, 32, h, 7, true);
            break;
        }
        case EYE_WAKE: {
            // 唤醒倾听：大眼睛 + 闪亮小高光
            int p = (int)roundf(sinf(t * 9.0f) * 1.2f);
            fbFillRoundRect(lx - 18, 2, 36, 28, 9, true);
            fbFillRoundRect(rx - 18, 2, 36, 28, 9, true);
            fbFillRoundRect(lx - 11 + p, 6, 5, 5, 2, false);
            fbFillRoundRect(rx - 11 + p, 6, 5, 5, 2, false);
            break;
        }
        case EYE_FORWARD: {
            // 前进/冲刺：微微压眉的酷炫专注眼
            int bob = (int)roundf(sinf(t * 14.0f));
            fbFillRoundRect(lx - 17, 6 + bob, 34, 20, 6, true);
            fbFillRoundRect(rx - 17, 6 + bob, 34, 20, 6, true);
            for (int i = 0; i < 36; i++) {
                int cutL = (i * 7) / 35;
                int cutR = ((35 - i) * 7) / 35;
                for (int y = 0; y < 6 + cutL + bob; y++) fbSetPx(lx - 18 + i, y, false);
                for (int y = 0; y < 6 + cutR + bob; y++) fbSetPx(rx - 18 + i, y, false);
            }
            break;
        }
        case EYE_LOOK: {
            // 转向扫视：按真实转向方向偏移眼睛（面向屏幕视角，右转看左、左转看右）
            float targetLook = constrain(-steerRateDegS / 9.0f, -11.0f, 11.0f);
            _lookCur += (targetLook - _lookCur) * 0.35f;
            int shift = (int)roundf(_lookCur);
            int wL = (shift < -2) ? 28 : 34;
            int wR = (shift > 2)  ? 28 : 34;
            fbFillRoundRect(lx - wL / 2 + shift, 5, wL, 22, 7, true);
            fbFillRoundRect(rx - wR / 2 + shift, 5, wR, 22, 7, true);
            break;
        }
        case EYE_WINK_L: {
            // 左探头：一侧大眼 + 另一侧俏皮 Wink
            fbFillRoundRect(lx - 16, 4, 32, 24, 8, true);
            fbDrawHappyArc(rx, 20, 15, 8, 4);
            break;
        }
        case EYE_WINK_R: {
            // 右探头：镜像俏皮 Wink
            fbDrawHappyArc(lx, 20, 15, 8, 4);
            fbFillRoundRect(rx - 16, 4, 32, 24, 8, true);
            break;
        }
        case EYE_HAPPY: {
            // 开心弯月 ^ ^
            int bounce = (int)roundf(sinf(t * 7.0f) * 2.0f);
            fbDrawHappyArc(lx, 22 + bounce, 16, 11, 5);
            fbDrawHappyArc(rx, 22 + bounce, 16, 11, 5);
            break;
        }
        case EYE_DIZZY: {
            // 晕眩旋转大小同心圆 @ o
            float a = t * 8.0f;
            int ox = (int)roundf(cosf(a) * 3.0f);
            int oy = (int)roundf(sinf(a) * 2.5f);
            fbDrawRing(lx + ox, cy + oy, 12, 8);
            fbDrawRing(lx + ox, cy + oy, 5, 2);
            fbDrawRing(rx - ox, cy - oy, 9, 5);
            fbFillRoundRect(rx - ox - 1, cy - oy - 1, 3, 3, 1, true);
            break;
        }
        case EYE_FALLEN: {
            // 摔倒惊慌 > < 抖动眼
            int jx = (int)roundf(sinf(t * 28.0f) * 1.4f);
            fbDrawLine(lx - 12 + jx, 6, lx + 10 + jx, 16, 3, true);
            fbDrawLine(lx + 10 + jx, 16, lx - 12 + jx, 26, 3, true);
            fbDrawLine(rx + 12 + jx, 6, rx - 10 + jx, 16, 3, true);
            fbDrawLine(rx - 10 + jx, 16, rx + 12 + jx, 26, 3, true);
            break;
        }
        case EYE_BATTERY_SHOW: {
            // 查电量/半电：左右稍收拢的眼睛 + 正中电量图标
            int h = (batPct >= 75) ? 22 : 14;
            int top = (batPct >= 75) ? 5 : 12;
            fbFillRoundRect(16, top, 28, h, 5, true);
            fbFillRoundRect(84, top, 28, h, 5, true);
            fbDrawBattery(55, 12, batPct, batPct < 25);
            break;
        }
        case EYE_LOW_BAT: {
            // 低电断力：困倦半睁垂眼 + 正中闪烁空电池
            int droop = 12 + (int)roundf((sinf(t * 1.6f) + 1.0f) * 2.5f);
            int h = 27 - droop;
            if (h < 3) h = 3;
            fbFillRoundRect(16, droop, 28, h, 4, true);
            fbFillRoundRect(84, droop, 28, h, 4, true);
            fbDrawBattery(55, 12, 15, true);
            break;
        }
        case EYE_SLEEP: {
            // 休眠：闭眼横线 + 右上角缓慢飘浮 Z z
            fbFillRoundRect(lx - 15, 18, 30, 3, 1, true);
            fbFillRoundRect(rx - 15, 18, 30, 3, 1, true);
            float phase = fmodf(t * 0.65f, 1.0f);
            fbDrawZ(110, 12 - (int)(phase * 8.0f), false);
            if (phase > 0.35f) {
                fbDrawZ(118, 8 - (int)((phase - 0.35f) * 10.0f), true);
            }
            break;
        }
    }
}

void OLED_Display::updateEyes(bool fallen, uint8_t batFlag, int batAdc, bool sleeping,
                              float moveY, float steerRateDegS, int8_t peekDir) {
    unsigned long nowMs = millis();
    if (nowMs - _lastFrameMs < 55) return;  // ~18 FPS 动画节拍
    _lastFrameMs = nowMs;

    // 电量百分比估算（2000~2420 -> 10%~100%）
    uint8_t batPct = 100;
    if (batAdc > 0) {
        long p = ((long)(batAdc - 1980) * 100L) / 440L;
        if (p < 10) p = 10;
        if (p > 100) p = 100;
        batPct = (uint8_t)p;
    }

    // 优先级裁决：低电保护 > 摔倒惊慌 > 临时互动表情 > 休眠 > 探头Wink > 转向扫视 > 前进冲刺 > 待机眨眼
    EyeMood mood = EYE_IDLE;
    uint8_t showPct = batPct;

    if (batFlag == 3) {
        mood = EYE_LOW_BAT;
    } else if (fallen) {
        mood = EYE_FALLEN;
    } else if (_tempUntilMs != 0 && (long)(nowMs - _tempUntilMs) < 0) {
        mood = _tempMood;
        if (_tempMood == EYE_BATTERY_SHOW) showPct = _tempBatPct;
    } else {
        _tempUntilMs = 0;
        if (sleeping) {
            mood = EYE_SLEEP;
        } else if (peekDir < 0) {
            mood = EYE_WINK_L;
        } else if (peekDir > 0) {
            mood = EYE_WINK_R;
        } else if (fabsf(steerRateDegS) > 8.0f) {
            mood = EYE_LOOK;
        } else if (fabsf(moveY) > 0.4f) {
            mood = EYE_FORWARD;
        } else {
            mood = EYE_IDLE;
        }
    }

    renderEyeMood(mood, nowMs, steerRateDegS, showPct);

    // 仅当新渲染的画面与屏幕现有内容存在差异时，启动非阻塞分片刷屏
    if (!_flushActive && memcmp(_fb, _sentFb, sizeof(_fb)) != 0) {
        _flushActive = true;
        _flushPage = 0;
        _flushCol = 0;
    }
}
