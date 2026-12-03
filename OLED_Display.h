#ifndef OLED_DISPLAY_H
#define OLED_DISPLAY_H

#include <Arduino.h>
#include <Wire.h>
#include "OLED_Images.h"

// 128x32 机器人眼睛表情状态
enum EyeMood : uint8_t {
    EYE_BOOT = 0,          // 开机缓缓睁眼
    EYE_IDLE,              // 待机自然眨眼 + 偶尔左右张望
    EYE_WAKE,              // 语音唤醒：双眼睁大聚焦 + 闪光高光
    EYE_FORWARD,           // 前进/高速：专注冲刺眉眼
    EYE_LOOK,              // 转向：眼球跟随左右扫视
    EYE_WINK_L,            // 左歪头/左探头：左眼眨眼 Wink
    EYE_WINK_R,            // 右歪头/右探头：右眼眨眼 Wink
    EYE_HAPPY,             // 站高/夸奖/复活/跳舞：^ ^ 弯月开心眼
    EYE_DIZZY,             // 连续自转超2秒：@ o 晕眩旋转眼
    EYE_FALLEN,            // 摔倒：> < 惊慌抖动眼
    EYE_BATTERY_SHOW,      // 查电量/半电提示：眼睛 + 中央电量格
    EYE_LOW_BAT,           // 低电断力保护：困倦垂眼 + 闪烁空电池
    EYE_SLEEP              // 休息/睡觉：闭眼横线 + 飘浮 Z z
};

class OLED_Display {
public:
    OLED_Display(uint8_t sdaPin, uint8_t sclPin, uint8_t addr = 0x3C);
    void init(TwoWire *wire);
    void clear();
    void full();
    void displayPicture(const unsigned char *image);
    void displayReversePicture(const unsigned char *image);
    void blink(const unsigned char *image, uint16_t blinkCount = 5, uint16_t onTime = 500, uint16_t offTime = 500);

    // 动态眼睛引擎接口（非阻塞，单次 flushStep 仅占 I2C ~0.4ms，绝不卡 FOC 平衡）
    void setTemporaryMood(EyeMood mood, unsigned long durationMs, uint8_t batteryPct = 100);
    void clearTemporaryMood();
    void updateEyes(bool fallen, uint8_t batFlag, int batAdc, bool sleeping,
                    float moveY, float steerRateDegS, int8_t peekDir);
    void flushStep();      // 在主循环每次调用，分片发送 16 字节，脏帧才发
    void flushBlocking();  // 仅在 setup() 开机画面使用

private:
    static const uint8_t OLED_COLUMN_NUMBER = 128;
    static const uint8_t OLED_LINE_NUMBER = 32;
    static const uint8_t OLED_PAGE_NUMBER = OLED_LINE_NUMBER / 8;

    uint8_t _addr;
    uint8_t _sdaPin;
    uint8_t _sclPin;
    TwoWire *_wire;

    // 512 字节 1-bit 帧缓冲 + 上一帧镜像（仅画面变化时刷屏，平时 0 I2C 占用）
    uint8_t _fb[OLED_PAGE_NUMBER][OLED_COLUMN_NUMBER];
    uint8_t _sentFb[OLED_PAGE_NUMBER][OLED_COLUMN_NUMBER];
    bool _flushActive;
    uint8_t _flushPage;
    uint8_t _flushCol;
    unsigned long _lastFlushUs;
    unsigned long _lastFrameMs;

    // 表情状态机
    EyeMood _tempMood;
    unsigned long _tempUntilMs;
    uint8_t _tempBatPct;
    unsigned long _nextBlinkMs;
    unsigned long _blinkStartMs;
    bool _blinking;
    unsigned long _nextGlanceMs;
    int8_t _glanceTarget;
    float _glanceCur;
    float _lookCur;

    void sendCommand(uint8_t command);
    void sendData(uint8_t data);
    void setColumn(uint8_t column);
    void setPage(uint8_t page);

    // 帧缓冲绘图原语
    void fbClear();
    inline void fbSetPx(int x, int y, bool on = true);
    void fbFillRoundRect(int x, int y, int w, int h, int r, bool on = true);
    void fbDrawLine(int x0, int y0, int x1, int y1, int thick = 2, bool on = true);
    void fbDrawHappyArc(int cx, int cy, int rx, int ry, int thick = 4);
    void fbDrawRing(int cx, int cy, int rOuter, int rInner);
    void fbDrawBattery(int x, int y, uint8_t pct, bool flashEmpty);
    void fbDrawZ(int x, int y, bool big);
    void renderEyeMood(EyeMood mood, unsigned long nowMs, float steerRateDegS, uint8_t batPct);

    static const unsigned char OLED_INIT_CMD[];
};

#endif
