// Updates BLDC-Driver / MiniFOC boards over CAN from an ESP32 controller.
//
//   ESP32-S3  : classic CAN, 1 Mbit/s (8-byte data frames)
//   ESP32-S31 : CAN FD, 1 Mbit/s arbitration, 5 Mbit/s data (64-byte frames)
//
// The update image (<board>-<version>.bin from the firmware build, not the
// -full one) lives in LittleFS: put it in data/ and run "Upload Filesystem
// Image", or let the controller's web page store an uploaded file there.
// Serial monitor commands:
//   update <node> [file]   update one board (default file /bldc-driver.bin)
//   cancel                 stop (the board waits in its bootloader; update again)
//
// Everything here is non-blocking: the FOC boards keep running until their
// own update starts, and the controller's loop keeps going during it.

#include <Arduino.h>
#include <ACAN_ESP32FD.h>
#include <LittleFS.h>

#include "BldcCanUpdater.h"

#ifndef CAN_TX_PIN
#define CAN_TX_PIN GPIO_NUM_4
#endif
#ifndef CAN_RX_PIN
#define CAN_RX_PIN GPIO_NUM_5
#endif

static ACAN_ESP32FD can;

// ---- What the updater needs: sending, a clock, the image ------------------------------

class AcanPort : public bldc::CanPort {
public:
    bool send(const bldc::CanFrame &f) override {
        CANFDMessage m;
        m.id = f.id;
        m.ext = false;
        m.type = f.fd ? CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH : CANFDMessage::CAN_DATA;
        m.len = f.len;
        memcpy(m.data, f.data, f.len);
        return can.tryToSendFD(m); // false when the queue is full: the updater sends it again
    }
    bool canFd() const override { return can.isFDEnabled(); }
    uint32_t millis() const override { return ::millis(); }
};

class FileImage : public bldc::ImageSource {
public:
    bool open(const char *path) {
        file_ = LittleFS.open(path, "r");
        return (bool)file_;
    }
    void close() { if (file_) file_.close(); }
    uint32_t size() const override { return file_ ? (uint32_t)const_cast<File &>(file_).size() : 0; }
    bool read(uint32_t offset, uint8_t *dst, uint32_t len) override {
        return file_.seek(offset) && file_.read(dst, len) == len;
    }

private:
    File file_;
};

static AcanPort port;
static FileImage image;
static bldc::Updater updater(port);
static uint8_t lastPercent = 255;

// ---- CAN ----------------------------------------------------------------------------------

static bool canBegin() {
    uint32_t err;
    if (ACAN_ESP32FD::controllerSupportsFD()) {
        // Same bit timing as the boards: 1 Mbit/s at 87.5 %, data x5 at 75 %.
        ACAN_ESP32FD_Settings s(1000UL * 1000UL, 875, DataBitRateFactor::x5, 750);
        s.mTxPin = CAN_TX_PIN;
        s.mRxPin = CAN_RX_PIN;
        s.mDriverTransmitFIFOSize = 64; // room for a run of data frames
        err = can.beginFD(s);
    } else {
        ACAN_ESP32FD_Settings s(1000UL * 1000UL, 875);
        s.mTxPin = CAN_TX_PIN;
        s.mRxPin = CAN_RX_PIN;
        s.mDriverTransmitFIFOSize = 64;
        err = can.begin(s);
    }
    Serial.printf("CAN %s: %s\n", can.isFDEnabled() ? "FD" : "classic", err ? "FAILED" : "OK");
    return err == 0;
}

// Pass every received frame to the updater (the rest of the controller would
// look at them too: heartbeats, telemetry, ...).
static void canReceive() {
    CANFDMessage m;
    while (can.receiveFD(m)) {
        if (m.ext || m.type == CANFDMessage::CAN_REMOTE) continue;
        bldc::CanFrame f;
        f.id = m.id;
        f.len = m.len;
        f.fd = m.type != CANFDMessage::CAN_DATA;
        memcpy(f.data, m.data, m.len);
        updater.onFrame(f);
    }
    if (can.isBusOff()) can.recoverFromBusOff();
}

// ---- Commands ------------------------------------------------------------------------------

static void startUpdate(uint8_t node, const char *path) {
    if (updater.busy()) { Serial.println("an update is running"); return; }
    image.close();
    if (!image.open(path)) { Serial.printf("no file %s\n", path); return; }
    const bldc::ImageInfo info = bldc::inspectImage(image);
    if (!info.valid) { Serial.printf("%s is not a BLDC-Driver update image\n", path); return; }
    Serial.printf("node %u: firmware %u.%u.%u for board %u (%lu bytes) over %s\n", node, info.major, info.minor,
                  info.patch, info.boardId, (unsigned long)info.size, port.canFd() ? "CAN FD" : "classic CAN");
    lastPercent = 255;
    updater.start(node, image);
}

static void serialCommands() {
    static char line[80];
    static size_t n = 0;
    while (Serial.available()) {
        const char c = (char)Serial.read();
        if (c != '\n' && c != '\r') {
            if (n < sizeof line - 1) line[n++] = c;
            continue;
        }
        line[n] = 0;
        n = 0;
        unsigned node = 0;
        char path[64] = "/bldc-driver.bin";
        if (sscanf(line, "update %u %63s", &node, path) >= 1 && node <= 15) startUpdate((uint8_t)node, path);
        else if (strcmp(line, "cancel") == 0) { updater.cancel(); Serial.println("cancelled"); }
        else if (line[0]) Serial.println("commands: update <node> [file], cancel");
    }
}

static void report() {
    static bldc::Updater::State shown = bldc::Updater::State::Idle;
    const auto s = updater.state();
    if (s != shown) {
        shown = s;
        switch (s) {
            case bldc::Updater::State::Done:
                Serial.printf("done: firmware %u.%u.%u running\n", updater.image().major, updater.image().minor, updater.image().patch);
                break;
            case bldc::Updater::State::Failed:
                Serial.printf("FAILED: %s (while %s, status %u)\n", bldc::Updater::errorName(updater.error()),
                              bldc::Updater::stateName(updater.failedIn()), updater.blStatus());
                break;
            default:
                Serial.printf("%s\n", bldc::Updater::stateName(s));
        }
    }
    const uint8_t p = updater.progressPercent();
    if (updater.busy() && p / 10 != lastPercent / 10) {
        lastPercent = p;
        Serial.printf("%u %%\n", p);
    }
}

void setup() {
    Serial.begin(115200);
    delay(2000);
    if (!LittleFS.begin(true)) Serial.println("LittleFS FAILED");
    canBegin();
    Serial.println("commands: update <node> [file], cancel");
}

void loop() {
    canReceive();
    updater.poll();
    report();
    serialCommands();
}
