#pragma once

// Updates the firmware of a BLDC-Driver board over CAN or CAN FD, from a host
// such as the robot's controller (ESP32-S3: classic CAN; ESP32-S31: CAN FD).
// Portable C++ (no Arduino or ESP-IDF calls): the host supplies the CAN
// sending and a clock (CanPort), the image bytes (ImageSource), and passes
// every CAN frame it receives to onFrame(). Nothing blocks: call poll() often
// (every loop pass; the transfer goes as fast as poll() is called).
//
// The protocol is in the firmware repository: Firmware/include/can_protocol.h
// (CMD_FW_UPDATE, BL_*) and docs/firmware-update.md. The constants below
// must match it; test/updater_test.cpp checks that they do.
//
//   bldc::Updater up(port);
//   if (!up.start(node, image)) { ...not an update image... }
//   while (up.busy()) { up.poll(); ...feed received frames to up.onFrame()... }
//   if (up.state() == bldc::Updater::State::Done) ...
//
// Images are the <board>-<version>.bin files the firmware build writes (not
// the -full ones, which are for USB). Several boards: update them one after
// the other (one Updater, start() again when it is done).

#include <stddef.h>
#include <stdint.h>

namespace bldc {

struct CanFrame {
    uint32_t id = 0;     // standard 11-bit ID
    uint8_t  len = 0;    // 0-8 classic, up to 64 CAN FD
    bool     fd = false; // CAN FD frame (sent with bit-rate switch)
    uint8_t  data[64] = {};
};

// What the updater needs from the host.
class CanPort {
public:
    virtual ~CanPort() = default;
    // Queue a frame without waiting. false = no room now: the updater tries
    // again on the next poll().
    virtual bool send(const CanFrame &frame) = 0;
    // true: send CAN FD frames (64-byte data frames, bit-rate switch). The
    // board answers in the format it receives.
    virtual bool canFd() const = 0;
    virtual uint32_t millis() const = 0;
};

// The image: a file in flash (LittleFS, SPIFFS), PSRAM, ... read in pieces of
// up to 2 KB.
class ImageSource {
public:
    virtual ~ImageSource() = default;
    virtual uint32_t size() const = 0;
    virtual bool read(uint32_t offset, uint8_t *dst, uint32_t len) = 0;
};

// What an image says about itself (its header).
struct ImageInfo {
    bool     valid = false;  // a BLDC-Driver update image
    uint8_t  boardId = 0;    // CMD_GET_BOARD_INFO page 0, byte 7 of the board it is for
    uint8_t  major = 0, minor = 0, patch = 0;
    uint32_t size = 0;
};
ImageInfo inspectImage(ImageSource &image);

uint32_t crc32(const uint8_t *data, size_t len, uint32_t crc = 0); // IEEE, as zlib; chainable

class Updater {
public:
    enum class State : uint8_t {
        Idle,
        Probe,           // is the board in its firmware or its bootloader?
        BoardInfo,       // firmware: board ID and CAN update support
        EnterBootloader, // CMD_FW_UPDATE
        WaitBootloader,  // BL_STATUS until the bootloader answers
        Begin,           // BL_BEGIN
        Block,           // BL_BLOCK
        Data,            // the block's data frames
        BlockEnd,        // BL_BLOCK_END
        Finish,          // BL_FINISH
        StartFirmware,   // BL_START_APP
        WaitFirmware,    // CMD_GET_INFO until the new firmware answers
        Done,
        Failed,
    };

    enum class Error : uint8_t {
        None,
        BadImage,       // not an update image
        ReadFailed,     // ImageSource::read failed
        NoReply,        // the board did not answer (in step failedIn())
        NoBootloader,   // firmware without the CAN bootloader: flash once over USB
        WrongBoard,     // the image is for another board
        Refused,        // the board answered with an error (blStatus())
        BlockFailed,    // a block failed 3 times (blStatus() of the last try)
        WrongVersion,   // after the update another version runs (old image?)
    };

    explicit Updater(CanPort &port) : port_(port) {}

    // Starts updating `node` (1-15; 0 = a board without a node ID, which the
    // bootloader answers as node 0). false if the image is not an update image.
    bool start(uint8_t node, ImageSource &image);
    void poll();
    // Pass every frame received from the bus (other frames are ignored).
    void onFrame(const CanFrame &frame);
    // Stops at once. The board stays in its bootloader if the update had
    // begun (start() again to finish it; nothing is lost).
    void cancel();

    bool busy() const { return state_ != State::Idle && state_ != State::Done && state_ != State::Failed; }
    State state() const { return state_; }
    Error error() const { return error_; }
    State failedIn() const { return failedIn_; }
    uint8_t blStatus() const { return blStatus_; } // BlStatus of the last refusal
    uint8_t progressPercent() const;
    const ImageInfo &image() const { return info_; }
    uint8_t bootloaderVersion() const { return blVersion_; }
    static const char *stateName(State s);
    static const char *errorName(Error e);

    // Protocol constants (Firmware/include/can_protocol.h).
    static constexpr uint32_t kCommandIdBase = 0x020, kTelemetryIdBase = 0x100, kDataIdBase = 0x300;
    static constexpr uint32_t kBlockSize = 2048;
    static constexpr uint8_t kGetInfo = 0x20, kGetBoardInfo = 0x27, kFwUpdate = 0x2B, kNack = 0xFE;
    static constexpr uint8_t kBlStatus = 0x50, kBlBegin = 0x51, kBlBlock = 0x52, kBlBlockEnd = 0x53,
                             kBlFinish = 0x54, kBlStartApp = 0x55;
    static constexpr uint8_t kFwUpdateKey0 = 0xB0, kFwUpdateKey1 = 0x07;
    static constexpr uint32_t kCapCanUpdate = 1u << 3;
    static constexpr uint32_t kAppHeaderMagic = 0x50414253; // "SBAP", image bytes 0x1C-0x1F

private:
    enum class Reply : uint8_t { Waiting, Got, Nack, Timeout };

    void request(const uint8_t *data, uint8_t len, uint32_t timeoutMs);
    Reply reply();
    void sendRequest();
    void fail(Error e);
    void go(State s) { state_ = s; tries_ = 0; }
    bool loadBlock();
    void requestBlockEnd();
    void sendData();
    uint32_t blockBytes(uint32_t b) const;
    uint32_t blockCount() const { return (info_.size + kBlockSize - 1) / kBlockSize; }

    CanPort &port_;
    ImageSource *image_ = nullptr;
    ImageInfo info_;
    uint8_t node_ = 0;
    State state_ = State::Idle, failedIn_ = State::Idle;
    Error error_ = Error::None;
    uint8_t blStatus_ = 0, blVersion_ = 0, tries_ = 0;

    // The request waiting for its reply.
    CanFrame req_;
    bool reqUnsent_ = false;
    uint32_t reqAt_ = 0, reqTimeout_ = 0;
    bool gotReply_ = false, gotNack_ = false;
    CanFrame reply_;

    uint32_t block_ = 0, sent_ = 0, blockCrc_ = 0;
    uint32_t waitStart_ = 0; // WaitBootloader / WaitFirmware
    uint8_t buf_[kBlockSize];
};

} // namespace bldc
