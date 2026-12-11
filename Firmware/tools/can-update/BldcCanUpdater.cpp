#include "BldcCanUpdater.h"

#include <string.h>

namespace bldc {

namespace {

constexpr uint32_t REPLY_MS = 300;          // ordinary commands
constexpr uint32_t FLASH_REPLY_MS = 1000;   // BL_BEGIN, BL_BLOCK_END (erase + write a page, ~50 ms)
constexpr uint32_t FINISH_REPLY_MS = 2000;  // BL_FINISH (CRC of the image, block 0)
constexpr uint32_t BOOTLOADER_WAIT_MS = 5000;
constexpr uint32_t FIRMWARE_WAIT_MS = 5000;
constexpr uint32_t POLL_MS = 100;           // BL_STATUS / CMD_GET_INFO while waiting for a restart
constexpr uint8_t  TRIES = 3;
constexpr uint32_t APP_MAX_SIZE = 0x0801F800 - 0x08001000;

uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

// The largest CAN FD payload length that fits (no padding: every byte sent
// is image data).
uint8_t chunkLength(uint32_t left, bool fd) {
    if (!fd) return left < 8 ? (uint8_t)left : 8;
    static const uint8_t lengths[] = { 64, 48, 32, 24, 20, 16, 12 };
    for (uint8_t l : lengths)
        if (l <= left) return l;
    return left < 8 ? (uint8_t)left : 8;
}

} // namespace

uint32_t crc32(const uint8_t *data, size_t len, uint32_t crc) {
    crc = ~crc;
    while (len--) {
        crc ^= *data++;
        for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

ImageInfo inspectImage(ImageSource &image) {
    ImageInfo info;
    uint8_t h[0x2C];
    if (image.size() < 256 || !image.read(0, h, sizeof(h))) return info;
    if (le32(h + 0x1C) != Updater::kAppHeaderMagic) return info;
    info.size = le32(h + 0x20);
    info.boardId = h[0x28];
    info.major = h[0x29];
    info.minor = h[0x2A];
    info.patch = h[0x2B];
    info.valid = info.size == image.size() && info.size <= APP_MAX_SIZE;
    return info;
}

bool Updater::start(uint8_t node, ImageSource &image) {
    image_ = &image;
    node_ = node;
    info_ = inspectImage(image);
    error_ = Error::None;
    failedIn_ = State::Idle;
    blStatus_ = 0;
    blVersion_ = 0;
    block_ = sent_ = 0;
    if (!info_.valid) {
        state_ = State::Failed;
        error_ = Error::BadImage;
        return false;
    }
    // In the bootloader already (e.g. an update that stopped half-way)? The
    // firmware NACKs BL_STATUS.
    go(State::Probe);
    const uint8_t q[] = { kBlStatus };
    request(q, sizeof(q), REPLY_MS);
    return true;
}

void Updater::cancel() {
    state_ = State::Idle;
    reqUnsent_ = false;
}

void Updater::fail(Error e) {
    failedIn_ = state_;
    error_ = e;
    state_ = State::Failed;
    reqUnsent_ = false;
}

void Updater::request(const uint8_t *data, uint8_t len, uint32_t timeoutMs) {
    req_ = CanFrame();
    req_.id = kCommandIdBase + node_;
    req_.fd = port_.canFd();
    req_.len = len;
    memcpy(req_.data, data, len);
    reqTimeout_ = timeoutMs;
    gotReply_ = gotNack_ = false;
    reqUnsent_ = true;
    sendRequest();
}

void Updater::sendRequest() {
    if (reqUnsent_ && port_.send(req_)) {
        reqUnsent_ = false;
        reqAt_ = port_.millis();
    }
}

Updater::Reply Updater::reply() {
    if (reqUnsent_) return Reply::Waiting;
    if (gotReply_) return Reply::Got;
    if (gotNack_) return Reply::Nack;
    return port_.millis() - reqAt_ >= reqTimeout_ ? Reply::Timeout : Reply::Waiting;
}

void Updater::onFrame(const CanFrame &f) {
    if (!busy() || reqUnsent_ || f.id != kTelemetryIdBase + node_ || f.len < 1) return;
    const uint8_t cmd = req_.data[0];
    if (f.data[0] == cmd) {
        // Block replies name the block: a late answer to an earlier try is not this one's.
        if ((cmd == kBlBlock || cmd == kBlBlockEnd) && (f.len < 3 || f.data[1] != req_.data[1])) return;
        reply_ = f;
        gotReply_ = true;
    } else if (f.data[0] == kNack && f.len >= 2 && f.data[1] == cmd) {
        gotNack_ = true;
    }
}

uint32_t Updater::blockBytes(uint32_t b) const {
    const uint32_t left = info_.size - b * kBlockSize;
    return left < kBlockSize ? left : kBlockSize;
}

bool Updater::loadBlock() {
    const uint32_t n = blockBytes(block_);
    if (!image_->read(block_ * kBlockSize, buf_, n)) return false;
    blockCrc_ = crc32(buf_, n);
    return true;
}

void Updater::requestBlockEnd() {
    const uint32_t n = blockBytes(block_);
    const uint8_t q[] = { kBlBlockEnd, (uint8_t)block_,
                          (uint8_t)(blockCrc_ >> 24), (uint8_t)(blockCrc_ >> 16), (uint8_t)(blockCrc_ >> 8), (uint8_t)blockCrc_,
                          (uint8_t)(n >> 8), (uint8_t)n };
    state_ = State::BlockEnd; // keeps tries_
    request(q, sizeof(q), FLASH_REPLY_MS);
}

void Updater::sendData() {
    const uint32_t n = blockBytes(block_);
    const bool fd = port_.canFd();
    while (sent_ < n) {
        CanFrame f;
        f.id = kDataIdBase + node_;
        f.fd = fd;
        f.len = chunkLength(n - sent_, fd);
        memcpy(f.data, buf_ + sent_, f.len);
        if (!port_.send(f)) return; // the queue is full: go on next poll()
        sent_ += f.len;
    }
    requestBlockEnd();
}

void Updater::poll() {
    if (!busy()) return;
    sendRequest(); // a request the port had no room for
    const uint32_t now = port_.millis();

    if (state_ == State::Data) {
        sendData();
        return;
    }
    const Reply r = reply();
    if (r == Reply::Waiting) return;
    // Status byte of the reply: [cmd][status], or [cmd][block][status] for blocks.
    uint8_t status = 0xFF;
    if (r == Reply::Got) {
        const uint8_t at = (state_ == State::Block || state_ == State::BlockEnd) ? 2 : 1;
        if (reply_.len > at) status = reply_.data[at];
    }

    switch (state_) {
        case State::Probe:
            if (r == Reply::Got) { // the bootloader answered
                blVersion_ = reply_.data[1];
                if (reply_.len >= 4 && reply_.data[3] != info_.boardId) { fail(Error::WrongBoard); return; }
                go(State::Begin);
                const uint8_t q[] = { kBlBegin, (uint8_t)(info_.size >> 16), (uint8_t)(info_.size >> 8), (uint8_t)info_.size };
                request(q, sizeof(q), FLASH_REPLY_MS);
            } else if (r == Reply::Nack) { // the firmware answered
                go(State::BoardInfo);
                const uint8_t q[] = { kGetBoardInfo, 0 };
                request(q, sizeof(q), REPLY_MS);
            } else if (++tries_ < TRIES) {
                const uint8_t q[] = { kBlStatus };
                request(q, sizeof(q), REPLY_MS);
            } else {
                fail(Error::NoReply);
            }
            return;

        case State::BoardInfo:
            if (r == Reply::Got) {
                const uint32_t caps = (uint32_t)reply_.data[2] << 24 | (uint32_t)reply_.data[3] << 16
                                    | (uint32_t)reply_.data[4] << 8 | reply_.data[5];
                if (reply_.len < 8 || !(caps & kCapCanUpdate)) { fail(Error::NoBootloader); return; }
                if (reply_.data[7] != info_.boardId) { fail(Error::WrongBoard); return; }
                go(State::EnterBootloader);
                const uint8_t q[] = { kFwUpdate, kFwUpdateKey0, kFwUpdateKey1 };
                request(q, sizeof(q), REPLY_MS);
            } else if (r == Reply::Nack) {
                fail(Error::NoBootloader); // firmware before protocol 4
            } else if (++tries_ < TRIES) {
                const uint8_t q[] = { kGetBoardInfo, 0 };
                request(q, sizeof(q), REPLY_MS);
            } else {
                fail(Error::NoReply);
            }
            return;

        case State::EnterBootloader:
            if (r == Reply::Got && status == 0) {
                go(State::WaitBootloader);
                waitStart_ = now;
                const uint8_t q[] = { kBlStatus };
                request(q, sizeof(q), POLL_MS);
            } else if (r == Reply::Got) {
                blStatus_ = status;
                fail(status == 1 ? Error::NoBootloader : Error::Refused);
            } else if (r == Reply::Nack) {
                fail(Error::NoBootloader);
            } else {
                fail(Error::NoReply);
            }
            return;

        case State::WaitBootloader:
            if (r == Reply::Got) {
                blVersion_ = reply_.data[1];
                if (reply_.len >= 4 && reply_.data[3] != info_.boardId) { fail(Error::WrongBoard); return; }
                go(State::Begin);
                const uint8_t q[] = { kBlBegin, (uint8_t)(info_.size >> 16), (uint8_t)(info_.size >> 8), (uint8_t)info_.size };
                request(q, sizeof(q), FLASH_REPLY_MS);
            } else if (now - waitStart_ > BOOTLOADER_WAIT_MS) {
                fail(Error::NoReply);
            } else if (r == Reply::Timeout || now - reqAt_ >= POLL_MS) { // NACK: the firmware still runs
                const uint8_t q[] = { kBlStatus };
                request(q, sizeof(q), POLL_MS);
            }
            return;

        case State::Begin:
            if (r != Reply::Got) { fail(Error::NoReply); return; }
            if (status != 0) { blStatus_ = status; fail(Error::Refused); return; }
            block_ = 0;
            go(State::Block);
            if (!loadBlock()) { fail(Error::ReadFailed); return; }
            {
                const uint8_t q[] = { kBlBlock, 0 };
                request(q, sizeof(q), REPLY_MS);
            }
            return;

        case State::Block:
        case State::BlockEnd: {
            const bool ok = r == Reply::Got && status == 0;
            if (ok && state_ == State::Block) {
                state_ = State::Data;
                sent_ = 0;
                sendData();
                return;
            }
            if (ok) { // block written
                if (++block_ == blockCount()) {
                    go(State::Finish);
                    const uint8_t q[] = { kBlFinish };
                    request(q, sizeof(q), FINISH_REPLY_MS);
                    return;
                }
                go(State::Block);
                if (!loadBlock()) { fail(Error::ReadFailed); return; }
            } else {
                if (r == Reply::Got) blStatus_ = status;
                if (++tries_ >= TRIES) { fail(r == Reply::Got ? Error::BlockFailed : Error::NoReply); return; }
                state_ = State::Block; // send the block again
            }
            const uint8_t q[] = { kBlBlock, (uint8_t)block_ };
            request(q, sizeof(q), REPLY_MS);
            return;
        }

        case State::Finish:
            if (r != Reply::Got) { fail(Error::NoReply); return; }
            if (status != 0) { blStatus_ = status; fail(Error::Refused); return; }
            go(State::StartFirmware);
            {
                const uint8_t q[] = { kBlStartApp };
                request(q, sizeof(q), REPLY_MS);
            }
            return;

        case State::StartFirmware:
            if (r == Reply::Got && status != 0) { blStatus_ = status; fail(Error::Refused); return; }
            go(State::WaitFirmware); // also without the reply: the board may be restarting already
            waitStart_ = now;
            {
                const uint8_t q[] = { kGetInfo };
                request(q, sizeof(q), POLL_MS);
            }
            return;

        case State::WaitFirmware:
            if (r == Reply::Got && reply_.len >= 5) {
                const bool same = reply_.data[2] == info_.major && reply_.data[3] == info_.minor && reply_.data[4] == info_.patch;
                if (same) state_ = State::Done;
                else fail(Error::WrongVersion);
            } else if (now - waitStart_ > FIRMWARE_WAIT_MS) {
                fail(Error::NoReply);
            } else if (r == Reply::Timeout || now - reqAt_ >= POLL_MS) { // NACK: the bootloader still runs
                const uint8_t q[] = { kGetInfo };
                request(q, sizeof(q), POLL_MS);
            }
            return;

        default:
            return;
    }
}

uint8_t Updater::progressPercent() const {
    if (state_ == State::Done) return 100;
    if (!info_.size) return 0;
    const uint32_t bytes = block_ * kBlockSize + (state_ == State::Data || state_ == State::BlockEnd ? sent_ : 0);
    const uint32_t p = (uint32_t)((uint64_t)bytes * 99 / info_.size);
    return (uint8_t)(p > 99 ? 99 : p);
}

const char *Updater::stateName(State s) {
    switch (s) {
        case State::Idle: return "idle";
        case State::Probe: return "probing";
        case State::BoardInfo: return "reading the board";
        case State::EnterBootloader: return "entering the bootloader";
        case State::WaitBootloader: return "waiting for the bootloader";
        case State::Begin: return "starting";
        case State::Block: case State::Data: case State::BlockEnd: return "sending";
        case State::Finish: return "checking the image";
        case State::StartFirmware: return "starting the firmware";
        case State::WaitFirmware: return "waiting for the firmware";
        case State::Done: return "done";
        case State::Failed: return "failed";
    }
    return "?";
}

const char *Updater::errorName(Error e) {
    switch (e) {
        case Error::None: return "none";
        case Error::BadImage: return "not a BLDC-Driver update image";
        case Error::ReadFailed: return "could not read the image";
        case Error::NoReply: return "no reply from the board";
        case Error::NoBootloader: return "the board has no CAN bootloader (flash firmware 1.12+ once over USB)";
        case Error::WrongBoard: return "the image is for another board";
        case Error::Refused: return "refused by the board";
        case Error::BlockFailed: return "a block failed 3 times";
        case Error::WrongVersion: return "another firmware version runs after the update";
    }
    return "?";
}

} // namespace bldc
