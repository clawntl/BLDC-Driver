// Host test of BldcCanUpdater against a simulated board (firmware + CAN
// bootloader, as include/can_protocol.h describes them).
//   g++ -std=c++17 -I.. -I../../../include updater_test.cpp ../BldcCanUpdater.cpp -o updater_test
//   ./updater_test <update image .bin>
// The image is a real one from the build (.pio/build/<board>/<board>-<version>.bin).

#include "BldcCanUpdater.h"

#include "can_protocol.h"
#include "firmware_layout.h"

#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <random>
#include <vector>

using bldc::CanFrame;
using bldc::Updater;

using U = Updater;
static_assert(U::kCommandIdBase == COMMAND_ID_BASE && U::kTelemetryIdBase == TELEMETRY_ID_BASE
              && U::kDataIdBase == BL_DATA_ID_BASE && U::kBlockSize == BL_BLOCK_SIZE
              && U::kGetInfo == CMD_GET_INFO && U::kGetBoardInfo == CMD_GET_BOARD_INFO
              && U::kFwUpdate == CMD_FW_UPDATE && U::kNack == CMD_NACK
              && U::kBlStatus == BL_STATUS && U::kBlBegin == BL_BEGIN && U::kBlBlock == BL_BLOCK
              && U::kBlBlockEnd == BL_BLOCK_END && U::kBlFinish == BL_FINISH
              && U::kBlStartApp == BL_START_APP && U::kFwUpdateKey0 == FW_UPDATE_KEY0
              && U::kFwUpdateKey1 == FW_UPDATE_KEY1 && U::kCapCanUpdate == CAP_CAN_UPDATE
              && U::kAppHeaderMagic == APP_HEADER_MAGIC,
              "BldcCanUpdater's constants must match can_protocol.h / firmware_layout.h");

static uint32_t now = 0;

static uint32_t le32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

// ---- The simulated board ------------------------------------------------------------

struct Board {
    uint8_t node = 1, boardId = 2;
    bool hasBootloader = true;
    bool inBootloader = false;
    uint32_t restartAt = 0;           // the board answers nothing until then
    bool goingTo = false;             // where the restart lands: true = bootloader
    std::vector<uint8_t> flash = std::vector<uint8_t>(APP_MAX_SIZE, 0xFF);
    uint8_t fw[3] = { 1, 11, 0 };
    int corruptFrames = 0;            // flip a byte in the next n data frames
    uint32_t replyDelayMs = 2;
    std::deque<std::pair<uint32_t, CanFrame>> out; // (due time, frame)

    // bootloader state
    uint32_t imageSize = 0;
    uint64_t done = 0;
    int rxBlock = -1;
    std::vector<uint8_t> rx, block0;
    uint8_t state = BL_STATE_IDLE;
    int framesSeen = 0, badFdLengths = 0, crcErrors = 0;
    bool txFd = false;

    void reply(std::initializer_list<uint8_t> d) {
        CanFrame f;
        f.id = TELEMETRY_ID_BASE + node;
        f.len = (uint8_t)d.size();
        f.fd = txFd;
        std::copy(d.begin(), d.end(), f.data);
        out.push_back({ now + replyDelayMs, f });
    }

    bool appValid() const {
        if (le32(&flash[0x1C]) != APP_HEADER_MAGIC) return false;
        const uint32_t size = le32(&flash[0x20]);
        if (size < 0x100 || size > APP_MAX_SIZE || flash[0x28] != boardId) return false;
        std::vector<uint8_t> img(flash.begin(), flash.begin() + size);
        memset(&img[0x24], 0, 4);
        return bldc::crc32(img.data(), img.size()) == le32(&flash[0x24]);
    }

    void restart(bool toBootloader, uint32_t ms) {
        restartAt = now + ms;
        goingTo = toBootloader;
    }

    void tick() {
        if (restartAt && now >= restartAt) {
            restartAt = 0;
            inBootloader = goingTo || !appValid();
            if (!inBootloader) {
                fw[0] = flash[0x29]; fw[1] = flash[0x2A]; fw[2] = flash[0x2B];
            }
            state = BL_STATE_IDLE;
        }
    }

    void receive(const CanFrame &f) {
        if (restartAt) return;
        const bool fdOk = !f.fd || f.len <= 8 || f.len == 12 || f.len == 16 || f.len == 20 || f.len == 24
                       || f.len == 32 || f.len == 48 || f.len == 64;
        if (!fdOk) badFdLengths++;
        if (f.id == BL_DATA_ID_BASE + node + 0u && inBootloader) {
            framesSeen++;
            if (rxBlock < 0) return;
            std::vector<uint8_t> d(f.data, f.data + f.len);
            if (corruptFrames > 0) { corruptFrames--; d[0] ^= 0x55; }
            rx.insert(rx.end(), d.begin(), d.end());
            return;
        }
        if (f.id != COMMAND_ID_BASE + node + 0u || f.len < 1) return;
        txFd = f.fd;
        const uint8_t c = f.data[0];
        if (!inBootloader) app(c, f);
        else bootloader(c, f);
    }

    void app(uint8_t c, const CanFrame &f) {
        switch (c) {
            case CMD_GET_INFO: reply({ CMD_GET_INFO, CAN_PROTOCOL_VERSION, fw[0], fw[1], fw[2], 100, (uint8_t)(hasBootloader ? 1 : 0), 0 }); break;
            case CMD_GET_BOARD_INFO: {
                const uint8_t caps = 0x04 | (hasBootloader ? 0x08 : 0);
                reply({ CMD_GET_BOARD_INFO, 0, 0, 0, 0, caps, 2, boardId });
                break;
            }
            case CMD_FW_UPDATE:
                if (!hasBootloader) { reply({ CMD_FW_UPDATE, CONFIG_ERR_UNKNOWN }); break; }
                if (f.len < 3 || f.data[1] != FW_UPDATE_KEY0 || f.data[2] != FW_UPDATE_KEY1) { reply({ CMD_FW_UPDATE, CONFIG_ERR_BAD_VALUE }); break; }
                reply({ CMD_FW_UPDATE, CONFIG_OK });
                restart(true, 150);
                break;
            default: reply({ CMD_NACK, c, CONFIG_ERR_UNKNOWN });
        }
    }

    uint32_t blockBytes(uint32_t b) const { return std::min<uint32_t>(BL_BLOCK_SIZE, imageSize - b * BL_BLOCK_SIZE); }

    void bootloader(uint8_t c, const CanFrame &f) {
        switch (c) {
            case BL_STATUS: {
                const bool v = appValid();
                reply({ BL_STATUS, 1, state, boardId, (uint8_t)v, v ? flash[0x29] : (uint8_t)0, v ? flash[0x2A] : (uint8_t)0, v ? flash[0x2B] : (uint8_t)0 });
                break;
            }
            case BL_BEGIN: {
                const uint32_t size = f.data[1] << 16 | f.data[2] << 8 | f.data[3];
                if (size < 256 || size > APP_MAX_SIZE) { reply({ c, BL_ERR_SIZE }); break; }
                std::fill(flash.begin(), flash.begin() + BL_BLOCK_SIZE, 0xFF);
                imageSize = size; done = 0; rxBlock = -1; state = BL_STATE_RECEIVING;
                reply({ c, BL_OK });
                break;
            }
            case BL_BLOCK:
                if (state != BL_STATE_RECEIVING || f.data[1] >= (imageSize + BL_BLOCK_SIZE - 1) / BL_BLOCK_SIZE) { reply({ c, f.data[1], BL_ERR_STATE }); break; }
                rxBlock = f.data[1]; rx.clear();
                reply({ c, f.data[1], BL_OK });
                break;
            case BL_BLOCK_END: {
                const uint8_t b = f.data[1];
                if (state != BL_STATE_RECEIVING || b != rxBlock) { reply({ c, b, BL_ERR_STATE }); break; }
                rxBlock = -1;
                const uint32_t n = blockBytes(b);
                const uint32_t crc = (uint32_t)f.data[2] << 24 | f.data[3] << 16 | f.data[4] << 8 | f.data[5];
                if (rx.size() != n || (uint32_t)(f.data[6] << 8 | f.data[7]) != n) { reply({ c, b, BL_ERR_LENGTH }); break; }
                if (bldc::crc32(rx.data(), n) != crc) { crcErrors++; reply({ c, b, BL_ERR_CRC }); break; }
                if (b == 0) {
                    if (le32(&rx[0x1C]) != APP_HEADER_MAGIC || rx[0x28] != boardId || le32(&rx[0x20]) != imageSize) { reply({ c, b, BL_ERR_IMAGE }); break; }
                    block0 = rx;
                } else {
                    std::copy(rx.begin(), rx.end(), flash.begin() + b * BL_BLOCK_SIZE);
                }
                done |= 1ull << b;
                reply({ c, b, BL_OK });
                break;
            }
            case BL_FINISH: {
                const uint32_t blocks = (imageSize + BL_BLOCK_SIZE - 1) / BL_BLOCK_SIZE;
                if (state != BL_STATE_RECEIVING || done != (1ull << blocks) - 1) { reply({ c, BL_ERR_INCOMPLETE }); break; }
                std::copy(block0.begin(), block0.end(), flash.begin());
                if (!appValid()) { std::fill(flash.begin(), flash.begin() + BL_BLOCK_SIZE, 0xFF); reply({ c, BL_ERR_INCOMPLETE }); break; }
                state = BL_STATE_DONE;
                reply({ c, BL_OK });
                break;
            }
            case BL_START_APP:
                if (!appValid()) { reply({ c, BL_ERR_NO_APP }); break; }
                reply({ c, BL_OK });
                restart(false, 600); // + the firmware's boot time
                break;
            default: reply({ CMD_NACK, c, CONFIG_ERR_UNKNOWN });
        }
    }
};

// ---- Host side --------------------------------------------------------------------------

struct Port : bldc::CanPort {
    Board *board = nullptr;
    bool fd = false;
    int full = 0;   // refuse every nth send (a full queue)
    int sends = 0, frames = 0;
    bool send(const CanFrame &f) override {
        if (full && ++sends % full == 0) return false;
        frames++;
        board->receive(f);
        return true;
    }
    bool canFd() const override { return fd; }
    uint32_t millis() const override { return now; }
};

struct Image : bldc::ImageSource {
    std::vector<uint8_t> bytes;
    uint32_t size() const override { return (uint32_t)bytes.size(); }
    bool read(uint32_t o, uint8_t *dst, uint32_t n) override {
        if (o + n > bytes.size()) return false;
        memcpy(dst, bytes.data() + o, n);
        return true;
    }
};

static int failures = 0;

static void expect(bool ok, const char *what) {
    printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) failures++;
}

struct Run {
    Updater::State state;
    Updater::Error error;
    uint32_t ms;
};

static Run run(Board &b, Port &p, Image &img, std::function<void(Updater &)> during = nullptr) {
    Updater up(p);
    p.board = &b;
    const uint32_t t0 = now;
    if (!up.start(b.node, img)) return { up.state(), up.error(), 0 };
    while (up.busy() && now - t0 < 60000) {
        for (int i = 0; i < 4; i++) up.poll();
        now++;
        b.tick();
        while (!b.out.empty() && b.out.front().first <= now) {
            up.onFrame(b.out.front().second);
            b.out.pop_front();
        }
        if (during) during(up);
    }
    if (up.state() == Updater::State::Failed)
        printf("      (%s in '%s', status %u)\n", Updater::errorName(up.error()), Updater::stateName(up.failedIn()), up.blStatus());
    return { up.state(), up.error(), now - t0 };
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: updater_test <update image>\n"); return 2; }
    Image img;
    FILE *fh = fopen(argv[1], "rb");
    if (!fh) { perror(argv[1]); return 2; }
    int ch;
    while ((ch = fgetc(fh)) != EOF) img.bytes.push_back((uint8_t)ch);
    fclose(fh);
    const bldc::ImageInfo info = bldc::inspectImage(img);
    printf("image %s: %u bytes, board %u, firmware %u.%u.%u\n", argv[1], info.size, info.boardId, info.major, info.minor, info.patch);
    expect(info.valid, "image header");

    auto fresh = [&](Board &b) { b = Board(); b.boardId = info.boardId; };

    for (bool fd : { false, true }) {
        Board b; fresh(b);
        Port p; p.fd = fd;
        const Run r = run(b, p, img);
        char what[96];
        snprintf(what, sizeof what, "%s: update from the firmware (%u ms simulated, %d frames)", fd ? "CAN FD" : "classic", r.ms, p.frames);
        expect(r.state == Updater::State::Done && memcmp(b.flash.data(), img.bytes.data(), img.bytes.size()) == 0
               && !b.inBootloader && b.fw[1] == info.minor && b.badFdLengths == 0, what);
    }
    {
        Board b; fresh(b); b.inBootloader = true; std::fill(b.flash.begin(), b.flash.end(), 0xFF);
        Port p;
        expect(run(b, p, img).state == Updater::State::Done && !b.inBootloader, "board already in its bootloader (no firmware)");
    }
    {
        Board b; fresh(b); b.boardId = info.boardId + 1;
        Port p;
        const Run r = run(b, p, img);
        expect(r.state == Updater::State::Failed && r.error == Updater::Error::WrongBoard && !b.inBootloader, "image for another board: refused, board untouched");
    }
    {
        Board b; fresh(b); b.hasBootloader = false;
        Port p;
        const Run r = run(b, p, img);
        expect(r.state == Updater::State::Failed && r.error == Updater::Error::NoBootloader, "firmware without the CAN bootloader");
    }
    {
        Board b; fresh(b); b.corruptFrames = 0;
        Port p; p.fd = true;
        bool corrupted = false;
        const Run r = run(b, p, img, [&](Updater &u) {
            if (!corrupted && u.state() == Updater::State::Block && u.progressPercent() > 20) { b.corruptFrames = 1; corrupted = true; }
        });
        expect(r.state == Updater::State::Done && b.crcErrors == 1 && memcmp(b.flash.data(), img.bytes.data(), img.bytes.size()) == 0, "a corrupted data frame: the block is sent again");
    }
    {
        Board b; fresh(b);
        Port p; p.fd = true;
        bool broken = false;
        const Run r = run(b, p, img, [&](Updater &u) {
            if (!broken && u.state() == Updater::State::Block && u.progressPercent() > 20) { b.corruptFrames = 1000000; broken = true; }
        });
        expect(r.state == Updater::State::Failed && r.error == Updater::Error::BlockFailed && b.crcErrors == 3 && b.inBootloader,
               "a block that keeps failing: gives up after 3 tries, board waits in its bootloader");
    }
    {
        Board b; fresh(b);
        Port p; p.full = 7;
        expect(run(b, p, img).state == Updater::State::Done, "send queue full now and then");
    }
    {
        Board b; fresh(b);
        Port p;
        bool cancelled = false;
        Run r = run(b, p, img, [&](Updater &u) {
            if (!cancelled && u.progressPercent() > 40) { u.cancel(); cancelled = true; }
        });
        const bool stuck = b.inBootloader && !b.appValid();
        b.out.clear();
        r = run(b, p, img); // resume: the board is in its bootloader without firmware
        expect(stuck && r.state == Updater::State::Done && !b.inBootloader, "interrupted half-way: board waits in its bootloader, a new run finishes");
    }
    {
        Image bad;
        bad.bytes.assign(4096, 0);
        Board b; fresh(b);
        Port p;
        const Run r = run(b, p, bad);
        expect(r.state == Updater::State::Failed && r.error == Updater::Error::BadImage && p.frames == 0, "not an update image: nothing sent");
    }

    printf(failures ? "\n%d FAILED\n" : "\nall passed\n", failures);
    return failures ? 1 : 0;
}
