#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "boot_id.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gflib/link.hpp"
#include "gflib/mcl.hpp"
#include "gflib/posesource.hpp"
#include "hal_esp32.hpp"
#include "pod_config.hpp"
#include "status_led.hpp"
#include "tof_array.hpp"

namespace {

const char* kTag = "pod";

// Single task throughout. This runs in app_main itself

hal::EspClock g_clock;
//configure 2 pcnt encoders, 1 uart rvc imu and the uart rs485 link
hal::PcntEncoder g_vert(cfg::kVertEncAPin, cfg::kVertEncBPin, cfg::kVertReversed);
hal::PcntEncoder g_horiz(cfg::kHorizEncAPin, cfg::kHorizEncBPin, cfg::kHorizReversed);
hal::RvcImu g_imu(UART_NUM_1, cfg::kImuRxPin);
hal::Rs485Stream g_link(UART_NUM_2, cfg::kRs485TxPin, cfg::kRs485RxPin, cfg::kRs485DePin);

gflib::OdomPoseSource g_odom(g_vert, g_horiz, g_imu, g_clock, cfg::makeOdom());

// MCL cloud and correcting sensors.
gflib::Mcl g_mcl;
tof::TofArray g_tof;

// Last tick's MCL estimate: the frame is sent before this tick's MCL runs
gflib::Pose g_reportMclPose;
double g_reportConfidence = 0.0;

led::StatusLed g_led;

// State for rate-limited divergence recovery.
uint32_t g_lastReseedMs = 0;
uint32_t g_mclReseeds = 0;

// -1 when idle, otherwise the section telemetry emits on this tick.
int g_telemetrySection = -1;
bool g_haveReseeded = false;

// Separate MCL and I2C timing statistics.
int64_t g_mclMaxUs = 0;
int64_t g_mclSumUs = 0;
int64_t g_tofMaxUs = 0;
int64_t g_tofSumUs = 0;
uint32_t g_mclTicks = 0;

gflib::FrameWriter g_writer;
gflib::FrameParser g_parser;

uint16_t g_bootId = 0;

// Last status the Brain sent, and the local millis it landed at.
gflib::BrainStatus g_status{};
bool g_haveStatus = false;
uint32_t g_statusMs = 0;

// Set when a PoseSet lands, cleared by the answering report
bool g_poseResetPending = false;

// Pose frames the UART could not take whole. Should stay at zero
// If higher baud is wrong or brain is transmitting over the link
uint32_t g_droppedSends = 0;

// Sends that waited for a reply still arriving; gaveUp = never went quiet
uint32_t g_txDeferred = 0;
uint32_t g_txDeferGaveUp = 0;
int64_t g_txDeferMaxUs = 0;

// instrumentation

struct LoopStats {
    int64_t periodMinUs = INT64_MAX;
    int64_t periodMaxUs = 0;
    int64_t periodSumUs = 0;
    int64_t workMaxUs = 0;
    uint32_t ticks = 0;

    void addPeriod(int64_t us) {
        if (us < periodMinUs) periodMinUs = us;
        if (us > periodMaxUs) periodMaxUs = us;
        periodSumUs += us;
        ++ticks;
    }
    void addWork(int64_t us) { if (us > workMaxUs) workMaxUs = us; }
    void reset() { *this = LoopStats{}; }
};

LoopStats g_loop;

// Round trip, pod clock only, the moment the pose frame is handed to the UART
// to the moment the reply it provoked finishes decoding.
struct RttStats {
    int64_t minUs = INT64_MAX;
    int64_t maxUs = 0;
    int64_t sumUs = 0;
    uint32_t samples = 0;

    void add(int64_t us) {
        if (us < minUs) minUs = us;
        if (us > maxUs) maxUs = us;
        sumUs += us;
        ++samples;
    }
    void reset() { *this = RttStats{}; }
};

RttStats g_rtt;

// Actual on-wire sizes, not sizeof() of the structs
size_t g_lastPoseFrameBytes = 0;
size_t g_lastStatusFrameBytes = 0;

// Dispatches everything the parser can resolve out of what has been pushed.
// Returns true if a BrainStatus was among it, which is what closes the
// round-trip measurement.
bool drainParser(uint32_t nowMs) {
    bool sawStatus = false;

    gflib::DecodeResult r;
    while (g_parser.poll(r)) {
        if (r.err != gflib::LinkError::None) continue;

        switch (r.type) {
            case gflib::MsgType::BrainStatus: {
                gflib::BrainStatus s;
                if (gflib::decodeBrainStatus(r, s)) {
                    g_lastStatusFrameBytes =
                        gflib::kLinkHeaderBytes + r.payloadLen + gflib::kLinkCrcBytes;
                    g_status = s;
                    g_haveStatus = true;
                    g_statusMs = nowMs;
                    sawStatus = true;
                }
                break;
            }
            case gflib::MsgType::PoseSet: {
                gflib::PoseSet ps;
                if (gflib::decodePoseSet(r, ps)) {
                    gflib::Pose p;
                    p.x = ps.xInches;
                    p.y = ps.yInches;
                    p.thetaDeg = ps.thetaDegrees;

                    g_odom.setPose(p);

                    // Keep the cloud aligned with the odometry reset.
                    g_mcl.reseed(p, cfg::kMclSeedPosSigmaIn, cfg::kMclSeedHeadingSigmaDeg);

                    g_poseResetPending = true;

                    ESP_LOGI(kTag, "PoseSet -> %.2f %.2f %.2f", ps.xInches, ps.yInches,
                             ps.thetaDegrees);
                }
                break;
            }
            default:
                break;
        }
    }
    return sawStatus;
}

uint16_t buildFlags(uint32_t nowMs, double confidence) {
    uint16_t f = 0;

    if (g_imu.ok(nowMs)) f |= gflib::PoseFlags::kImuOk;

    // OdomPoseSource drops implausible readings silently and exposes no count
    const gflib::OdomSourceConfig& oc = g_odom.config();
    const double maxVert = oc.maxTravelInchesPerTick / oc.odom.vertInchesPerCount;
    const double maxHoriz = oc.maxTravelInchesPerTick / oc.odom.horizInchesPerCount;

    if (std::fabs(g_vert.deltaCounts()) <= maxVert) f |= gflib::PoseFlags::kVertPodOk;
    if (std::fabs(g_horiz.deltaCounts()) <= maxHoriz) f |= gflib::PoseFlags::kHorizPodOk;

    if (!g_haveStatus || gflib::linkIsStale(nowMs, g_statusMs, cfg::kBrainStatusTimeoutMs)) {
        f |= gflib::PoseFlags::kLinkDegraded;
    }

    // Deliberately not cleared here. The Brain refuses to drive until it
    // sees this echo
    if (g_poseResetPending) f |= gflib::PoseFlags::kPoseReset;

    // Reuse the filter's gating-confidence threshold.
    if (!g_mcl.diverged() && confidence >= g_mcl.config().gateMinConfidence) {
        f |= gflib::PoseFlags::kMclConverged;
    }

    return f;
}

// Returns the moment the frame was handed to the UART, or 0 if none was.
int64_t report(uint32_t nowMs, uint16_t flags, const gflib::Pose& mcl, double confidence) {
    const gflib::Pose p = g_odom.getPose();
    const gflib::Velocity v = g_odom.getVelocity();

    gflib::PoseReport rep;

    // The sender's clock, captured before the sensors were read
    rep.timestampMs = nowMs;

    rep.xInches = static_cast<float>(mcl.x);
    rep.yInches = static_cast<float>(mcl.y);
    rep.thetaDegrees = static_cast<float>(mcl.thetaDeg);
    rep.confidence = static_cast<float>(confidence);
    rep.flags = flags;

    rep.odomXInches = static_cast<float>(p.x);
    rep.odomYInches = static_cast<float>(p.y);
    rep.odomThetaDegrees = static_cast<float>(p.thetaDeg);

    rep.bootId = g_bootId;
    // MCL resampling makes pose-derived velocity unstable.
    rep.vxInchesPerSec = static_cast<float>(v.vx);
    rep.vyInchesPerSec = static_cast<float>(v.vy);
    rep.omegaDegPerSec = static_cast<float>(v.omegaDegPerSec);

    rep.tiltDegrees = static_cast<float>(g_imu.getTiltDeg());
    rep.tiltRateDegPerSec = static_cast<float>(g_imu.getTiltRateDegPerSec());

    uint8_t frame[gflib::kLinkMaxFrame];
    const size_t n = g_writer.poseReport(rep, frame, sizeof(frame));
    if (n == 0) return 0;

    const int64_t txStartUs = esp_timer_get_time();

    if (g_link.write(frame, n) != n) {
        // Nothing went out, so the reset echo has not been delivered
        ++g_droppedSends;
        return 0;
    }

    g_lastPoseFrameBytes = n;
    g_poseResetPending = false;
    return txStartUs;
}

// Empties whatever arrived between windows.
void drainPending(uint32_t nowMs) {
    uint8_t chunk[128];
    for (;;) {
        const size_t n = g_link.read(chunk, sizeof(chunk));
        if (n == 0) break;

        size_t pushed = 0;
        int stalls = 0;
        while (pushed < n) {
            const size_t took = g_parser.push(chunk + pushed, n - pushed);
            if (took == 0) {
                if (++stalls > 8) break;
                drainParser(nowMs);
                continue;
            }
            stalls = 0;
            pushed += took;
            drainParser(nowMs);
        }
    }
}

// Reads the reply until deadlineUs (a past deadline just drains the buffer); true once timed
bool listen(uint32_t nowMs, int64_t txStartUs, int64_t deadlineUs) {
    // A dropped send provokes no reply, so the window still runs
    const bool timing = txStartUs != 0;
    uint8_t chunk[128];

    for (;;) {
        const int64_t remainingUs = deadlineUs - esp_timer_get_time();
        const size_t n = remainingUs > 0
                             ? g_link.readBlocking(chunk, sizeof(chunk), remainingUs)
                             : g_link.read(chunk, sizeof(chunk));
        if (n == 0) return false;   // window closed with nothing on the wire

        int64_t rttUs = 0;
        size_t pushed = 0;
        int stalls = 0;

        // Every byte read has to reach the parser before this returns.
        while (pushed < n) {
            const size_t took = g_parser.push(chunk + pushed, n - pushed);
            if (took == 0) {
                // Buffer full because a frame is waiting to be polled out.
                if (++stalls > 8) break;
                drainParser(nowMs);
                continue;
            }
            stalls = 0;
            pushed += took;

            if (drainParser(nowMs) && timing && rttUs == 0) {
                rttUs = esp_timer_get_time() - txStartUs;
            }
        }

        if (rttUs != 0) {
            g_rtt.add(rttUs);
            return true;
        }
    }
}

// Bench bring-up: print only the short encoder, IMU, pose and ToF lines. The
// link, MCL and per-sensor diagnostic sections are noise until those parts
// are wired, and they push the lines you are watching off the screen.
constexpr bool kTelemetryCompact = false;

// Frame count at the previous IMU line, for a frames/s figure. RVC streams
// at 100Hz unprompted, so anything far from 100/s is wiring, not motion.
// Frames decoded at the previous rtt line, for a replies-per-window figure.
uint32_t g_rxSnapFrames = 0;

int64_t g_imuSnapUs = 0;
uint32_t g_imuSnapFrames = 0;

const char* const kRejectName[] = {"ok", "absent", "noret", "range",
                                   "disp", "obliq", "motion", "sat"};
const char* const kTofName[cfg::kTofCount] = {"front", "right", "rear", "left"};
static_assert(cfg::kTofCount == 4, "telemetry cases 3-6 print one ToF line each");

// Plain printf, not ESP_LOG: its "I (12345) pod: " prefix costs 15 columns a line.
// Lines stay under ~56 columns: a 6-wide label, then values, continuation lines indented.
constexpr const char* kIndent = "      ";


// Appends " name n" for each non-zero count, so a healthy sensor prints nothing.
void appendNonZero(char* buf, size_t cap, const char* name, uint32_t n) {
    if (n == 0) return;
    const size_t len = std::strlen(buf);
    if (len < cap) std::snprintf(buf + len, cap - len, " %s %" PRIu32, name, n);
}

// ONE SECTION PER TICK. The console blocks and the whole dump is ~1.7kB, which
// overruns vTaskDelayUntil; the catch-up ticks then hand OdomPoseSource an
// elapsedMs of 0 or 1 and turn encoder quantisation into a bogus velocity.
bool telemetrySection(int phase) {
    switch (phase) {
    case 0: {
        printf("\n-- %.1f s ------------------------------------\n",
               esp_timer_get_time() / 1e6);
        // Inches are only as right as kTrackingWheelDiaIn.
        const gflib::OdomConfig& oc = g_odom.config().odom;
        const double v = g_vert.getCounts();
        const double h = g_horiz.getCounts();
        printf("enc   v %+6.0f %+6.2fin  h %+6.0f %+6.2fin\n", v, v * oc.vertInchesPerCount,
               h, h * oc.horizInchesPerCount);
        break;
    }
    case 1: {
        const int64_t us = esp_timer_get_time();
        const uint32_t frames = g_imu.frameCount();
        const double fps =
            g_imuSnapUs ? (frames - g_imuSnapFrames) * 1e6 / (us - g_imuSnapUs) : 0.0;
        g_imuSnapUs = us;
        g_imuSnapFrames = frames;

        // Wrapped for reading; odometry uses the unwrapped value.
        double hdg = std::fmod(g_imu.getHeadingDeg(), 360.0);
        if (hdg < 0.0) hdg += 360.0;

        if (g_imu.ok(g_clock.millisNow())) {
            printf("imu   %6.2f deg  %3.0f/s\n", hdg, fps);
            printf("tilt  %+6.2f deg  %+7.1f deg/s\n", g_imu.getTiltDeg(),
                   g_imu.getTiltRateDegPerSec());
        } else {
            printf("imu   !! NO FRAMES (P0/ground/RX)\n");
        }
        if (g_imu.checksumErrors() > 0) {
            printf("%s!! bad checksums %" PRIu32 "\n", kIndent, g_imu.checksumErrors());
        }
        break;
    }
    case 2: {
        const gflib::Pose p = g_odom.getPose();
        printf("pose  x %+7.2f  y %+7.2f  th %+7.2f\n", p.x, p.y, p.thetaDeg);

        if (!kTelemetryCompact && g_loop.ticks > 0) {
            const double meanPeriodUs = static_cast<double>(g_loop.periodSumUs) / g_loop.ticks;
            printf("loop  %.2f/%.2f/%.2f ms  work %.2f\n", g_loop.periodMinUs / 1000.0,
                   meanPeriodUs / 1000.0, g_loop.periodMaxUs / 1000.0,
                   g_loop.workMaxUs / 1000.0);
        }
        // Reset per section, so each window covers only what it reported.
        g_loop.reset();
        break;
    }
    case 3:
    case 4:
    case 5:
    case 6: {
        // Raw zone ranges, then the median and what the gates made of it.
        // A zone reading 0 had no target.
        const int i = phase - 3;
        const tof::SensorStatus& t = g_tof.status(i);
        const char* label = i == 0 ? "tof   " : kIndent;
        if (!t.present) {
            printf("%s%-5s !! ABSENT\n", label, kTofName[i]);
        } else if (t.results == 0) {
            printf("%s%-5s no result yet\n", label, kTofName[i]);
        } else if (t.stale) {
            printf("%s%-5s !! STALLED (restarts %" PRIu32 ")\n", label, kTofName[i], t.restarts);
        } else {
            printf("%s%-5s %4u %4u %4u %4u  %6.2fin %s\n", label, kTofName[i],
                   t.lastZoneMm[0], t.lastZoneMm[1], t.lastZoneMm[2], t.lastZoneMm[3],
                   static_cast<double>(t.lastMedianInches),
                   kRejectName[static_cast<int>(t.lastReject)]);
        }
        return i == cfg::kTofCount - 1 && kTelemetryCompact;
    }
    case 7: {
        // Replies decoded this window; rx above timed means they arrived after the listen closed
        const uint32_t framesNow = g_parser.stats().framesDecoded;
        const uint32_t rx = framesNow - g_rxSnapFrames;
        g_rxSnapFrames = framesNow;

        if (g_rtt.samples > 0) {
            // Air time is exact at this baud and must come off before the
            // remainder is halved
            const double poseAirMs = cfg::airTimeMs(g_lastPoseFrameBytes);
            const double statusAirMs = cfg::airTimeMs(g_lastStatusFrameBytes);

            const double meanRttMs = (static_cast<double>(g_rtt.sumUs) / g_rtt.samples) / 1000.0;
            const double unknownMs = meanRttMs - poseAirMs - statusAirMs;
            const double oneWayMs = poseAirMs + unknownMs / 2.0;

            printf("rtt   %.2f/%.2f/%.2f ms  rx %" PRIu32 "  timed %" PRIu32 "\n",
                   g_rtt.minUs / 1000.0, meanRttMs, g_rtt.maxUs / 1000.0, rx, g_rtt.samples);
            printf("%sair %.2f + %.2f  transit %.2f ms\n", kIndent, poseAirMs, statusAirMs,
                   oneWayMs);
        } else {
            printf("rtt   !! none timed  rx %" PRIu32 "\n", rx);
        }
        g_rtt.reset();
        break;
    }
    case 8: {
        const gflib::LinkStats& s = g_parser.stats();
        printf("link  frames %" PRIu32 "  crc %" PRIu32 "  resync %" PRIu32 "  drop %" PRIu32 "\n",
               s.framesDecoded, s.crcErrors, s.resyncBytes, s.droppedFrames);

        // The rare ones, only when they happen
        char rare[96] = "";
        appendNonZero(rare, sizeof(rare), "ooo", s.outOfOrderFrames);
        appendNonZero(rare, sizeof(rare), "ver", s.versionMismatches);
        appendNonZero(rare, sizeof(rare), "len", s.lengthErrors);
        appendNonZero(rare, sizeof(rare), "unk", s.unknownTypes);
        appendNonZero(rare, sizeof(rare), "sends-dropped", g_droppedSends);
        if (rare[0] != '\0') printf("%s!!%s\n", kIndent, rare);

        // Running totals, to line up with the link counters above
        if (g_txDeferred > 0) {
            printf("%sbusy at send %" PRIu32 " (gave up %" PRIu32 ", max %.2f ms)\n", kIndent,
                   g_txDeferred, g_txDeferGaveUp, g_txDeferMaxUs / 1000.0);
        }
        break;
    }
    case 9: {
        // spread is how much the particles agree, NOT how right they are.
        const gflib::Pose m = g_mcl.estimate();
        printf("mcl   x %+7.2f  y %+7.2f  th %+7.2f%s\n", m.x, m.y, m.thetaDeg,
               g_mcl.diverged() ? "  !! DIVERGED" : "");
        printf("%sconf %.2f  spread %.2f  hdg-sd %.2f\n", kIndent, g_mcl.confidenceAt(m),
               g_mcl.positionStdDevInches(), g_mcl.headingStdDevDeg());
        printf("%sess %.0f/%d  gated %" PRIu32 "  div %" PRIu32 "  reseed %" PRIu32 "\n",
               kIndent, g_mcl.effectiveSampleSize(), g_mcl.particleCount(),
               g_mcl.gatedReadings(), g_mcl.divergences(), g_mclReseeds);
        break;
    }
    case 10: {
        if (g_mclTicks > 0) {
            // mean/max over the window
            printf("cost  mcl %.2f/%.2f  tof %.2f/%.2f ms\n",
                   (static_cast<double>(g_mclSumUs) / g_mclTicks) / 1000.0, g_mclMaxUs / 1000.0,
                   (static_cast<double>(g_tofSumUs) / g_mclTicks) / 1000.0, g_tofMaxUs / 1000.0);
        }
        g_mclMaxUs = 0;
        g_mclSumUs = 0;
        g_tofMaxUs = 0;
        g_tofSumUs = 0;
        g_mclTicks = 0;
        break;
    }
    default: {
        // Per-sensor ToF diagnostics expose mount errors.
        const int i = phase - 11;
        if (i < 0 || i >= cfg::kTofCount) return true;

        const tof::SensorStatus& t = g_tof.status(i);
        if (!t.present) {
            printf("tof%d  !! ABSENT (never enumerated)\n", i);
        } else {
            printf("tof%d  @%02X cal %02X  1st %" PRIu32 "ms  lag %+.2fin\n", i, t.address,
                   t.calibrationStatus, t.firstResultMs, static_cast<double>(t.lastLagInches));
            printf("%sconf %3u %3u %3u %3u\n", kIndent, t.lastZoneConf[0], t.lastZoneConf[1],
                   t.lastZoneConf[2], t.lastZoneConf[3]);

            // Totals since boot; rejects only when non-zero.
            char line[128] = "";
            std::snprintf(line, sizeof(line), "n %" PRIu32 " ok %" PRIu32, t.results, t.accepted);
            for (int r = static_cast<int>(tof::Reject::NoReturn);
                 r <= static_cast<int>(tof::Reject::Saturated); ++r) {
                appendNonZero(line, sizeof(line), kRejectName[r], t.rejects[r]);
            }
            appendNonZero(line, sizeof(line), "nogate", t.incidenceUncomputable);
            appendNonZero(line, sizeof(line), "bus", t.busErrors);
            appendNonZero(line, sizeof(line), "stalls", t.stalls);
            appendNonZero(line, sizeof(line), "restarts", t.restarts);
            printf("%s%s\n", kIndent, line);
        }
        return i == cfg::kTofCount - 1;
    }
    }
    return false;
}

}  // namespace

extern "C" void app_main(void) {
    // Hold every sensor low before creating the shared I2C bus.
    ESP_ERROR_CHECK(g_tof.holdAllInReset());

    // White through init, so a boot loop shows as constant white.
    ESP_ERROR_CHECK_WITHOUT_ABORT(g_led.begin(cfg::kStatusLedPin));

    g_bootId = bootid::next();
    ESP_LOGI(kTag, "gaelforce pod, bootId %u, link %" PRIu32 " baud", g_bootId,
             gflib::kLinkBaud);

    const gflib::OdomSourceConfig startupCfg = cfg::makeOdom();
    if (!(startupCfg.odom.vertInchesPerCount > 0.0f) ||
        !(startupCfg.odom.horizInchesPerCount > 0.0f)) {
        ESP_LOGE(kTag, "inchesPerCount is not positive -- check kTrackingWheelDiaIn");
        abort();
    }

    ESP_ERROR_CHECK(g_vert.begin());
    ESP_ERROR_CHECK(g_horiz.begin());
    ESP_ERROR_CHECK(g_imu.begin());
    ESP_ERROR_CHECK(g_link.begin());

    // Let a few RVC frames land before the baseline is taken
    vTaskDelay(pdMS_TO_TICKS(200));
    g_vert.sample();
    g_horiz.sample();
    g_imu.sample();

    // Seeds the sensor baselines from the robot as it stands.
    g_odom.begin(0);

    // Missing sensors degrade operation but are not fatal.
    ESP_ERROR_CHECK_WITHOUT_ABORT(g_tof.begin());

    // Seed from odometry; bootId makes the RNG seed reproducible.
    const gflib::MclConfig mclCfg = cfg::makeMcl();
    g_mcl.init(mclCfg, g_odom.getPose(), cfg::kMclSeedPosSigmaIn,
               cfg::kMclSeedHeadingSigmaDeg, g_bootId);
    g_reportMclPose = g_mcl.estimate();
    g_reportConfidence = g_mcl.confidenceAt(g_reportMclPose);

    // Warn every boot until the interior field size is confirmed.
    ESP_LOGW(kTag,
             "field interior %.1f x %.1f in (PLACEHOLDER -- confirm against the "
             "game manual and a tape measure)",
             2.0 * mclCfg.fieldHalfWidthInches, 2.0 * mclCfg.fieldHalfHeightInches);

    ESP_LOGI(kTag, "ready, %d/%d tof sensors", g_tof.presentCount(), cfg::kTofCount);

    TickType_t last = xTaskGetTickCount();
    int64_t prevTickUs = esp_timer_get_time();

    for (;;) {
        const int64_t tickUs = esp_timer_get_time();
        g_loop.addPeriod(tickUs - prevTickUs);
        prevTickUs = tickUs;

        // Captured once, before any sensor is touched, used to
        // compute the pose and to stamp the report.
        const uint32_t nowMs = g_clock.millisNow();

        g_vert.sample();
        g_horiz.sample();
        g_imu.sample();

        // Between the latch and the integration: see drainPending.
        drainPending(nowMs);

        g_odom.update();

        // Stale link: voltage unknown, brainInhibits stays false so a dropout can't stop corrections
        tof::GateContext gate;
        const bool statusFresh =
            g_haveStatus && !gflib::linkIsStale(nowMs, g_statusMs, cfg::kBrainStatusTimeoutMs);
        if (statusFresh) {
            const double l = std::fabs(g_status.leftVolts);
            const double r = std::fabs(g_status.rightVolts);
            gate.driveVolts = static_cast<float>(l > r ? l : r);
            gate.brainInhibits =
                (g_status.flags & (gflib::BrainFlags::kDisabled | gflib::BrainFlags::kEstop)) != 0;
        }

        // Send before the variable MCL/ToF work to keep a fixed phase, unless a reply is still arriving
        const int64_t busyUs = g_link.waitQuiet(cfg::kTxQuietUs, cfg::kTxMaxDeferUs);
        if (busyUs > 0) {
            ++g_txDeferred;
            if (busyUs >= cfg::kTxMaxDeferUs) ++g_txDeferGaveUp;
            if (busyUs > g_txDeferMaxUs) g_txDeferMaxUs = busyUs;
        }

        const uint16_t flags = buildFlags(nowMs, g_reportConfidence);
        const int64_t txStartUs = report(nowMs, flags, g_reportMclPose, g_reportConfidence);

        // Predict from the deltas odometry actually accepted.
        const int64_t mclStartUs = esp_timer_get_time();

        const gflib::OdomPoseSource::IntegratedDeltas d = g_odom.lastDeltas();
        g_mcl.predict(d.vertCounts, d.horizCounts, d.thetaDeg, g_odom.config().odom);

        // Traverse the cloud once for gating and for the next tick's report.
        const gflib::Pose mclPose = g_mcl.estimate();
        const double confidence = g_mcl.confidenceAt(mclPose);
        g_reportMclPose = mclPose;
        g_reportConfidence = confidence;

        gate.estimate = mclPose;
        gate.confidence = static_cast<gflib::real>(confidence);
        const gflib::Velocity vel = g_odom.getVelocity();
        gate.omegaDegPerSec = vel.omegaDegPerSec;
        gate.vxInPerSec = vel.vx;
        gate.vyInPerSec = vel.vy;

        const int64_t mclPredictUs = esp_timer_get_time() - mclStartUs;

        // Poll one sensor per tick and time I2C separately.
        const int64_t tofStartUs = esp_timer_get_time();
        const gflib::SensorReading* fresh = g_tof.poll(gate);
        const int64_t tofUs = esp_timer_get_time() - tofStartUs;

        // Take the reply before the MCL update, keeping its ~2.5 ms out of the RTT
        bool replied = listen(nowMs, txStartUs, 0);

        const int64_t mclResumeUs = esp_timer_get_time();
        if (fresh != nullptr) {
            g_mcl.update(cfg::kTofMounts, cfg::kTofCount, fresh, 1, mclPose,
                         static_cast<gflib::real>(confidence));
        }

        // Recover latched divergence from odometry, with rate limiting.
        if (g_mcl.diverged() &&
            (!g_haveReseeded ||
             gflib::linkElapsedMs(nowMs, g_lastReseedMs) >= cfg::kMclReseedMinIntervalMs)) {
            g_mcl.reseed(g_odom.getPose(), cfg::kMclSeedPosSigmaIn,
                         cfg::kMclSeedHeadingSigmaDeg);
            g_lastReseedMs = nowMs;
            g_haveReseeded = true;
            ++g_mclReseeds;
        }

        const int64_t mclUs = mclPredictUs + (esp_timer_get_time() - mclResumeUs);
        if (mclUs > g_mclMaxUs) g_mclMaxUs = mclUs;
        if (tofUs > g_tofMaxUs) g_tofMaxUs = tofUs;
        g_mclSumUs += mclUs;
        g_tofSumUs += tofUs;
        ++g_mclTicks;

        led::Inputs li;
        constexpr uint16_t kSensorsOk = gflib::PoseFlags::kImuOk |
                                        gflib::PoseFlags::kVertPodOk |
                                        gflib::PoseFlags::kHorizPodOk;
        li.sensorFault = (flags & kSensorsOk) != kSensorsOk;
        for (int i = 0; i < cfg::kTofCount; ++i) {
            const tof::SensorStatus& ts = g_tof.status(i);
            if (cfg::kTofExpected[i] && (!ts.present || ts.stale)) li.tofFault = true;
        }
        li.linkDown = (flags & gflib::PoseFlags::kLinkDegraded) != 0;
        li.brainDisabled = gate.brainInhibits;
        li.poseResetPending = (flags & gflib::PoseFlags::kPoseReset) != 0;
        li.mclNotConverged = (flags & gflib::PoseFlags::kMclConverged) == 0;
        g_led.update(nowMs, li);

        if (!replied) {
            const int64_t deadlineUs =
                tickUs + static_cast<int64_t>(cfg::kLoopPeriodMs) * 1000 - cfg::kRxDeadlineMarginUs;
            replied = listen(nowMs, txStartUs, deadlineUs);
        }

        g_loop.addWork(esp_timer_get_time() - tickUs);

        // Printed last, inside the slack that is left.
        // Start a cycle roughly once a second, then one section per tick.
        if (g_telemetrySection < 0) {
            if (g_loop.ticks >= 100) g_telemetrySection = 0;
        } else if (telemetrySection(g_telemetrySection)) {
            g_telemetrySection = -1;
        } else {
            ++g_telemetrySection;
        }

        vTaskDelayUntil(&last, pdMS_TO_TICKS(cfg::kLoopPeriodMs));
    }
}
