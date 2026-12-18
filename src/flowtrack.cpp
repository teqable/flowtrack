/*
 * flowtrack: per-second motion and load records for material flow analysis
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * See flowtrack.h for the data format.
 */

#include "flowtrack.h"
#include "tracker.h"
#include "location_service.h"
#include "bmi160.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace flowtrack {

namespace {

Logger ftLog("app.flowtrack");

// Optical sensor codes, index into CODE_CHARS
constexpr int CODE_OFF = 0;     // OUT1 inactive (OUT2 active)
constexpr int CODE_ON = 1;      // OUT1 active (OUT2 inactive)
constexpr int CODE_NONE = 2;    // both inactive: cable break or no supply
constexpr int CODE_BOTH = 3;    // both active: fault
constexpr char CODE_CHARS[] = "01XE";

int16_t toInt16(float v) {
    if (!(v == v)) {            // NaN
        return 0;
    }
    if (v > 32767.0f) {
        return 32767;
    }
    if (v < -32768.0f) {
        return -32768;
    }
    return (int16_t)lroundf(v);
}

uint16_t toUint16(float v) {
    if (!(v > 0.0f)) {          // also NaN
        return 0;
    }
    if (v > 65535.0f) {
        return 65535;
    }
    return (uint16_t)lroundf(v);
}

// Beacon formats we accept; everything else (phones, headsets, ...) is ignored
bool isBeacon(const BleAdvertisingData& ad) {
    uint8_t buf[31];
    // Eddystone: service data for the 16-bit UUID 0xFEAA (little endian)
    size_t n = ad.get(BleAdvertisingDataType::SERVICE_DATA, buf, sizeof(buf));
    if (n >= 2 && buf[0] == 0xAA && buf[1] == 0xFE) {
        return true;
    }
    n = ad.get(BleAdvertisingDataType::MANUFACTURER_SPECIFIC_DATA, buf, sizeof(buf));
    // iBeacon: Apple company ID 0x004C, type 0x02, length 0x15
    if (n >= 4 && buf[0] == 0x4C && buf[1] == 0x00 && buf[2] == 0x02 && buf[3] == 0x15) {
        return true;
    }
    // Teltonika EYE sensor data: company ID 0x089A
    if (n >= 2 && buf[0] == 0x9A && buf[1] == 0x08) {
        return true;
    }
    return false;
}

int16_t absMax3(int16_t a, int16_t b, int16_t c) {
    int m = std::abs((int)a);
    m = std::max(m, std::abs((int)b));
    m = std::max(m, std::abs((int)c));
    return (int16_t)std::min(m, 32767);
}

} // anonymous namespace

Flowtrack* Flowtrack::instance_ = nullptr;

Flowtrack& Flowtrack::instance() {
    if (!instance_) {
        instance_ = new Flowtrack();
    }
    return *instance_;
}

int Flowtrack::init() {
    if (started_) {
        return SYSTEM_ERROR_NONE;
    }

    // M8 pins 3..5 are routed through an analog switch that needs IO/CAN power
    // (also CAN_5V on pin 6). Tracker Edge switches it on by default; make sure.
    Tracker::instance().enableIoCanPower(true);

    pinMode(PIN_OUT1, INPUT);
#if FLOWTRACK_USE_OUT2
    pinMode(PIN_OUT2, INPUT);
#endif

    int ret = particle::Bmi160::getInstance().startContinuous(GYRO_RANGE_DPS, GYRO_RATE_HZ);
    if (ret != SYSTEM_ERROR_NONE) {
        // Keep going: records then show sm (samples) = 0 and the IMU check retries
        ftLog.error("IMU continuous mode failed: %d", ret);
    }

    if (os_queue_create(&queue_, sizeof(SecRecord), 64, nullptr)) {
        queue_ = nullptr;
        ftLog.error("os_queue_create() failed");
        return SYSTEM_ERROR_NO_MEMORY;
    }

    Particle.function(FUNCTION_NAME, &Flowtrack::fnMode, this);

    if (os_thread_create(&thread_, "FLOWTRK", OS_THREAD_PRIORITY_DEFAULT,
                         Flowtrack::threadEntry, this, OS_THREAD_STACK_SIZE_DEFAULT)) {
        thread_ = nullptr;
        ftLog.error("os_thread_create() failed");
        return SYSTEM_ERROR_INTERNAL;
    }

#if FLOWTRACK_USE_BLE
    // In SEMI_AUTOMATIC mode BLE has to be switched on explicitly
    BLE.on();
    BleScanParams scanParams = {};
    scanParams.version = BLE_API_VERSION;
    scanParams.size = sizeof(BleScanParams);
    BLE.getScanParameters(&scanParams);
    scanParams.interval = BLE_SCAN_INTERVAL;
    scanParams.window = BLE_SCAN_WINDOW;
    scanParams.timeout = BLE_SCAN_TIMEOUT;
    scanParams.active = false;              // beacons put their ID in the advertising packet
    ret = BLE.setScanParameters(&scanParams);
    if (ret != SYSTEM_ERROR_NONE) {
        ftLog.error("BLE scan parameters failed: %d", ret);
    }
    if (os_thread_create(&bleThread_, "FTBLE", OS_THREAD_PRIORITY_DEFAULT,
                         Flowtrack::bleThreadEntry, this, OS_THREAD_STACK_SIZE_DEFAULT)) {
        bleThread_ = nullptr;
        ftLog.error("BLE thread not started");  // keep going without beacons
    }
#endif

    started_ = true;
    lastHousekeepingMs_ = millis();
    ftLog.info("started, mode %d, OUT2 %s, BLE %s", (int)mode_,
               FLOWTRACK_USE_OUT2 ? "on" : "off", FLOWTRACK_USE_BLE ? "on" : "off");
    return SYSTEM_ERROR_NONE;
}

// ---------------------------------------------------------------------------
// Sampling thread
// ---------------------------------------------------------------------------

void Flowtrack::threadEntry(void* context) {
    static_cast<Flowtrack*>(context)->sampleLoop();
}

void Flowtrack::sampleLoop() {
    Accum acc = {};
    uint32_t seq = 0;
    int lastOut1 = -1;
    system_tick_t next = millis();
    system_tick_t secStart = next;
    system_tick_t lastSampleMs = next;

    // The IMU clock can differ from its nominal rate by a few percent, and the
    // integrated angle depends on it: count its samples against the system clock
    uint32_t periodStartUs = micros();
    uint32_t periodSamples = 0;

    particle::Bmi160::getInstance().flushFifo();

    while (true) {
        // --- IMU samples since the last pass, oldest first ---
        size_t count = 0;
        unsigned skipped = 0;
        int ret = particle::Bmi160::getInstance().readFifo(fifo_, FIFO_SAMPLES_MAX, count, skipped);
        // Time of the read taken afterwards: readFifo() may wait more than a
        // second for the SPI bus, and the newest sample is from just before it got it
        uint32_t readUs = micros();
        system_tick_t readMs = millis();
        if (ret != SYSTEM_ERROR_NONE) {
            acc.errors++;
        }
        if (skipped > 0) {
            skippedSamples_ += skipped;
        }
        if (ret != SYSTEM_ERROR_NONE || skipped > 0) {
            periodStartUs = readUs;     // gap of unknown length: measure anew
            periodSamples = 0;
        }
        else {
            periodSamples += count;
            uint32_t span = readUs - periodStartUs;
            if (span >= PERIOD_WINDOW_US) {
                float nominal = 1e6f / GYRO_RATE_HZ;
                float period = (periodSamples > 0) ? (float)span / (float)periodSamples : 0.0f;
                if (period > 0.95f * nominal && period < 1.05f * nominal) {
                    samplePeriodUs_ = period;
                }
                periodStartUs = readUs;
                periodSamples = 0;
            }
        }

        // The samples are evenly spaced, the newest one was taken just before
        // readMs; each one goes into the second it was taken in
        float periodMs = samplePeriodUs_ * 1e-3f;
        float dt = samplePeriodUs_ * 1e-6f;
        for (size_t i = 0; i < count; i++) {
            system_tick_t t = readMs - (system_tick_t)lroundf((float)(count - 1 - i) * periodMs);
            if ((int32_t)(t - lastSampleMs) < 0) {
                t = lastSampleMs;
            }
            lastSampleMs = t;
            while ((int32_t)(t - secStart) >= 1000) {
                closeSecond(acc, seq, secStart, readMs);
            }
            addSample(acc, fifo_[i], dt);
        }

        // Seconds without IMU samples (IMU stopped, FIFO overflow) end by the clock
        system_tick_t nowMs = millis();
        while ((int32_t)(nowMs - secStart) >= (int32_t)(1000 + CLOSE_LAG_MS)) {
            closeSecond(acc, seq, secStart, nowMs);
        }

        // --- Optical sensor ---
        int out1 = (digitalRead(PIN_OUT1) == HIGH) ? 1 : 0;
#if FLOWTRACK_USE_OUT2
        int out2 = (digitalRead(PIN_OUT2) == HIGH) ? 1 : 0;
        int code = out1 ? (out2 ? CODE_BOTH : CODE_ON) : (out2 ? CODE_OFF : CODE_NONE);
#else
        int code = out1 ? CODE_ON : CODE_OFF;
#endif
        if (acc.codes[code] < 0xffff) {
            acc.codes[code]++;
        }
        if (lastOut1 >= 0 && out1 != lastOut1 && acc.changes < 255) {
            acc.changes++;
        }
        lastOut1 = out1;

        // --- Wait for the next pass ---
        next += SAMPLE_PERIOD_MS;
        int32_t wait = (int32_t)(next - millis());
        if (wait > 0) {
            delay((unsigned long)wait);
        }
        else {
            next = millis();
        }
    }
}

void Flowtrack::addSample(Accum& acc, const particle::Bmi160FifoSample& s, float dt) {
    const particle::Bmi160Accelerometer& a = s.accel;
    const particle::Bmi160Gyroscope& g = s.gyro;
    acc.n++;
    acc.ax += a.x;
    acc.ay += a.y;
    acc.az += a.z;
    float m = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z) - 1.0f;
    acc.m += m;
    acc.m2 += m * m;
    acc.gx += g.x;
    acc.gy += g.y;
    acc.gz += g.z;
    acc.rx += g.x * dt;
    acc.ry += g.y * dt;
    acc.rz += g.z * dt;
    acc.t += dt;
}

void Flowtrack::closeSecond(Accum& acc, uint32_t& seq, system_tick_t& secStart, system_tick_t nowMs) {
    // After a very long stall, skip the empty seconds instead of sending them
    uint32_t behind = (uint32_t)(nowMs - secStart) / 1000;
    if (behind > 60) {
        uint32_t skip = behind - 2;
        seq += skip;
        secStart += skip * 1000;
        lostRecords_ += skip;
    }

    uint32_t lateS = (uint32_t)(nowMs - (secStart + 1000)) / 1000;
    SecRecord rec = finishSecond(acc, seq, lateS);
    if (os_queue_put(queue_, &rec, 0, nullptr)) {
        lostRecords_++;
    }
    acc = {};
    seq++;
    secStart += 1000;
}

SecRecord Flowtrack::finishSecond(const Accum& acc, uint32_t seq, uint32_t lateS) {
    SecRecord r = {};
    r.seq = seq;
    // lateS: the second ended this many seconds ago (closed after a stall)
    r.time = Time.isValid() ? (uint32_t)Time.now() - lateS : 0;
    r.samples = (acc.n > 0xffff) ? 0xffff : (uint16_t)acc.n;
    r.changes = acc.changes;

    // Optical sensor: state that was present most of the second
    int best = 0;
    for (int i = 1; i < 4; i++) {
        if (acc.codes[i] > acc.codes[best]) {
            best = i;
        }
    }
    r.load = CODE_CHARS[best];

    if (acc.n > 0) {
        float n = (float)acc.n;
        r.ax = toInt16(acc.ax / n * 1000.0f);
        r.ay = toInt16(acc.ay / n * 1000.0f);
        r.az = toInt16(acc.az / n * 1000.0f);

        float mean = acc.m / n;
        float var = acc.m2 / n - mean * mean;
        r.vib = toUint16(sqrtf(var > 0.0f ? var : 0.0f) * 1000.0f);

        // Gyroscope bias: learn it while the vehicle stands still
        float mx = acc.gx / n;
        float my = acc.gy / n;
        float mz = acc.gz / n;
        if (r.vib < VIB_STILL_MG &&
            fabsf(mx) < GYRO_STILL_DPS && fabsf(my) < GYRO_STILL_DPS && fabsf(mz) < GYRO_STILL_DPS) {
            if (!biasValid_) {
                biasX_ = mx;
                biasY_ = my;
                biasZ_ = mz;
                biasValid_ = true;
            }
            else {
                biasX_ += GYRO_BIAS_ALPHA * (mx - biasX_);
                biasY_ += GYRO_BIAS_ALPHA * (my - biasY_);
                biasZ_ += GYRO_BIAS_ALPHA * (mz - biasZ_);
            }
        }

        r.rx = toInt16((acc.rx - biasX_ * acc.t) * 10.0f);
        r.ry = toInt16((acc.ry - biasY_ * acc.t) * 10.0f);
        r.rz = toInt16((acc.rz - biasZ_ * acc.t) * 10.0f);
    }

    r.bx = toInt16(biasX_ * 100.0f);
    r.by = toInt16(biasY_ * 100.0f);
    r.bz = toInt16(biasZ_ * 100.0f);

    takeBestBeacon(r);
    return r;
}

// ---------------------------------------------------------------------------
// BLE thread
// ---------------------------------------------------------------------------

void Flowtrack::bleThreadEntry(void* context) {
    static_cast<Flowtrack*>(context)->bleLoop();
}

void Flowtrack::bleLoop() {
    // Without this, Device OS reports each device only once per scan call
    BleScanFilter filter;
    filter.allowDuplicates(true);
    while (true) {
        // Blocks for BLE_SCAN_TIMEOUT, results arrive in onScanResult()
        int ret = BLE.scanWithFilter(filter, &Flowtrack::onScanResult, this);
        if (ret < 0) {
            delay(1000);    // BLE not ready (yet): try again later
        }
    }
}

void Flowtrack::onScanResult(const BleScanResult* result, void* context) {
    // Runs in the BLE thread with a small stack: keep it short
    if (!result || !context || !isBeacon(result->advertisingData())) {
        return;
    }
    auto self = static_cast<Flowtrack*>(context);
    const BleAddress& addr = result->address();
    uint32_t id = ((uint32_t)addr[2] << 16) | ((uint32_t)addr[1] << 8) | (uint32_t)addr[0];
    int8_t rssi = result->rssi();
    self->blePackets_++;

    std::lock_guard<Mutex> lock(self->bleMutex_);
    for (size_t i = 0; i < self->bleCount_; i++) {
        BleEntry& e = self->bleTable_[i];
        if (e.id == id) {
            if (rssi > e.rssi) {
                e.rssi = rssi;
            }
            if (e.count < 255) {
                e.count++;
            }
            return;
        }
    }
    if (self->bleCount_ < BLE_TABLE_SIZE) {
        self->bleTable_[self->bleCount_++] = {id, rssi, 1};
        return;
    }
    // Table full: replace the weakest entry if this one is stronger
    size_t weakest = 0;
    for (size_t i = 1; i < BLE_TABLE_SIZE; i++) {
        if (self->bleTable_[i].rssi < self->bleTable_[weakest].rssi) {
            weakest = i;
        }
    }
    if (rssi > self->bleTable_[weakest].rssi) {
        self->bleTable_[weakest] = {id, rssi, 1};
    }
}

void Flowtrack::takeBestBeacon(SecRecord& rec) {
    // Called by the sampling thread at the end of each second
    rec.beacon = 0;
    rec.beaconRssi = 0;
    rec.beaconCount = 0;
    std::lock_guard<Mutex> lock(bleMutex_);
    for (size_t i = 0; i < bleCount_; i++) {
        if (rec.beaconCount == 0 || bleTable_[i].rssi > rec.beaconRssi) {
            rec.beacon = bleTable_[i].id;
            rec.beaconRssi = bleTable_[i].rssi;
            rec.beaconCount = bleTable_[i].count;
        }
    }
    bleCount_ = 0;
}

// ---------------------------------------------------------------------------
// Main loop
// ---------------------------------------------------------------------------

void Flowtrack::loop() {
    if (!started_) {
        return;
    }

    SecRecord rec;
    while (os_queue_take(queue_, &rec, 0, nullptr) == 0) {
        handleRecord(rec);
    }

    pumpOutbox();
    housekeeping();
}

void Flowtrack::handleRecord(const SecRecord& rec) {
    lastRec_ = rec;

    bool loadChanged = haveLastLoad_ && rec.load != lastLoad_;
    lastLoad_ = rec.load;
    haveLastLoad_ = true;

    bool active = rec.vib >= VIB_ACTIVE_MG ||
                  absMax3(rec.rx, rec.ry, rec.rz) >= ROT_ACTIVE_DECIDEG ||
                  rec.changes > 0 ||
                  loadChanged;
    if (active) {
        lastActiveSeq_ = rec.seq;
        everActive_ = true;
    }

    bool record = false;
    switch (mode_) {
        case Mode::ALWAYS:
            record = true;
            break;
        case Mode::AUTO:
            record = everActive_ && (rec.seq - lastActiveSeq_) <= HOLD_S;
            break;
        case Mode::OFF:
        default:
            record = false;
            break;
    }

    if (!record) {
        if (recording_) {
            recording_ = false;
            flush();
        }
        // Keep the last few seconds in case activity starts next
        preRoll_[preRollHead_] = rec;
        preRollHead_ = (preRollHead_ + 1) % PRE_ROLL;
        if (preRollCount_ < PRE_ROLL) {
            preRollCount_++;
        }
        return;
    }

    if (!recording_) {
        recording_ = true;
        // Send the seconds right before the activity first, oldest first
        size_t start = (preRollHead_ + PRE_ROLL - preRollCount_) % PRE_ROLL;
        for (size_t i = 0; i < preRollCount_; i++) {
            appendRecord(preRoll_[(start + i) % PRE_ROLL], false);
        }
        preRollCount_ = 0;
    }

    appendRecord(rec, true);

    if (recLen_ > 0 && (rec.seq - firstSeq_) >= PACKET_S - 1) {
        flush();
    }
}

void Flowtrack::appendRecord(const SecRecord& rec, bool withGnss) {
    char gnss[48] = "";
    if (withGnss) {
        LocationStatus status = {};
        if (LocationService::instance().getStatus(status) == SYSTEM_ERROR_NONE && status.locked) {
            LocationPoint point = {};
            if (LocationService::instance().getLocation(point) == SYSTEM_ERROR_NONE &&
                point.locked && point.epochTime != lastFixTime_) {
                lastFixTime_ = point.epochTime;
                long lat = lround(point.latitude * 1e5);
                long lon = lround(point.longitude * 1e5);
                unsigned speed = (unsigned)std::min(9999L, lroundf(point.speed * 10.0f));
                unsigned hacc = (unsigned)std::min(9999L, lroundf(point.horizontalAccuracy));
                snprintf(gnss, sizeof(gnss), ",%ld,%ld,%u,%u", lat, lon, speed, hacc);
            }
        }
    }

    // dt is relative to the first record of the packet; start a packet if empty
    uint32_t base = (recLen_ == 0) ? rec.seq : firstSeq_;
    char beacon[24] = ",,,";
    if (rec.beaconCount > 0) {
        snprintf(beacon, sizeof(beacon), ",%06lx,%d,%u",
                 (unsigned long)rec.beacon, (int)rec.beaconRssi, (unsigned)rec.beaconCount);
    }

    // IMU samples: empty when complete, saves bytes
    char samples[8] = ",";
    if (rec.samples != SAMPLES_NOMINAL) {
        snprintf(samples, sizeof(samples), ",%u", (unsigned)rec.samples);
    }

    char line[160];
    int len = snprintf(line, sizeof(line), "%lu,%c,%u,%u,%d,%d,%d,%d,%d,%d%s%s%s",
                       (unsigned long)(rec.seq - base), rec.load, (unsigned)rec.changes, (unsigned)rec.vib,
                       rec.ax, rec.ay, rec.az, rec.rx, rec.ry, rec.rz, samples, beacon, gnss);
    if (len <= 0 || len >= (int)sizeof(line)) {
        return;
    }

    // Packet full: send it and start a new one with this record
    if (recLen_ > 0 && recLen_ + 1 + (size_t)len > PAYLOAD_MAX - HEADER_MAX) {
        flush();
        len = snprintf(line, sizeof(line), "0,%c,%u,%u,%d,%d,%d,%d,%d,%d%s%s%s",
                       rec.load, (unsigned)rec.changes, (unsigned)rec.vib,
                       rec.ax, rec.ay, rec.az, rec.rx, rec.ry, rec.rz, samples, beacon, gnss);
        if (len <= 0 || len >= (int)sizeof(line)) {
            return;
        }
    }

    if (recLen_ == 0) {
        firstSeq_ = rec.seq;
        firstTime_ = rec.time;
        minSamples_ = 0xffff;
    }
    else {
        recBuf_[recLen_++] = ';';
    }
    memcpy(&recBuf_[recLen_], line, (size_t)len);
    recLen_ += (size_t)len;
    recBuf_[recLen_] = '\0';

    if (rec.samples < minSamples_) {
        minSamples_ = rec.samples;
    }
}

void Flowtrack::flush() {
    if (recLen_ == 0) {
        return;
    }

    float soc = System.batteryCharge();
    int battery = (soc < 0.0f) ? -1 : (int)lroundf(soc);
    int power = (int)System.powerSource();

    char payload[PAYLOAD_MAX + 1];
    int len = snprintf(payload, sizeof(payload),
        "{\"v\":%d,\"t\":%lu,\"s\":%lu,\"m\":%d,\"b\":%d,\"p\":%d,"
        "\"gb\":[%d,%d,%d],\"sm\":%u,\"lq\":%lu,\"lp\":%lu,\"ir\":%lu,\"bl\":%lu,\"is\":%lu,\"r\":\"%s\"}",
        FORMAT_VERSION, (unsigned long)firstTime_, (unsigned long)firstSeq_, (int)mode_,
        battery, power, lastRec_.bx, lastRec_.by, lastRec_.bz, (unsigned)minSamples_,
        (unsigned long)lostRecords_.load(), (unsigned long)lostPackets_, (unsigned long)imuRestarts_,
        (unsigned long)blePackets_.load(), (unsigned long)skippedSamples_.load(), recBuf_);

    recLen_ = 0;
    recBuf_[0] = '\0';

    if (len <= 0 || len >= (int)sizeof(payload)) {
        ftLog.error("packet too long (%d bytes), dropped", len);
        lostPackets_++;
        return;
    }

    if (outbox_.size() >= OUTBOX_MAX) {
        outbox_.pop_front();    // drop the oldest
        lostPackets_++;
    }
    outbox_.emplace_back(payload);
}

void Flowtrack::pumpOutbox() {
    if (outbox_.empty() || !Particle.connected()) {
        return;
    }

    system_tick_t now = millis();
    if (inFlight_ >= MAX_IN_FLIGHT) {
        if (now - lastSendMs_ < IN_FLIGHT_TIMEOUT_MS) {
            return;
        }
        inFlight_ = 0;          // a callback got lost; do not block forever
    }
    if (now - lastSendMs_ < SEND_SPACING_MS) {
        return;
    }

    String data = std::move(outbox_.front());
    outbox_.pop_front();
    lastSendMs_ = now;
    inFlight_++;

    // On an error the callback is called as well (also for a full queue), so the
    // packet goes back into the outbox there and not here.
    CloudService::instance().send(data.c_str(), PRIVATE, CloudServicePublishFlags::NONE,
        [this](CloudServiceStatus status, String&& sent) -> int {
            return onPublished(status, std::move(sent));
        },
        std::numeric_limits<system_tick_t>::max(), EVENT_NAME, 0, PUBLISH_PRIORITY);
}

int Flowtrack::onPublished(CloudServiceStatus status, String&& data) {
    // Runs in CloudService::tick(): only touch our own state, never send from here
    if (inFlight_ > 0) {
        inFlight_--;
    }

    if (status == CloudServiceStatus::SUCCESS) {
        sentPackets_++;
        return 0;
    }

    if (outbox_.size() >= OUTBOX_MAX) {
        lostPackets_++;
    }
    else {
        outbox_.push_front(std::move(data));
    }
    return 0;
}

void Flowtrack::housekeeping() {
    system_tick_t now = millis();
    if (now - lastHousekeepingMs_ < 60000) {
        return;
    }
    lastHousekeepingMs_ = now;

    // The IMU must stay in normal mode (accelerometer and gyroscope)
    uint8_t pmu = 0;
    if (particle::Bmi160::getInstance().getPmuStatus(pmu) == SYSTEM_ERROR_NONE) {
        uint8_t accPmu = (pmu >> 4) & 0x3;
        uint8_t gyrPmu = (pmu >> 2) & 0x3;
        if (accPmu != 0x1 || gyrPmu != 0x1) {
            ftLog.warn("IMU not in normal mode (PMU_STATUS 0x%02x), restarting", pmu);
            imuRestarts_++;
            particle::Bmi160::getInstance().startContinuous(GYRO_RANGE_DPS, GYRO_RATE_HZ);
        }
    }

    uint32_t blePackets = blePackets_.load();
    ftLog.info("seq %lu load %c vib %u samples %u imu period %lu us lost %lu beacons/min %lu | outbox %u in flight %u sent %lu lost rec %lu pkt %lu",
               (unsigned long)lastRec_.seq, lastRec_.load ? lastRec_.load : '-', (unsigned)lastRec_.vib,
               (unsigned)lastRec_.samples, (unsigned long)lroundf(samplePeriodUs_),
               (unsigned long)skippedSamples_.load(), (unsigned long)(blePackets - blePacketsLogged_),
               (unsigned)outbox_.size(), inFlight_,
               (unsigned long)sentPackets_, (unsigned long)lostRecords_.load(), (unsigned long)lostPackets_);
    blePacketsLogged_ = blePackets;
}

int Flowtrack::fnMode(String arg) {
    arg.trim();
    arg.toLowerCase();
    if (arg == "auto") {
        mode_ = Mode::AUTO;
    }
    else if (arg == "always") {
        mode_ = Mode::ALWAYS;
    }
    else if (arg == "off") {
        mode_ = Mode::OFF;
    }
    else if (arg.length() > 0) {
        return -1;
    }
    ftLog.info("mode %d", (int)mode_);
    return (int)mode_;
}

} // namespace flowtrack
