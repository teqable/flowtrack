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
 * What it does
 * ------------
 * The IMU samples accelerometer and gyroscope at 50 Hz into its FIFO (about
 * 1.5 s deep), so samples survive while the shared SPI bus is busy with GNSS
 * or Wi-Fi. A sampling thread empties the FIFO, reads the optical sensor
 * inputs every 20 ms and condenses both into one record per second. A BLE thread
 * scans continuously for beacons (Eddystone, iBeacon, Teltonika EYE) and adds
 * the strongest beacon of each second to the record. The main
 * loop decides which seconds are sent (only around activity in AUTO mode),
 * packs the records into events named "loc-data" of at most PAYLOAD_MAX
 * bytes (one Data Operation each) and keeps packets while offline.
 *
 * Event "loc-data", JSON:
 *   v   format version (3)
 *   t   Unix time of the first record in s (0 = time not yet known)
 *   s   sequence number of the first record (seconds since flowtrack start)
 *   m   mode: 0 off, 1 auto, 2 always
 *   b   battery state of charge in % (-1 = unknown)
 *   p   power source (System.powerSource(): 1 VIN, 2 USB host, 3 USB adapter,
 *       5 battery)
 *   gb  gyroscope bias x,y,z in 0.01 deg/s (already subtracted below)
 *   sm  lowest number of IMU samples in one second within this packet (normal 50)
 *   lq  records lost since boot because the main loop was too slow
 *   lp  packets lost since boot because the outbox was full (offline too long)
 *   ir  IMU restarts since boot
 *   bl  beacon packets received since boot (all beacons)
 *   is  IMU samples lost since boot because the FIFO was full
 *   r   records, separated by ';', fields separated by ',':
 *         dt   seconds since the first record (s + dt = sequence number)
 *         L    optical sensor: 1 = OUT1 active, 0 = OUT1 inactive,
 *              X = OUT1 and OUT2 both inactive (cable break or no supply),
 *              E = both active (fault); X and E only with FLOWTRACK_USE_OUT2
 *         c    number of OUT1 changes within the second
 *         vib  standard deviation of |a| in mg (vibration, driving)
 *         ax,ay,az  mean acceleration in mg (gravity included: tilt)
 *         rx,ry,rz  rotation within the second in 0.1 deg (bias removed)
 *         n    IMU samples in this second; empty = 50 (complete). Fewer
 *              samples make ax..rz less reliable (version 3)
 *         bid  strongest beacon of the second: last 3 bytes of its BLE address
 *              as hex, e.g. "123456" for C0:FF:EE:12:34:56; empty if none
 *         brssi  its strongest signal in the second in dBm; empty if none
 *         bn   number of its packets received in the second; empty if none
 *       optional, only with a new GNSS fix:
 *         lat,lon   degrees * 1e5
 *         v    GNSS speed in 0.1 m/s
 *         acc  horizontal accuracy in m
 *
 * Cloud function "ftmode": "auto", "always", "off"; empty argument returns
 * the current mode. The mode is not stored: after a restart it is
 * FLOWTRACK_DEFAULT_MODE again.
 */

#pragma once

#include "Particle.h"
#include "cloud_service.h"
#include "bmi160.h"
#include <atomic>
#include <deque>

// AO038 OUT2 (dark switching) wired through the second voltage divider to
// M8 pin 4 (D9). Enables the cable break detection. Set to 0 if pin 4 is
// not connected (an open input would read random values).
#ifndef FLOWTRACK_USE_OUT2
#define FLOWTRACK_USE_OUT2              (1)
#endif

// Scan for BLE beacons (Eddystone, iBeacon, Teltonika EYE)
#ifndef FLOWTRACK_USE_BLE
#define FLOWTRACK_USE_BLE               (1)
#endif

// Mode after a restart: 0 off, 1 auto, 2 always
#ifndef FLOWTRACK_DEFAULT_MODE
#define FLOWTRACK_DEFAULT_MODE          (1)
#endif

namespace flowtrack {

// ---- Inputs ----------------------------------------------------------------
constexpr pin_t PIN_OUT1 = D3;                  // M8 pin 3, AO038 OUT1 (light switching)
constexpr pin_t PIN_OUT2 = D9;                  // M8 pin 4, AO038 OUT2 (dark switching)

// ---- Sampling --------------------------------------------------------------
constexpr system_tick_t SAMPLE_PERIOD_MS = 20;  // 50 Hz
constexpr float GYRO_RANGE_DPS = 250.0f;        // forklift turns stay well below
constexpr float GYRO_RATE_HZ = 50.0f;           // IMU output rate (gyroscope and accelerometer)
constexpr unsigned SAMPLES_NOMINAL = 50;        // IMU samples per second at GYRO_RATE_HZ
constexpr size_t FIFO_SAMPLES_MAX = 80;         // the FIFO holds at most 78 samples
constexpr system_tick_t CLOSE_LAG_MS = 100;     // close a second without IMU samples this late
constexpr uint32_t PERIOD_WINDOW_US = 60000000; // estimate the IMU sample period over 60 s

// ---- BLE beacons -------------------------------------------------------------
constexpr uint16_t BLE_SCAN_INTERVAL = 80;      // 50 ms, in 0.625 ms units
constexpr uint16_t BLE_SCAN_WINDOW = 80;        // = interval: listen all the time
constexpr uint16_t BLE_SCAN_TIMEOUT = 500;      // 5 s per scan call (10 ms units), restarted at once
constexpr size_t BLE_TABLE_SIZE = 8;            // beacons tracked within one second

// ---- Activity detection (AUTO mode) -----------------------------------------
constexpr uint16_t VIB_ACTIVE_MG = 20;          // vibration that counts as activity
constexpr int16_t ROT_ACTIVE_DECIDEG = 30;      // 3.0 deg turned within one second
constexpr uint32_t HOLD_S = 30;                 // keep sending this long after activity
constexpr size_t PRE_ROLL = 3;                  // seconds sent from before the activity

// ---- Gyroscope bias (estimated while the vehicle stands still) --------------
constexpr uint16_t VIB_STILL_MG = 8;
constexpr float GYRO_STILL_DPS = 5.0f;
constexpr float GYRO_BIAS_ALPHA = 0.1f;

// ---- Packets ---------------------------------------------------------------
constexpr const char* EVENT_NAME = "loc-data";  // "loc" prefix: existing webhook logs it
constexpr const char* FUNCTION_NAME = "ftmode";
constexpr uint32_t PACKET_S = 25;               // at most this many seconds per packet
constexpr size_t PAYLOAD_MAX = 1000;            // bytes per event = 1 Data Operation
constexpr size_t HEADER_MAX = 190;              // reserved for the JSON header (worst case 183)
constexpr size_t OUTBOX_MAX = 20;               // packets kept while offline (~20 KB RAM)
constexpr unsigned MAX_IN_FLIGHT = 2;
constexpr system_tick_t SEND_SPACING_MS = 1000;
constexpr system_tick_t IN_FLIGHT_TIMEOUT_MS = 120000;
constexpr std::size_t PUBLISH_PRIORITY = 1;     // below the standard "loc" events (0)
constexpr int FORMAT_VERSION = 3;

static_assert(PAYLOAD_MAX <= particle::protocol::MAX_EVENT_DATA_LENGTH,
              "PAYLOAD_MAX exceeds the event data size of this Device OS");

enum class Mode : int {
    OFF = 0,
    AUTO = 1,
    ALWAYS = 2,
};

// One second, condensed by the sampling thread
struct SecRecord {
    uint32_t seq;           // seconds since flowtrack start
    uint32_t time;          // Unix time, 0 = unknown
    uint16_t samples;       // IMU samples in this second
    char load;              // '0', '1', 'X', 'E'
    uint8_t changes;        // OUT1 changes
    int16_t ax, ay, az;     // mg
    uint16_t vib;           // mg
    int16_t rx, ry, rz;     // 0.1 deg
    int16_t bx, by, bz;     // gyroscope bias, 0.01 deg/s
    uint32_t beacon;        // strongest beacon: last 3 address bytes
    int8_t beaconRssi;      // dBm
    uint8_t beaconCount;    // packets in this second, 0 = no beacon
};

class Flowtrack {
public:
    static Flowtrack& instance();

    // Call in setup() after Tracker::instance().init()
    int init();

    // Call in loop() after Tracker::instance().loop()
    void loop();

private:
    Flowtrack() = default;

    // Sums over one second, sampling thread only
    struct Accum {
        uint32_t n;
        uint32_t errors;
        float ax, ay, az;   // g
        float m, m2;        // |a| - 1 g and its square
        float gx, gy, gz;   // deg/s, for the mean rate
        float rx, ry, rz;   // deg, integrated
        float t;            // s, integrated time
        uint16_t codes[4];
        uint8_t changes;
    };

    struct BleEntry {
        uint32_t id;
        int8_t rssi;
        uint8_t count;
    };

    static void threadEntry(void* context);
    static void bleThreadEntry(void* context);
    static void onScanResult(const BleScanResult* result, void* context);
    void bleLoop();
    void takeBestBeacon(SecRecord& rec);
    void sampleLoop();
    void addSample(Accum& acc, const particle::Bmi160FifoSample& s, float dt);
    void closeSecond(Accum& acc, uint32_t& seq, system_tick_t& secStart, system_tick_t nowMs);
    SecRecord finishSecond(const Accum& acc, uint32_t seq, uint32_t lateS);

    void handleRecord(const SecRecord& rec);
    void appendRecord(const SecRecord& rec, bool withGnss);
    void flush();
    void pumpOutbox();
    int onPublished(CloudServiceStatus status, String&& data);
    void housekeeping();
    int fnMode(String arg);

    static Flowtrack* instance_;

    bool started_ = false;
    os_thread_t thread_ = nullptr;
    os_queue_t queue_ = nullptr;

    // Sampling thread state
    float biasX_ = 0.0f, biasY_ = 0.0f, biasZ_ = 0.0f;
    bool biasValid_ = false;
    particle::Bmi160FifoSample fifo_[FIFO_SAMPLES_MAX] = {};
    float samplePeriodUs_ = 1e6f / GYRO_RATE_HZ;    // measured against the system clock

    // Main loop state
    Mode mode_ = static_cast<Mode>(FLOWTRACK_DEFAULT_MODE);
    bool recording_ = false;
    bool everActive_ = false;
    bool haveLastLoad_ = false;
    char lastLoad_ = '0';
    uint32_t lastActiveSeq_ = 0;
    SecRecord preRoll_[PRE_ROLL] = {};
    size_t preRollCount_ = 0;
    size_t preRollHead_ = 0;

    char recBuf_[PAYLOAD_MAX] = {};
    size_t recLen_ = 0;
    uint32_t firstSeq_ = 0;
    uint32_t firstTime_ = 0;
    uint16_t minSamples_ = 0xffff;
    SecRecord lastRec_ = {};
    time_t lastFixTime_ = 0;

    std::deque<String> outbox_;
    unsigned inFlight_ = 0;
    system_tick_t lastSendMs_ = 0;
    system_tick_t lastHousekeepingMs_ = 0;

    // Counters
    std::atomic<uint32_t> lostRecords_{0};  // written by the sampling thread
    std::atomic<uint32_t> skippedSamples_{0};   // IMU samples lost (FIFO full), sampling thread

    // BLE: filled by the scan callback, emptied each second by the sampling thread
    os_thread_t bleThread_ = nullptr;
    Mutex bleMutex_;
    BleEntry bleTable_[BLE_TABLE_SIZE] = {};
    size_t bleCount_ = 0;
    std::atomic<uint32_t> blePackets_{0};
    uint32_t blePacketsLogged_ = 0;
    uint32_t lostPackets_ = 0;
    uint32_t sentPackets_ = 0;
    uint32_t imuRestarts_ = 0;
};

} // namespace flowtrack
