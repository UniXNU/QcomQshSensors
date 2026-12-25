// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-kernel IOKit HID sensor publisher for SM8550 ADSP/SSC QSH sensors.
// Publishes:
//   - QcomQshSensorDevice (IOHIDDevice) for Accel, Gyro, Mag, Proximity, Orientation.
//     Proximity (0xff00/0x08 + 0x0c/0x0109) stamps Built-In=true, Placement=1 (32-bit),
//     AND NeedsHostState=false on BOTH the IOHIDDevice AND its child IOHIDInterface/IOHIDEventDriver
//     so backboardd reliably blanks the OLED panel and disables touch during handset calls
//     while keeping the screen on in speakerphone mode.
//   - QcomQshAlsHidService (IOHIDEventService) for ALS (0xff00/0x04) aligned with
//     QSH sns_ambient_light (sns_tcs3720/sns_tcs3408) and iOS 27 CoreBrightness.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/hid/IOHIDDevice.h>
#include <IOKit/hid/IOHIDEventService.h>
#include <IOKit/hid/IOHIDEvent.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <string.h>

extern "C" {
#include "fuxi_sensors_hid.h"
#include "SensorsHid.h"
#include "QcomQshAlsHidCore.h"
}

extern "C" IOReturn fuxi_spu_client_open(IOService *provider, task_t task, void *security, UInt32 type,
                                         OSDictionary *properties, IOUserClient **handler);

namespace {
void stampProximityProperties(IORegistryEntry *entry) {
    if (!entry) return;
    entry->setProperty("Built-In", kOSBooleanTrue);
    entry->setProperty("Placement", 1ULL, 32);
    entry->setProperty("NeedsHostState", kOSBooleanFalse);
}

void walkAndStampProximityChildren(IORegistryEntry *parent, unsigned depth) {
    if (!parent || !depth) return;
    OSIterator *it = parent->getChildIterator(gIOServicePlane);
    if (!it) return;
    while (OSObject *obj = it->getNextObject()) {
        IORegistryEntry *child = OSDynamicCast(IORegistryEntry, obj);
        if (!child) continue;
        if (child->metaCast("IOHIDEventDriver") || child->metaCast("IOHIDInterface")) {
            stampProximityProperties(child);
        }
        walkAndStampProximityChildren(child, depth - 1);
    }
    it->release();
}
} // namespace

/* Stamps Built-In=true, Placement=1 (32-bit), and NeedsHostState=false onto a proximity
 * IOHIDDevice and its attached IOHIDInterface / IOHIDEventDriver children. */
extern "C" void qcom_qsh_stamp_proximity_driver(IOService *proxDevice) {
    if (!proxDevice) return;
    stampProximityProperties(proxDevice);
    walkAndStampProximityChildren(proxDevice, 4);
}

class QcomQshSensorDevice : public IOHIDDevice {
    OSDeclareDefaultStructors(QcomQshSensorDevice)

    int kind = -1;
    IOWorkLoop *loop = nullptr;
    IOBufferMemoryDescriptor *reportBuf = nullptr;
    bool proxStamped = false;

    static void sinkCallback(void *ctx, const uint8_t *report, uint32_t length) {
        auto *self = static_cast<QcomQshSensorDevice *>(ctx);
        if (self) self->dispatchReport(report, length);
    }

    void dispatchReport(const uint8_t *report, uint32_t length) {
        if (!report || !length || !reportBuf || length > reportBuf->getCapacity()) return;
        if (kind == FUXI_SENSOR_PROXIMITY && !proxStamped) {
            qcom_qsh_stamp_proximity_driver(this);
            proxStamped = true;
        }
        if (reportBuf->writeBytes(0, report, length) != length) return;
        reportBuf->setLength(length);
        (void)handleReportWithTime(mach_absolute_time(), reportBuf, kIOHIDReportTypeInput, 0);
    }

public:
    void selectKind(int k) { kind = k; }

    IOWorkLoop *getWorkLoop() const override { return loop; }
    OSString *newTransportString() const override { return OSString::withCString("ADSP"); }
    OSString *newManufacturerString() const override { return OSString::withCString("Qualcomm"); }
    OSString *newProductString() const override { return OSString::withCString(fuxi_sensor_product(kind)); }

    IOReturn newReportDescriptor(IOMemoryDescriptor **out) const override {
        size_t len = 0;
        const uint8_t *desc = fuxi_sensor_descriptor(kind, &len);
        if (!desc || !len) return kIOReturnUnsupported;
        *out = IOBufferMemoryDescriptor::withBytes(desc, len, kIODirectionNone);
        return *out ? kIOReturnSuccess : kIOReturnNoMemory;
    }

    IOReturn setReport(IOMemoryDescriptor *report, IOHIDReportType reportType, IOOptionBits options) override {
        if (reportType == kIOHIDReportTypeFeature && report) {
            uint8_t buf[16] = {};
            const IOByteCount len = report->getLength() < sizeof(buf) ? report->getLength() : sizeof(buf);
            if (len > 0 && report->readBytes(0, buf, len) == len) {
                fuxi_sensor_hid_feature(kind, buf, static_cast<uint32_t>(len));
            }
            return kIOReturnSuccess;
        }
        return IOHIDDevice::setReport(report, reportType, options);
    }

    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                           IOUserClient **handler) override {
        if (kind == FUXI_SENSOR_ORIENT && type == SNS_HID_SPU_CLIENT) {
            return fuxi_spu_client_open(this, owningTask, securityID, type, properties, handler);
        }
        return IOHIDDevice::newUserClient(owningTask, securityID, type, properties, handler);
    }

    bool start(IOService *provider) override {
        const SnsHidKind *spec = kind >= 0 ? sns_hid_kind(static_cast<unsigned>(kind)) : nullptr;
        if (!spec) return false;
        loop = IOWorkLoop::workLoop();
        reportBuf = IOBufferMemoryDescriptor::withCapacity(128, kIODirectionNone);
        if (!loop || !reportBuf) return false;

        setProperty("Built-In", kOSBooleanTrue);
        setProperty("HIDDefaultBehavior", kOSBooleanTrue);
        setProperty("LocationID", static_cast<unsigned long long>(0x51534800u + static_cast<unsigned>(kind)), 32);
        setProperty("PrimaryUsagePage", static_cast<unsigned long long>(spec->page), 32);
        setProperty("PrimaryUsage", static_cast<unsigned long long>(spec->usage), 32);
        if (spec->placement) {
            setProperty("Placement", static_cast<unsigned long long>(spec->placement), 32);
        }
        if (spec->needs_host_state_false || kind == FUXI_SENSOR_PROXIMITY) {
            stampProximityProperties(this);
        }
        if (kind == FUXI_SENSOR_ORIENT) {
            setProperty("NativeSandboxGrantProcess", "*");
            OSDictionary *plugins = OSDictionary::withCapacity(1);
            OSString *path = OSString::withCString(SNS_HID_SPU_PLUGIN_PATH);
            if (plugins && path) {
                plugins->setObject(SNS_HID_SPU_PLUGIN_TYPE, path);
                setProperty("IOCFPlugInTypes", plugins);
            }
            OSSafeReleaseNULL(path);
            OSSafeReleaseNULL(plugins);
        }

        if (!IOHIDDevice::start(provider)) return false;
        if (kind == FUXI_SENSOR_PROXIMITY) {
            qcom_qsh_stamp_proximity_driver(this);
        }
        fuxi_sensor_hid_set_sink(kind, sinkCallback, this);
        return true;
    }

    void stop(IOService *provider) override {
        fuxi_sensor_hid_set_sink(kind, nullptr, nullptr);
        IOHIDDevice::stop(provider);
    }

    void free() override {
        OSSafeReleaseNULL(reportBuf);
        OSSafeReleaseNULL(loop);
        IOHIDDevice::free();
    }
};

OSDefineMetaClassAndStructors(QcomQshSensorDevice, IOHIDDevice)

/* Pure-kernel IOHIDEventService for ALS (0xff00/0x04) aligned with CoreBrightness & TCS3720/TCS3408. */
class QcomQshAlsHidService;
static QcomQshAlsHidService *volatile gQshAlsService = nullptr;

class QcomQshAlsHidService : public IOHIDEventService {
    OSDeclareDefaultStructors(QcomQshAlsHidService)

    IOWorkLoop *workLoop = nullptr;
    IOTimerEventSource *dispatchTimer = nullptr;
    IOLock *stateLock = nullptr;
    OSString *transportStr = nullptr;
    OSString *manufacturerStr = nullptr;
    OSString *productStr = nullptr;

    QcomQshAlsHidFilter filter{};
    uint32_t pendingLux = 0u;
    uint32_t pendingRawAdc = 0u;
    uint32_t lastLux = 0u;
    uint32_t lastRawAdc = 0u;
    QcomQshAlsChannels lastCh{};
    bool pendingValid = false;
    bool pendingForceReplay = false;
    bool hasSample = false;

    uint32_t eventsDispatched = 0u;
    uint32_t copyEventCount = 0u;
    uint32_t copyMatchingEventCount = 0u;
    uint32_t reportIntervalSetCount = 0u;
    uint32_t wakeReplayCount = 0u;

    static uint64_t nowMs() {
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        return ns / NSEC_PER_MSEC;
    }

    /* Only publish kUSBContainerID when the display itself exposes a matching IOMFBUUID
     * (macOS NativeLegacyDisplay); omit orphaned container IDs on iOS where Built-In matches. */
    void publishContainerIDIfPaired() {
        OSDictionary *match = IOService::nameMatching("NativeLegacyDisplay");
        if (!match) return;
        IOService *disp = IOService::copyMatchingService(match);
        match->release();
        if (!disp) return;
        OSObject *prop = disp->copyProperty("IOMFBUUID");
        if (OSString *uuid = OSDynamicCast(OSString, prop)) {
            setProperty("kUSBContainerID", uuid);
        }
        OSSafeReleaseNULL(prop);
        disp->release();
    }

    static void sampleSink(const QcomQshAlsSample *sample) {
        if (!sample) return;
        QcomQshAlsHidService *svc = __atomic_load_n(&gQshAlsService, __ATOMIC_ACQUIRE);
        if (svc) svc->onAlsSample(*sample);
    }

    static void dispatchTimerFired(OSObject *owner, IOTimerEventSource *) {
        QcomQshAlsHidService *self = OSDynamicCast(QcomQshAlsHidService, owner);
        if (self) self->flushPending();
    }

    void flushPending() {
        if (!stateLock) return;
        uint32_t lux = 0u;
        uint32_t rawAdc = 0u;
        bool valid = false;
        bool forceReplay = false;
        IOLockLock(stateLock);
        if (pendingValid) {
            lux = pendingLux;
            rawAdc = pendingRawAdc;
            forceReplay = pendingForceReplay;
            pendingValid = false;
            pendingForceReplay = false;
            valid = true;
        }
        IOLockUnlock(stateLock);
        if (!valid) return;

        lux = qcom_qsh_als_clamp_value(lux);
        rawAdc = qcom_qsh_als_clamp_value(rawAdc);
        QcomQshAlsChannels ch{};
        qcom_qsh_als_derive_channels(lux, rawAdc, &ch);
        const uint64_t ms = nowMs();
        bool emit = false;
        IOLockLock(stateLock);
        lastLux = lux;
        lastRawAdc = rawAdc;
        lastCh = ch;
        hasSample = true;
        emit = qcom_qsh_als_hid_filter_accept(&filter, lux, ms, forceReplay ? 1 : 0) != 0;
        IOLockUnlock(stateLock);
        if (!emit) return;

        setProperty("CurrentLux", static_cast<unsigned long long>(lux), 32);
        setProperty("CurrentLuxValue", static_cast<unsigned long long>(lux), 32);
        setProperty("RawAdc", static_cast<unsigned long long>(rawAdc), 32);
        IOHIDEvent *event = IOHIDEvent::ambientLightSensorEvent(
            mach_absolute_time(), lux, ch.ch0, ch.ch1, ch.ch2, ch.ch3, 0u);
        if (event) {
            dispatchEvent(event, 0u);
            event->release();
            const uint32_t dispatched = __atomic_add_fetch(&eventsDispatched, 1u, __ATOMIC_RELAXED);
            setProperty("EventsDispatched", static_cast<unsigned long long>(dispatched), 32);
            if (forceReplay) {
                const uint32_t replays = __atomic_add_fetch(&wakeReplayCount, 1u, __ATOMIC_RELAXED);
                setProperty("WakeReplayCount", static_cast<unsigned long long>(replays), 32);
            }
        }
    }

public:
    IOWorkLoop *getWorkLoop() const override { return workLoop; }

    bool handleStart(IOService *provider) override {
        if (!IOHIDEventService::handleStart(provider)) return false;
        stateLock = IOLockAlloc();
        workLoop = IOWorkLoop::workLoop();
        if (!stateLock || !workLoop) return false;
        dispatchTimer = IOTimerEventSource::timerEventSource(this, &QcomQshAlsHidService::dispatchTimerFired);
        if (!dispatchTimer || workLoop->addEventSource(dispatchTimer) != kIOReturnSuccess) {
            OSSafeReleaseNULL(dispatchTimer);
            return false;
        }
        transportStr = OSString::withCString("ADSP");
        manufacturerStr = OSString::withCString("Qualcomm");
        productStr = OSString::withCString("als");
        if (!transportStr || !manufacturerStr || !productStr) return false;

        qcom_qsh_als_hid_filter_init(&filter, QCOM_QSH_ALS_DEFAULT_INTERVAL_US);
        setProperty("Built-In", true);
        setProperty("HIDServiceSupport", true);
        setProperty("PrimaryUsagePage", static_cast<unsigned long long>(QCOM_QSH_ALS_USAGE_PAGE_APPLE_VENDOR), 32);
        setProperty("PrimaryUsage", static_cast<unsigned long long>(QCOM_QSH_ALS_USAGE_ALS), 32);
        setProperty("Orientation", static_cast<unsigned long long>(QCOM_QSH_ALS_ORIENTATION_NORTH), 32);
        setProperty("Placement", static_cast<unsigned long long>(QCOM_QSH_ALS_PLACEMENT_FRONT), 32);
        setProperty("SensorLocation", static_cast<unsigned long long>(QCOM_QSH_ALS_LOCATION_FRONT), 32);
        setProperty("ALSSensorType", static_cast<unsigned long long>(QCOM_QSH_ALS_SENSOR_TYPE), 32);
        setProperty("ALSFastIntegrationTime", static_cast<unsigned long long>(QCOM_QSH_ALS_FAST_INTEGRATION_US), 32);
        setProperty("ALSSuperFastIntegrationTime", static_cast<unsigned long long>(QCOM_QSH_ALS_SUPER_FAST_INTEGRATION_US), 32);
        setProperty("ALSSlowIntegrationTime", static_cast<unsigned long long>(QCOM_QSH_ALS_SLOW_INTEGRATION_US), 32);
        setProperty("ReportInterval", static_cast<unsigned long long>(filter.report_interval_us), 32);
        setProperty("SensorPropertySupported", static_cast<unsigned long long>(QCOM_QSH_ALS_SENSOR_PROP_REPORT_INT), 32);
        setProperty("EventsDispatched", 0ULL, 32);
        setProperty("CopyEventCount", 0ULL, 32);
        setProperty("CopyMatchingEventCount", 0ULL, 32);
        setProperty("ReportIntervalSetCount", 0ULL, 32);
        setProperty("WakeReplayCount", 0ULL, 32);
        publishContainerIDIfPaired();

        __atomic_store_n(&gQshAlsService, this, __ATOMIC_RELEASE);
        qcom_qsh_als_set_sample_sink(sampleSink);
        qcom_qsh_als_wake_replay();
        return true;
    }

    void handleStop(IOService *provider) override {
        qcom_qsh_als_set_sample_sink(nullptr);
        QcomQshAlsHidService *expected = this;
        (void)__atomic_compare_exchange_n(&gQshAlsService, &expected, nullptr, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
        if (dispatchTimer) {
            dispatchTimer->cancelTimeout();
            if (workLoop) workLoop->removeEventSource(dispatchTimer);
            OSSafeReleaseNULL(dispatchTimer);
        }
        IOHIDEventService::handleStop(provider);
    }

    void free() override {
        OSSafeReleaseNULL(dispatchTimer);
        OSSafeReleaseNULL(transportStr);
        OSSafeReleaseNULL(manufacturerStr);
        OSSafeReleaseNULL(productStr);
        OSSafeReleaseNULL(workLoop);
        if (stateLock) { IOLockFree(stateLock); stateLock = nullptr; }
        IOHIDEventService::free();
    }

    OSString *getTransport() override { return transportStr; }
    OSString *getManufacturer() override { return manufacturerStr; }
    OSString *getProduct() override { return productStr; }
    UInt32 getLocationID() override { return 5u; }
    UInt32 getVendorID() override { return 0u; }
    UInt32 getProductID() override { return 0u; }
    UInt32 getPrimaryUsagePage() override { return QCOM_QSH_ALS_USAGE_PAGE_APPLE_VENDOR; }
    UInt32 getPrimaryUsage() override { return QCOM_QSH_ALS_USAGE_ALS; }

    UInt32 getReportInterval() override {
        if (!stateLock) return QCOM_QSH_ALS_DEFAULT_INTERVAL_US;
        IOLockLock(stateLock);
        const UInt32 interval = filter.report_interval_us;
        IOLockUnlock(stateLock);
        return interval;
    }

    IOReturn setSystemProperties(OSDictionary *properties) override {
        if (properties && stateLock) {
            if (OSNumber *ri = OSDynamicCast(OSNumber, properties->getObject("ReportInterval"))) {
                const uint32_t clamped = qcom_qsh_als_clamp_report_interval_us(ri->unsigned32BitValue());
                IOLockLock(stateLock);
                qcom_qsh_als_hid_filter_set_interval(&filter, clamped);
                IOLockUnlock(stateLock);
                setProperty("ReportInterval", static_cast<unsigned long long>(clamped), 32);
                const uint32_t sets = __atomic_add_fetch(&reportIntervalSetCount, 1u, __ATOMIC_RELAXED);
                setProperty("ReportIntervalSetCount", static_cast<unsigned long long>(sets), 32);
            }
        }
        return IOHIDEventService::setSystemProperties(properties);
    }

    IOHIDEvent *copyEvent(IOHIDEventType type, IOHIDEvent *, IOOptionBits) override {
        if (type != kIOHIDEventTypeAmbientLightSensor || !stateLock) return nullptr;
        IOLockLock(stateLock);
        const bool ok = hasSample;
        const uint32_t lux = lastLux;
        const QcomQshAlsChannels ch = lastCh;
        IOLockUnlock(stateLock);
        if (!ok) return nullptr;
        const uint32_t copies = __atomic_add_fetch(&copyEventCount, 1u, __ATOMIC_RELAXED);
        setProperty("CopyEventCount", static_cast<unsigned long long>(copies), 32);
        return IOHIDEvent::ambientLightSensorEvent(
            mach_absolute_time(), lux, ch.ch0, ch.ch1, ch.ch2, ch.ch3, 0u);
    }

    IOHIDEvent *copyMatchingEvent(OSDictionary *matching) override {
        int hasType = 0;
        uint32_t evType = 0u;
        if (matching) {
            if (OSNumber *typeNum = OSDynamicCast(OSNumber, matching->getObject("EventType"))) {
                hasType = 1;
                evType = typeNum->unsigned32BitValue();
            }
        }
        if (!qcom_qsh_als_matching_accepts(hasType, evType)) return nullptr;
        const uint32_t matches = __atomic_add_fetch(&copyMatchingEventCount, 1u, __ATOMIC_RELAXED);
        setProperty("CopyMatchingEventCount", static_cast<unsigned long long>(matches), 32);
        return copyEvent(kIOHIDEventTypeAmbientLightSensor, nullptr, 0u);
    }

    void onAlsSample(const QcomQshAlsSample &sample) {
        if (!stateLock || !dispatchTimer) return;
        IOLockLock(stateLock);
        pendingLux = sample.lux;
        pendingRawAdc = sample.raw_adc;
        pendingValid = true;
        if ((sample.flags & QCOM_QSH_ALS_FLAG_FORCE_REPLAY) != 0u) {
            pendingForceReplay = true;
        }
        IOLockUnlock(stateLock);
        dispatchTimer->setTimeoutUS(1);
    }
};

OSDefineMetaClassAndStructors(QcomQshAlsHidService, IOHIDEventService)

extern "C" IOService *qcom_qsh_sensor_device_allocate(int kind) {
    auto *dev = new QcomQshSensorDevice;
    if (dev) dev->selectKind(kind);
    return dev;
}

extern "C" IOService *qcom_qsh_als_hid_allocate(void) {
    return new QcomQshAlsHidService;
}
