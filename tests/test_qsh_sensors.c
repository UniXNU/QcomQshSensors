/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host C11 ASan+UBSan unit tests for QcomQshSensors:
 *   - Protobuf & QshPosition decoding (SensorsPb.c, QshPosition.h)
 *   - QSH SSC QMI/protobuf SUID, attribute, sensor & proximity event parsing (SensorsSsc.c)
 *   - Fixed-point float32/Q16 conversion & axis mapping (SensorsFixed.c)
 *   - Orientation hysteresis state machine (SensorsOrient.c)
 *   - SSCPACK1 sensor registry pack parsing (SensorsPack.c)
 *   - Proximity HID descriptor (0xff00/0x08 + 0x0c/0x0109), Built-In/Placement=1/NeedsHostState=false
 *     personalities, report packing, qcom_qsh_proximity_state(), ALS 0xff00/0x04 & motion dispatch
 *   - Raise-to-Wake state machine with proximity pocket rejection (FuxiRaiseToWakeCore.h) */
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

#include "../SensorsPb.h"
#include "../SensorsSsc.h"
#include "../SensorsFixed.h"
#include "../SensorsOrient.h"
#include "../SensorsPack.h"
#include "../SensorsHid.h"
#include "../SensorsCore.h"
#include "../SensorsRpc.h"
#include "../QshPosition.h"
#include "../FuxiRaiseToWakeCore.h"
#include "../QcomQshAlsHidCore.h"
#include "../fuxi_sensors_hid.h"

#ifdef QCOM_QSH_TEST_HOOKS
extern void fuxi_sensors_gyro_test_set_slot_seq(uint32_t slot_idx, uint64_t seq);
extern void fuxi_sensors_als_reset(void);
#endif

/* Host mock for kernel mach_absolute_time() + absolutetime_to_nanoseconds() at 24 MHz (SM8550 fuxi). */
static uint64_t g_mock_ticks = 24000000ULL;
static uint64_t g_mock_hz = 24000000ULL;
uint64_t mach_absolute_time(void) { return g_mock_ticks; }
void absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *result) {
    if (result) *result = (abstime * 1000000000ULL) / g_mock_hz;
}

static unsigned g_checks = 0;
static unsigned g_fails = 0;
#define CHECK(cond, msg) do { \
    g_checks++; \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
        g_fails++; \
    } \
} while (0)

static int contains_bytes(const uint8_t *hay, size_t hlen, const uint8_t *needle, size_t nlen) {
    if (!hay || !needle || nlen == 0 || hlen < nlen) return 0;
    for (size_t i = 0; i <= hlen - nlen; ++i) {
        if (memcmp(hay + i, needle, nlen) == 0) return 1;
    }
    return 0;
}

static uint32_t f32_bits(float v) {
    uint32_t u = 0;
    memcpy(&u, &v, sizeof u);
    return u;
}

static void test_protobuf_and_qsh_position(void) {
    uint8_t buf[128];
    SpbOut o;
    spb_out(&o, buf, sizeof buf);
    spb_put_varint(&o, 1, 1700000000ULL);
    /* sint32 zigzag: +37123456 -> (v << 1), -122456789 -> ((uint32_t)(-v) << 1) - 1 */
    const int32_t lat = 37123456;
    const int32_t lon = -122456789;
    const uint32_t zlat = ((uint32_t)lat << 1) ^ (uint32_t)(lat >> 31);
    const uint32_t zlon = ((uint32_t)lon << 1) ^ (uint32_t)(lon >> 31);
    spb_put_varint(&o, 2, zlat);
    spb_put_varint(&o, 3, zlon);
    spb_put_fixed32(&o, 4, f32_bits(12.5f));
    const uint32_t len = spb_done(&o);
    CHECK(len > 0 && !o.overflow, "protobuf encode succeeds");

    QshPosition pos = {0};
    CHECK(qsh_position_decode(buf, len, &pos) == 0, "qsh_position_decode succeeds");
    CHECK(pos.utc == 1700000000ULL && pos.lat == lat && pos.lon == lon, "qsh_position zigzag lat/lon & utc match");
    CHECK(pos.values[0] == f32_bits(12.5f), "qsh_position fixed32 value matches");
}

static void test_ssc_qmi_and_events(void) {
    /* 1. Build SUID lookup request wrapped in client request + QMI 0x20. */
    uint8_t suid_req[64], client_req[128], qmi_req[160];
    const uint32_t s_len = ssc_build_suid_req(suid_req, sizeof suid_req, "proximity", 0, 1);
    CHECK(s_len > 0, "ssc_build_suid_req succeeds");
    const uint32_t c_len = ssc_build_request(client_req, sizeof client_req, &ssc_suid_lookup,
                                             SSC_MSG_SUID_REQ, SSC_DELIVERY_NO_WAKEUP, suid_req, s_len, -1);
    CHECK(c_len > 0, "ssc_build_request succeeds");
    const uint32_t q_len = ssc_build_qmi_request(qmi_req, sizeof qmi_req, 7u, client_req, c_len, -1);
    CHECK(q_len > SSC_QMI_HEADER, "ssc_build_qmi_request succeeds");

    SscQmi qm = {0};
    CHECK(ssc_qmi_parse(qmi_req, q_len, &qm) == 0, "ssc_qmi_parse succeeds");
    CHECK(qm.type == SSC_QMI_REQUEST && qm.transaction == 7u && qm.message == SSC_QMI_REQ, "QMI header decoded");

    /* 2. Encode & parse sns_client_event_msg carrying a proximity NEAR event and an accel sensor event. */
    uint8_t prox_pl[32];
    SpbOut po;
    spb_out(&po, prox_pl, sizeof prox_pl);
    spb_put_varint(&po, 1, SSC_PROXIMITY_NEAR);
    spb_put_varint(&po, 2, 420u);
    spb_put_varint(&po, 3, 3u);
    const uint32_t prox_len = spb_done(&po);

    uint8_t acc_pl[48];
    SpbOut ao;
    spb_out(&ao, acc_pl, sizeof acc_pl);
    spb_put_fixed32(&ao, 1, f32_bits(0.0f));
    spb_put_fixed32(&ao, 1, f32_bits(0.0f));
    spb_put_fixed32(&ao, 1, f32_bits(9.80665f));
    spb_put_varint(&ao, 2, 3u);
    const uint32_t acc_len = spb_done(&ao);

    uint8_t ev_msg[192];
    SpbOut eo;
    spb_out(&eo, ev_msg, sizeof ev_msg);
    uint32_t m_suid = spb_open(&eo, 1);
    spb_put_fixed64(&eo, 1, 0x1122334455667788ULL);
    spb_put_fixed64(&eo, 2, 0x8877665544332211ULL);
    spb_close(&eo, m_suid);
    uint32_t m_ev1 = spb_open(&eo, 2);
    spb_put_fixed32(&eo, 1, SSC_MSG_PROXIMITY_EVENT);
    spb_put_fixed64(&eo, 2, 19200000ULL);
    spb_put_bytes(&eo, 3, prox_pl, prox_len);
    spb_close(&eo, m_ev1);
    uint32_t m_ev2 = spb_open(&eo, 2);
    spb_put_fixed32(&eo, 1, SSC_MSG_SENSOR_EVENT);
    spb_put_fixed64(&eo, 2, 19201000ULL);
    spb_put_bytes(&eo, 3, acc_pl, acc_len);
    spb_close(&eo, m_ev2);
    const uint32_t ev_len = spb_done(&eo);
    CHECK(ev_len > 0, "sns_client_event_msg encoded");

    SscEvents evs;
    SscEvent ev;
    CHECK(ssc_events_open(&evs, ev_msg, ev_len) == 0 && evs.has_suid, "ssc_events_open parses SUID");
    CHECK(evs.suid.low == 0x1122334455667788ULL && evs.suid.high == 0x8877665544332211ULL, "SUID 128-bit value matches");

    CHECK(ssc_events_next(&evs, &ev) == 1 && ev.msg_id == SSC_MSG_PROXIMITY_EVENT, "first event is proximity");
    SscProximityEvent pe = {0};
    CHECK(ssc_parse_proximity_event(ev.payload, ev.length, &pe) == 0, "ssc_parse_proximity_event succeeds");
    CHECK(pe.type == SSC_PROXIMITY_NEAR && pe.raw_adc == 420u && pe.status == 3, "proximity event fields match");

    CHECK(ssc_events_next(&evs, &ev) == 1 && ev.msg_id == SSC_MSG_SENSOR_EVENT, "second event is sensor data");
    SscSensorEvent se = {0};
    CHECK(ssc_parse_sensor_event(ev.payload, ev.length, &se) == 0 && se.count == 3u, "ssc_parse_sensor_event 3-axis");
    const int32_t z_q16 = sfx_accel_ios(se.data[2]);
    CHECK(z_q16 <= -65530 && z_q16 >= -65542, "+1g m/s^2 converts to -1.0g in iOS Q16");

    CHECK(ssc_events_next(&evs, &ev) == 0, "end of events reached cleanly");
}

static void test_fixed_and_orientation(void) {
    CHECK(sfx_lux(f32_bits(250.4f), 1000u) == 250u, "sfx_lux 250.4 -> 250");
    CHECK(sfx_pressure_kpa(f32_bits(1013.25f)) > 101 * 65536 && sfx_pressure_kpa(f32_bits(1013.25f)) < 102 * 65536,
          "sfx_pressure_kpa 1013.25 hPa -> ~101.325 kPa Q16");

    SfxAxes a, g, m;
    sfx_axes_identity(&a); sfx_axes_identity(&g); sfx_axes_identity(&m);
    CHECK(sfx_axes_parse("a-y+x+z,g+x-z+y", &a, &g, &m) == 0, "sfx_axes_parse valid map");
    const int32_t in[3] = {100, 200, 300};
    int32_t out[3] = {0};
    sfx_axes_apply(&a, in, out);
    CHECK(out[0] == -200 && out[1] == 100 && out[2] == 300, "sfx_axes_apply remaps axes correctly");

    SnoState st;
    sno_init(&st);
    CHECK(sno_update(&st, 0, -65536, 0, 1000u) == -1, "portrait candidate starts holding");
    CHECK(sno_update(&st, 0, -65536, 0, 1260u) == SNO_PORTRAIT, "portrait commits after SNO_HOLD_MS");
    CHECK(sno_update(&st, -65536, 0, 0, 1500u) == -1, "landscape-left candidate starts");
    CHECK(sno_update(&st, -65536, 0, 0, 1760u) == SNO_LANDSCAPE_LEFT, "landscape-left commits after hold");
}

static void put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static void put_le64(uint8_t *p, uint64_t v) {
    put_le32(p, (uint32_t)v); put_le32(p + 4, (uint32_t)(v >> 32));
}

static void test_sensor_pack(void) {
    /* Build minimal valid SSCPACK1 with 2 sorted entries: "/vendor" (dir) and "/vendor/a.json" (file "ok"). */
    const char n0[] = "/vendor";
    const char n1[] = "/vendor/a.json";
    const uint32_t names_len = (uint32_t)(sizeof(n0) + sizeof(n1));
    const uint32_t data_start = SSP_HEADER + 2u * SSP_ENTRY + names_len;
    const uint64_t total = data_start + 2u;
    uint8_t pack[256];
    memset(pack, 0, sizeof pack);

    uint8_t *body = pack + SSP_HEADER;
    /* Entry 0: /vendor (dir) */
    put_le64(body + 0, 0);
    put_le64(body + 8, 0);
    put_le32(body + 16, 0);
    put_le32(body + 20, SSP_DIRECTORY);
    /* Entry 1: /vendor/a.json (file, 2 bytes) */
    put_le64(body + 24, data_start);
    put_le64(body + 32, 2);
    put_le32(body + 40, (uint32_t)sizeof(n0));
    put_le32(body + 44, 0);
    memcpy(body + 48, n0, sizeof n0);
    memcpy(body + 48 + sizeof n0, n1, sizeof n1);
    pack[data_start] = 'o';
    pack[data_start + 1] = 'k';

    const uint32_t body_len = 2u * SSP_ENTRY + names_len;
    uint32_t sum = 0;
    for (uint32_t i = 0; i < body_len; ++i) sum += body[i];
    memcpy(pack, "SSCPACK1", 8);
    put_le32(pack + 8, 2u);
    put_le32(pack + 12, names_len);
    put_le64(pack + 16, total);
    put_le32(pack + 24, sum);

    SspHeader h;
    SspPack p;
    CHECK(ssp_header(pack, (uint32_t)total, &h) == 0 && h.count == 2u, "ssp_header parses SSCPACK1");
    CHECK(ssp_open(&p, &h, body) == 0, "ssp_open validates checksum & sorted table");
    char canon[64];
    CHECK(ssp_path("/system/vendor/./a.json", 23u, canon, sizeof canon) > 0 && strcmp(canon, "/vendor/a.json") == 0,
          "ssp_path normalizes /system/vendor alias");
    const int idx = ssp_find(&p, canon);
    CHECK(idx == 1, "ssp_find locates /vendor/a.json");
    SspEntry e;
    ssp_entry(&p, (uint32_t)idx, &e);
    CHECK(e.size == 2u && e.offset == data_start && e.flags == 0u, "ssp_entry returns exact file slice");
}

typedef struct {
    uint8_t last[32];
    uint32_t last_len;
    unsigned calls;
} MockHidSink;

static void mock_hid_sink(void *ctx, const uint8_t *report, uint32_t length) {
    MockHidSink *s = (MockHidSink *)ctx;
    s->calls++;
    s->last_len = length < sizeof(s->last) ? length : (uint32_t)sizeof(s->last);
    memcpy(s->last, report, s->last_len);
}

static uint32_t g_als_direct_mlux = 0;
static void mock_als_direct_sink(uint32_t mlux) { g_als_direct_mlux = mlux; }

static void test_hid_proximity_als_and_dispatch(void) {
    /* 1. Verify proximity HID kind & XML personality contain Built-In=true, Placement=1, AND NeedsHostState=false. */
    const SnsHidKind *pk = sns_hid_kind(PaganiSensorProximity);
    CHECK(pk != NULL && pk->page == 0xff00u && pk->usage == 0x08u && pk->placement == 1u && pk->needs_host_state_false == 1u,
          "proximity SnsHidKind carries 0xff00/0x08, Placement=1, NeedsHostState=false");

    char xml[4096];
    const uint32_t xlen = sns_hid_personalities(1u << PaganiSensorProximity, xml, sizeof xml);
    CHECK(xlen > 0, "proximity personality XML generated");
    CHECK(strstr(xml, "<key>Built-In</key><true/>") != NULL, "proximity personality stamps Built-In=true");
    CHECK(strstr(xml, "<key>Placement</key><integer>1</integer>") != NULL, "proximity personality stamps Placement=1");
    CHECK(strstr(xml, "<key>NeedsHostState</key><false/>") != NULL, "proximity personality stamps NeedsHostState=false");
    CHECK(strstr(xml, "<key>PrimaryUsagePage</key><integer>65280</integer>") != NULL &&
          strstr(xml, "<key>PrimaryUsage</key><integer>8</integer>") != NULL,
          "proximity personality stamps PrimaryUsagePage 0xff00 / PrimaryUsage 8");

    /* 2. Verify proximity HID descriptors contain BOTH 0xff00/0x08 AND Consumer 0x0c/0x0109. */
    static const uint8_t kAppleProxUsage[] = { 0x06, 0x00, 0xff, 0x09, 0x08 };
    static const uint8_t kConsumerProxUsage[] = { 0x05, 0x0c, 0x0a, 0x09, 0x01 };
    uint32_t dlen32 = 0;
    const uint8_t *sd = sns_hid_descriptor(PaganiSensorProximity, &dlen32);
    CHECK(contains_bytes(sd, dlen32, kAppleProxUsage, sizeof kAppleProxUsage) &&
          contains_bytes(sd, dlen32, kConsumerProxUsage, sizeof kConsumerProxUsage),
          "SensorsHid proximity descriptor contains 0xff00/0x08 + 0x0c/0x0109");

    size_t flen = 0;
    const uint8_t *fd = fuxi_sensor_descriptor(FUXI_SENSOR_PROXIMITY, &flen);
    CHECK(contains_bytes(fd, flen, kAppleProxUsage, sizeof kAppleProxUsage) &&
          contains_bytes(fd, flen, kConsumerProxUsage, sizeof kConsumerProxUsage),
          "FuxiSensorsHidLog proximity descriptor contains 0xff00/0x08 + 0x0c/0x0109");

    /* 3. Verify proximity report packing & qcom_qsh_proximity_state() near/far transitions. */
    MockHidSink proxSink = {0};
    fuxi_sensor_hid_set_sink(FUXI_SENSOR_PROXIMITY, mock_hid_sink, &proxSink);
    qcom_qsh_proximity_set_state(0);
    CHECK(qcom_qsh_proximity_state() == 0, "initial proximity state is far (0)");

    fuxi_sensors_hid_dispatch_sample(FUXI_SENSOR_PROXIMITY, 1000u, 1, 512, 0);
    CHECK(qcom_qsh_proximity_state() == 1, "qcom_qsh_proximity_state() becomes 1 (near)");
    CHECK(proxSink.calls == 1u && proxSink.last_len == 2u && proxSink.last[0] == 1u && proxSink.last[1] == 0xffu,
          "proximity near report packed as [0x01, 0xff]");

    fuxi_sensors_hid_dispatch_sample(FUXI_SENSOR_PROXIMITY, 2000u, 0, 12, 0);
    CHECK(qcom_qsh_proximity_state() == 0, "qcom_qsh_proximity_state() returns to 0 (far)");
    CHECK(proxSink.calls == 2u && proxSink.last_len == 2u && proxSink.last[0] == 1u && proxSink.last[1] == 0x00u,
          "proximity far report packed as [0x01, 0x00]");

    SnsSample ps = { .kind = PaganiSensorProximity, .timestamp = 1000u, .value = {1, 512, 0} };
    SnsHidEvent pe = {0};
    CHECK(sns_hid_event(&ps, 1u, &pe) == 0 && pe.type == SNS_HID_EVENT_PROXIMITY && pe.mask == SNS_HID_PROXIMITY_NEAR,
          "sns_hid_event maps near proximity to mask 0x40");

    /* 4. Verify ALS (0xff00/0x04) descriptor, report packing, qcom_qsh_als_lux(), and direct ALS sink. */
    static const uint8_t kAppleAlsUsage[] = { 0x06, 0x00, 0xff, 0x09, 0x04 };
    const uint8_t *ad = fuxi_sensor_descriptor(FUXI_SENSOR_LIGHT, &flen);
    CHECK(contains_bytes(ad, flen, kAppleAlsUsage, sizeof kAppleAlsUsage), "ALS descriptor carries 0xff00/0x04");
    MockHidSink alsSink = {0};
    fuxi_sensor_hid_set_sink(FUXI_SENSOR_LIGHT, mock_hid_sink, &alsSink);
    qcom_qsh_als_set_direct_sink(mock_als_direct_sink);
    fuxi_sensors_hid_dispatch_sample(FUXI_SENSOR_LIGHT, 3000u, 345, 0, 0);
    CHECK(qcom_qsh_als_lux() == 345u && g_als_direct_mlux == 345000u, "ALS lux & direct mlux sink updated");
    const uint32_t packed_lux = (uint32_t)alsSink.last[1] | ((uint32_t)alsSink.last[2] << 8) |
                                ((uint32_t)alsSink.last[3] << 16) | ((uint32_t)alsSink.last[4] << 24);
    CHECK(alsSink.last_len == 5u && alsSink.last[0] == 1u && packed_lux == 345u, "ALS 5-byte lux HID report packed");
    qcom_qsh_als_set_direct_sink(NULL);

    /* 5. Verify Accel Q16 -> 1e-4 report packing & Orientation report + replay. */
    MockHidSink accSink = {0};
    fuxi_sensor_hid_set_sink(FUXI_SENSOR_ACCEL, mock_hid_sink, &accSink);
    fuxi_sensors_hid_dispatch_sample(FUXI_SENSOR_ACCEL, 4000u, 0, -65536, 0);
    CHECK(accSink.last_len == 13u && accSink.last[0] == 1u, "accel 13-byte HID report packed");
    int32_t ay = 0;
    memcpy(&ay, accSink.last + 5, 4);
    CHECK(ay == -10000, "accel -1.0g Q16 packs as -10000 (1e-4 g)");

    MockHidSink orientSink = {0};
    g_mock_hz = 24000000ULL;
    g_mock_ticks = 48000000ULL; /* exactly 2.000000 seconds = 2,000,000 us at 24 MHz */
    fuxi_sensor_hid_set_sink(FUXI_SENSOR_ORIENT, mock_hid_sink, &orientSink);
    fuxi_sensors_hid_orientation(SNO_PORTRAIT);
    CHECK(orientSink.last_len == 10u && orientSink.last[0] == 1u && orientSink.last[1] == (1u << SNO_PORTRAIT),
          "orientation 10-byte HID report with timestamp packed");
    uint64_t orient_us = 0;
    for (unsigned b = 0; b < 8; ++b) orient_us |= (uint64_t)orientSink.last[2 + b] << (8 * b);
    CHECK(orient_us == 2000000ULL, "orient_stamp computes exact microseconds at 24 MHz timebase");
    uint8_t last_o[9] = {0};
    CHECK(fuxi_sensors_hid_orientation_last(last_o) == 1 && last_o[0] == SNO_PORTRAIT,
          "orientation last-reply buffer returns current state");

    size_t dmlen = 0;
    const uint8_t *dmd = fuxi_sensor_descriptor(FUXI_SENSOR_DEVMOTION, &dmlen);
    CHECK(dmd != NULL && dmlen > 0, "FUXI_SENSOR_DEVMOTION descriptor is non-NULL");

    uint32_t cmd = 0;
    CHECK(sns_hid_spu_method(SNS_HID_SPU_OPEN, 0, 0, NULL) == 0 &&
          sns_hid_spu_method(SNS_HID_SPU_COMMAND, 1, 0x42u, &cmd) == 0 && cmd == 0x42u &&
          sns_hid_spu_method(7u, 0, 0, NULL) == -1,
          "SPU 'ashd' user client only allows selectors 4..6 (no userspace daemon selector 7)");

    fuxi_sensor_hid_set_sink(FUXI_SENSOR_PROXIMITY, NULL, NULL);
    fuxi_sensor_hid_set_sink(FUXI_SENSOR_LIGHT, NULL, NULL);
    fuxi_sensor_hid_set_sink(FUXI_SENSOR_ACCEL, NULL, NULL);
    fuxi_sensor_hid_set_sink(FUXI_SENSOR_ORIENT, NULL, NULL);
}

typedef struct {
    SsrCore *core;
    uint8_t *arena;
    uint32_t pending_handle;
    uint32_t pending_sc;
    uint32_t pending_len;
    int has_call;
    int inject_stray_before;
    int inject_stray_after;
    int32_t last_result;
    uint32_t last_out_len;
    uint8_t last_out[4096];
    void *allocs[8];
    unsigned alloc_count;
} MockRpcDsp;

static uint32_t rpc_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rpc_le64(const uint8_t *p) {
    return (uint64_t)rpc_le32(p) | ((uint64_t)rpc_le32(p + 4) << 32);
}
static void rpc_put32(uint8_t *p, uint32_t v) {
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(v >> (8 * i));
}

static uint64_t mock_rpc_now_ms(void *ctx) { (void)ctx; return 1000ULL; }
static void mock_rpc_wait(void *ctx, uint32_t ms) { (void)ctx; (void)ms; }
static void mock_rpc_trace(void *ctx, const char *line) { (void)ctx; (void)line; }
static void mock_rpc_publish(void *ctx) { (void)ctx; }
static int mock_rpc_prepare(void *ctx) { (void)ctx; return 0; }
static int mock_rpc_pack_size(void *ctx, uint64_t *size) { (void)ctx; (void)size; return SsrPackAbsent; }
static int mock_rpc_pack_read(void *ctx, uint64_t off, void *to, uint32_t len) { (void)ctx; (void)off; (void)to; (void)len; return -1; }
static void *mock_rpc_alloc(void *ctx, uint32_t bytes) {
    MockRpcDsp *d = (MockRpcDsp *)ctx;
    void *p = calloc(1, bytes);
    if (p && d->alloc_count < 8) d->allocs[d->alloc_count++] = p;
    return p;
}

static int mock_rpc_send(void *ctx, const uint8_t *msg, uint32_t len) {
    MockRpcDsp *d = (MockRpcDsp *)ctx;
    if (len < 40) return -1;
    const uint64_t call_ctx = rpc_le64(msg + 8);
    const uint32_t handle = rpc_le32(msg + 16);
    const uint32_t sc = rpc_le32(msg + 20);
    const uint32_t method = (sc >> 24) & 0x1fu;
    if (handle == 0 && method == 0) {
        /* remotectl open */
        rpc_put32(d->arena + 0x800, 99u);
        rpc_put32(d->arena + 0x804, 0u);
    } else if (handle == 3 && method == 4) {
        /* listener next2: capture previous response, inject next call */
        d->last_result = (int32_t)rpc_le32(d->arena + 0x404);
        d->last_out_len = rpc_le32(d->arena + 0x408);
        if (d->last_out_len && d->last_out_len <= sizeof d->last_out) {
            memcpy(d->last_out, d->arena + 0x10000, d->last_out_len);
        }
        if (d->has_call) {
            rpc_put32(d->arena + 0x800, 0x1234u);
            rpc_put32(d->arena + 0x804, d->pending_handle);
            rpc_put32(d->arena + 0x808, d->pending_sc);
            rpc_put32(d->arena + 0x80c, d->pending_len);
            d->has_call = 0;
        } else {
            uint8_t rsp[12];
            for (unsigned i = 0; i < 8; ++i) rsp[i] = (uint8_t)(call_ctx >> (8 * i));
            rpc_put32(rsp + 8, SSR_EINTERRUPTED);
            ssr_core_receive(d->core, rsp, sizeof rsp);
            return 0;
        }
    }
    uint8_t rsp[12];
    if (d->inject_stray_before) {
        const uint64_t stray_ctx = 0xdead0000ULL | SSR_PD_SENSORS;
        for (unsigned i = 0; i < 8; ++i) rsp[i] = (uint8_t)(stray_ctx >> (8 * i));
        rpc_put32(rsp + 8, 77u);
        ssr_core_receive(d->core, rsp, sizeof rsp);
        d->inject_stray_before = 0;
    }
    for (unsigned i = 0; i < 8; ++i) rsp[i] = (uint8_t)(call_ctx >> (8 * i));
    rpc_put32(rsp + 8, 0u);
    ssr_core_receive(d->core, rsp, sizeof rsp);
    if (d->inject_stray_after) {
        const uint64_t stray_ctx = 0xbeef0000ULL | SSR_PD_SENSORS;
        for (unsigned i = 0; i < 8; ++i) rsp[i] = (uint8_t)(stray_ctx >> (8 * i));
        rpc_put32(rsp + 8, 88u);
        ssr_core_receive(d->core, rsp, sizeof rsp);
        d->inject_stray_after = 0;
    }
    return 0;
}

static uint32_t pack_std_call(uint8_t *blob, const uint8_t *const *in_b, const uint32_t *in_n, unsigned in_c,
                              const uint32_t *out_n, unsigned out_c) {
    uint32_t at = 0;
    for (unsigned i = 0; i < in_c; ++i) {
        rpc_put32(blob + at, in_n[i]);
        at += 4;
        if (in_n[i]) {
            at = (at + 7u) & ~7u;
            memcpy(blob + at, in_b[i], in_n[i]);
            at += in_n[i];
        }
    }
    for (unsigned i = 0; i < out_c; ++i) {
        rpc_put32(blob + at, out_n[i]);
        at += 4;
    }
    return at;
}

static int32_t invoke_std(MockRpcDsp *d, uint32_t sc, uint32_t in_len) {
    d->pending_handle = 1u; /* kLocalStd */
    d->pending_sc = sc;
    d->pending_len = in_len;
    d->has_call = 1;
    ssr_core_step(d->core); /* dispatches call, computes c->result */
    d->has_call = 0;
    ssr_core_step(d->core); /* returns previous result via next2 */
    return d->last_result;
}

static void test_sensors_rpc_defaults_and_reconnect(void) {
    uint8_t *arena = (uint8_t *)calloc(1, SSR_CALL_BYTES);
    uint8_t *bounce = (uint8_t *)calloc(1, SSR_BOUNCE);
    SsrCore *core = (SsrCore *)calloc(1, sizeof(SsrCore));
    CHECK(arena && bounce && core, "allocated SensorsRpc test buffers");
    MockRpcDsp dsp = {0};
    dsp.core = core;
    dsp.arena = arena;

    const SsrOps ops = {
        &dsp, mock_rpc_now_ms, mock_rpc_send, mock_rpc_wait, mock_rpc_trace,
        mock_rpc_publish, mock_rpc_prepare, mock_rpc_pack_size, mock_rpc_pack_read, mock_rpc_alloc, NULL, NULL
    };
    const SsrConfig cfg = { arena, 0xd0800000ULL, SSR_CALL_BYTES, bounce, 4242u, 4u, 1u };
    ssr_core_init(core, &ops, &cfg);
    ssr_core_channel(core, 1);
    for (int i = 0; i < 8 && core->status.stage != SsrStListen; ++i) ssr_core_step(core);
    CHECK(core->status.stage == SsrStListen, "SensorsRpc reached PhaseServe (SsrStListen)");

    /* 1. stat(/mnt/vendor/persist/sensors/registry/registry) must succeed as directory (040755). */
    const char reg_dir[] = "/mnt/vendor/persist/sensors/registry/registry";
    uint8_t m31[4]; rpc_put32(m31, 31u);
    const uint8_t *stat_in[2] = { m31, (const uint8_t *)reg_dir };
    const uint32_t stat_in_n[2] = { 4u, (uint32_t)sizeof reg_dir };
    const uint32_t stat_out_n[1] = { 96u };
    uint32_t plen = pack_std_call(arena + 0x1000, stat_in, stat_in_n, 2, stat_out_n, 1);
    CHECK(invoke_std(&dsp, (31u << 24) | (2u << 16) | (1u << 8), plen) == SSR_OK,
          "stat(/mnt/vendor/persist/sensors/registry/registry) succeeds on seeded overlay");
    /* out[0] starts after 4-byte len padded to 8-byte boundary -> offset 8 */
    CHECK(rpc_le32(dsp.last_out + 8 + 24) == 040755u, "persist registry dir has mode 040755");

    /* 2. fopen(/sys/devices/soc0/hw_platform, "r") succeeds on seeded soc0 fallback. */
    const char soc_p[] = "/sys/devices/soc0/hw_platform";
    const char mode_r[] = "r";
    uint8_t zero4[4] = {0};
    const uint8_t *open_in[3] = { zero4, (const uint8_t *)soc_p, (const uint8_t *)mode_r };
    const uint32_t open_in_n[3] = { 4u, (uint32_t)sizeof soc_p, (uint32_t)sizeof mode_r };
    const uint32_t open_out_n[1] = { 4u };
    plen = pack_std_call(arena + 0x1000, open_in, open_in_n, 3, open_out_n, 1);
    CHECK(invoke_std(&dsp, (0u << 24) | (3u << 16) | (1u << 8), plen) == SSR_OK,
          "fopen(/sys/devices/soc0/hw_platform, r) succeeds");

    /* 3. Create & write a registry file in /mnt/vendor/persist/sensors/registry/registry/test_reg. */
    const char reg_file[] = "/mnt/vendor/persist/sensors/registry/registry/test_reg";
    const char mode_w[] = "w";
    const uint8_t *wopen_in[3] = { zero4, (const uint8_t *)reg_file, (const uint8_t *)mode_w };
    const uint32_t wopen_in_n[3] = { 4u, (uint32_t)sizeof reg_file, (uint32_t)sizeof mode_w };
    plen = pack_std_call(arena + 0x1000, wopen_in, wopen_in_n, 3, open_out_n, 1);
    CHECK(invoke_std(&dsp, (0u << 24) | (3u << 16) | (1u << 8), plen) == SSR_OK,
          "fopen(..., w) creates registry file inside seeded overlay");

    /* 4. Simulate GLINK channel drop & reconnect (forget_session): seeded defaults MUST survive! */
    ssr_core_channel(core, 0);
    ssr_core_step(core);
    ssr_core_channel(core, 1);
    for (int i = 0; i < 8 && core->status.stage != SsrStListen; ++i) ssr_core_step(core);
    CHECK(core->status.stage == SsrStListen, "SensorsRpc re-attached after GLINK channel bounce");

    plen = pack_std_call(arena + 0x1000, stat_in, stat_in_n, 2, stat_out_n, 1);
    CHECK(invoke_std(&dsp, (31u << 24) | (2u << 16) | (1u << 8), plen) == SSR_OK,
          "persist registry dir remains seeded after forget_session() channel reconnect");
    plen = pack_std_call(arena + 0x1000, open_in, open_in_n, 3, open_out_n, 1);
    CHECK(invoke_std(&dsp, (0u << 24) | (3u << 16) | (1u << 8), plen) == SSR_OK,
          "soc0 hw_platform remains seeded after forget_session() channel reconnect");

    /* 5. Lock-free SPSC rx_ring: back-to-back stray + real responses in BOTH orders must never overwrite or drop. */
    const uint32_t stray_before = core->stray;
    dsp.inject_stray_before = 1;
    dsp.inject_stray_after = 1;
    plen = pack_std_call(arena + 0x1000, stat_in, stat_in_n, 2, stat_out_n, 1);
    CHECK(invoke_std(&dsp, (31u << 24) | (2u << 16) | (1u << 8), plen) == SSR_OK,
          "lock-free SPSC rx_ring delivers matching response despite stray before and after");
    CHECK(core->stray >= stray_before + 2u && core->rx_dropped == 0u,
          "stray responses counted and drained cleanly with zero drops");

    /* 6. SPSC rx_ring wrap-around across > SSR_RX_SLOTS consecutive calls. */
    int wrap_ok = 1;
    for (unsigned iter = 0; iter < SSR_RX_SLOTS + 8u; ++iter) {
        plen = pack_std_call(arena + 0x1000, stat_in, stat_in_n, 2, stat_out_n, 1);
        if (invoke_std(&dsp, (31u << 24) | (2u << 16) | (1u << 8), plen) != SSR_OK) {
            wrap_ok = 0;
            break;
        }
    }
    CHECK(wrap_ok && core->rx_dropped == 0u, "SPSC rx_ring wraps cleanly past SSR_RX_SLOTS with zero drops");

    for (unsigned i = 0; i < dsp.alloc_count; ++i) free(dsp.allocs[i]);
    free(core);
    free(bounce);
    free(arena);
}

static void test_raise_to_wake_and_pocket_rejection(void) {
    FuxiRaiseToWake rtw;
    fuxi_rtw_init(&rtw);

    /* Display sleeps at t=1000 ms (grace until 1800 ms). */
    fuxi_rtw_set_display(&rtw, 0, 1000u);
    CHECK(fuxi_rtw_on_accel(&rtw, 0, 0, -65536, 1200u) == 0, "ignored during 800 ms lock grace");

    /* Arm by holding flat on desk (z = -1g) for >= 240 ms after grace. */
    CHECK(fuxi_rtw_on_accel(&rtw, 0, 0, -65536, 2000u) == 0, "rest begins at 2000 ms");
    CHECK(fuxi_rtw_on_accel(&rtw, 0, 0, -65536, 2250u) == 0 && rtw.state == FUXI_RTW_ARMED, "armed after 250 ms rest");

    /* Scenario A: Lift in pocket (proximity NEAR) -> MUST BE REJECTED! */
    fuxi_rtw_set_proximity(&rtw, 1);
    CHECK(fuxi_rtw_on_accel(&rtw, 0, -46000, -46000, 2300u) == 0 && rtw.state == FUXI_RTW_LIFTING, "lift begins");
    CHECK(fuxi_rtw_on_accel(&rtw, 0, -46000, -46000, 2350u) == 0, "holding view pose (50 ms < 80 ms)");
    CHECK(fuxi_rtw_on_accel(&rtw, 0, -46000, -46000, 2400u) == 0, "pocket rejection blocks wake when prox_near=1");
    CHECK(rtw.wake_pulses == 0u && rtw.pocket_rejects == 1u && rtw.state == FUXI_RTW_WAIT_REST,
          "pocket_rejects incremented and state reset to WAIT_REST");

    /* Scenario B: Proximity FAR -> re-arm at rest, lift to viewing pose -> WAKES cleanly! */
    fuxi_rtw_set_proximity(&rtw, 0);
    CHECK(fuxi_rtw_on_accel(&rtw, 0, 0, -65536, 3000u) == 0, "rest begins at 3000 ms");
    CHECK(fuxi_rtw_on_accel(&rtw, 0, 0, -65536, 3260u) == 0 && rtw.state == FUXI_RTW_ARMED, "re-armed");
    CHECK(fuxi_rtw_on_accel(&rtw, 0, -46000, -46000, 3300u) == 0, "lifting");
    CHECK(fuxi_rtw_on_accel(&rtw, 0, -46000, -46000, 3400u) == 1, "clean lift-to-view wakes when prox_near=0");
    CHECK(rtw.wake_pulses == 1u && rtw.state == FUXI_RTW_DISARMED, "wake pulse counted and disarmed until next sleep");

    /* Scenario C: Free-fall / shock rejected. */
    fuxi_rtw_set_display(&rtw, 0, 6000u);
    CHECK(fuxi_rtw_on_accel(&rtw, 0, 0, -65536, 7000u) == 0, "rest start");
    CHECK(fuxi_rtw_on_accel(&rtw, 0, 0, -65536, 7300u) == 0 && rtw.state == FUXI_RTW_ARMED, "armed");
    CHECK(fuxi_rtw_on_accel(&rtw, 0, -200000, 0, 7350u) == 0 && rtw.wake_pulses == 1u, "hard shock (>1.5g) ignored");
}

static void test_gyro_q16_conversion_and_axes(void) {
    /* Pure-integer IEEE-754 float32 -> Q16.16 rad/s verification (zero float in kernel code). */
    CHECK(sfx_fixed(f32_bits(0.0f)) == 0, "sfx_fixed(0.0) == 0");
    CHECK(sfx_fixed(f32_bits(1.0f)) == 65536, "sfx_fixed(+1.0 rad/s) == +65536");
    CHECK(sfx_fixed(f32_bits(-1.0f)) == -65536, "sfx_fixed(-1.0 rad/s) == -65536");
    CHECK(sfx_fixed(f32_bits(0.5f)) == 32768, "sfx_fixed(+0.5 rad/s) == +32768");
    CHECK(sfx_fixed(f32_bits(-0.25f)) == -16384, "sfx_fixed(-0.25 rad/s) == -16384");
    const int32_t pi_q16 = sfx_fixed(f32_bits(3.1415927f));
    CHECK(pi_q16 >= 205886 && pi_q16 <= 205888, "sfx_fixed(+pi rad/s) == 205887 (+/-1 LSB)");
    const int32_t npi_q16 = sfx_fixed(f32_bits(-3.1415927f));
    CHECK(npi_q16 == -pi_q16, "sfx_fixed(-pi rad/s) exact mirror");
    /* BMI26x full-scale +/-2000 deg/s = +/-34.906585 rad/s -> +/-2287638 Q16. */
    const int32_t fs_pos = sfx_fixed(f32_bits(34.906585f));
    const int32_t fs_neg = sfx_fixed(f32_bits(-34.906585f));
    CHECK(fs_pos >= 2287637 && fs_pos <= 2287639 && fs_neg == -fs_pos,
          "sfx_fixed(+/-2000 deg/s BMI26x full scale) within 1 LSB");
    CHECK(sfx_fixed(f32_bits(0.001f)) == 66, "sfx_fixed(0.001 rad/s) rounds half away from zero to 66");
    CHECK(sfx_fixed(0x7fc00000u) == 0, "sfx_fixed(NaN) == 0");
    CHECK(sfx_fixed(0x7f800000u) == 0x7fffffff, "sfx_fixed(+Inf) saturates to INT32_MAX");
    CHECK(sfx_fixed(0xff800000u) == (-0x7fffffff - 1), "sfx_fixed(-Inf) saturates to INT32_MIN");

    /* ENU identity vs remapped axes, including INT32_MIN negation saturation. */
    SfxAxes a, g, m;
    sfx_axes_identity(&a); sfx_axes_identity(&g); sfx_axes_identity(&m);
    const int32_t raw[3] = {65536, -32768, 16384};
    int32_t out[3] = {0};
    sfx_axes_apply(&g, raw, out);
    CHECK(out[0] == 65536 && out[1] == -32768 && out[2] == 16384, "gyro ENU identity preserves Q16.16 axes");
    CHECK(sfx_axes_parse("g-y+x-z", &a, &g, &m) == 0, "gyro custom axis map parses");
    sfx_axes_apply(&g, raw, out);
    CHECK(out[0] == 32768 && out[1] == 65536 && out[2] == -16384, "gyro custom axis remap applied accurately");
    const int32_t edge[3] = {0, (-0x7fffffff - 1), 0};
    sfx_axes_apply(&g, edge, out);
    CHECK(out[0] == 0x7fffffff, "gyro axis negation saturates INT32_MIN safely");
}

typedef struct {
    unsigned calls;
    QcomQshGyroSample last;
} MockGyroSink;

static void mock_gyro_sink(void *ctx, const QcomQshGyroSample *sample) {
    MockGyroSink *s = (MockGyroSink *)ctx;
    s->calls++;
    s->last = *sample;
}

static void test_gyro_ring_wraparound_window_and_sink(void) {
    CHECK(sizeof(QcomQshGyroSample) == 24u, "QcomQshGyroSample ABI size is 24 bytes");
    CHECK(QCOM_QSH_GYRO_RING_SIZE == 512u, "gyro ring size is 512 entries");

    fuxi_sensors_gyro_ring_reset();
    qcom_qsh_gyro_set_camera_sink(NULL, NULL);

    QcomQshGyroSample latest = {0};
    QcomQshGyroSample win[600];
    CHECK(qcom_qsh_gyro_sequence() == 0u, "empty gyro ring has sequence 0");
    CHECK(qcom_qsh_gyro_latest(&latest) == 0, "empty gyro ring latest() returns 0");
    CHECK(qcom_qsh_gyro_read_window(0ULL, ~0ULL, win, 600u) == 0u, "empty gyro ring read_window() returns 0");
    CHECK(qcom_qsh_gyro_read_window(100ULL, 50ULL, win, 8u) == 0u, "inverted [t_start > t_end] returns 0");
    CHECK(qcom_qsh_gyro_read_window(0ULL, ~0ULL, NULL, 8u) == 0u, "NULL out returns 0");
    CHECK(qcom_qsh_gyro_read_window(0ULL, ~0ULL, win, 0u) == 0u, "max_out=0 returns 0");

    /* Direct sink callback + status normalization (-1 -> 0, 0..3 preserved). */
    MockGyroSink sink = {0};
    qcom_qsh_gyro_set_camera_sink(mock_gyro_sink, &sink);
    fuxi_sensors_gyro_push(1000ULL, 111, -222, 333, -1);
    CHECK(sink.calls == 1u && sink.last.qtimer_ticks == 1000ULL &&
          sink.last.wx_q16 == 111 && sink.last.wy_q16 == -222 && sink.last.wz_q16 == 333 &&
          sink.last.status == 0u,
          "direct camera gyro sink invoked with exact QTimer/Q16 and status=-1 normalized to 0");

    /* Reset and push 1300 samples at exact 400 Hz (48,000 QTimer ticks = 2500 us @ 19.2 MHz) -> 2.5x wrap. */
    fuxi_sensors_gyro_ring_reset();
    sink.calls = 0u;
    const uint64_t base_ticks = 1000000000ULL;
    const uint64_t step_ticks = 48000ULL; /* 2500 us * 19.2 MHz */
    const uint32_t total = 1300u;
    for (uint32_t i = 0u; i < total; ++i) {
        fuxi_sensors_gyro_push(base_ticks + (uint64_t)i * step_ticks,
                               (int32_t)(i * 64u), -(int32_t)(i * 32u), (int32_t)(i * 16u), (int32_t)(i & 3u));
    }
    CHECK(sink.calls == total, "direct sink received all 1300 pushed gyro samples");
    CHECK(qcom_qsh_gyro_sequence() == total, "gyro ring sequence tracks 1300 pushed samples");

    CHECK(qcom_qsh_gyro_latest(&latest) == 1 &&
          latest.qtimer_ticks == base_ticks + (uint64_t)(total - 1u) * step_ticks &&
          latest.wx_q16 == (int32_t)((total - 1u) * 64u) &&
          latest.wy_q16 == -(int32_t)((total - 1u) * 32u) &&
          latest.wz_q16 == (int32_t)((total - 1u) * 16u) &&
          latest.status == ((total - 1u) & 3u),
          "qcom_qsh_gyro_latest returns exact sample #1299 after 2.5x wrap");

    /* Full scan must return exactly 512 samples (#788 .. #1299) in strict chronological order. */
    const uint32_t oldest_idx = total - QCOM_QSH_GYRO_RING_SIZE; /* 788 */
    const uint32_t n_all = qcom_qsh_gyro_read_window(0ULL, ~0ULL, win, 600u);
    CHECK(n_all == QCOM_QSH_GYRO_RING_SIZE, "full window scan after wrap returns exact 512 retained samples");
    int order_ok = 1;
    for (uint32_t i = 0u; i < n_all; ++i) {
        const uint32_t exp = oldest_idx + i;
        if (win[i].qtimer_ticks != base_ticks + (uint64_t)exp * step_ticks ||
            win[i].wx_q16 != (int32_t)(exp * 64u) ||
            win[i].wy_q16 != -(int32_t)(exp * 32u) ||
            win[i].wz_q16 != (int32_t)(exp * 16u) ||
            win[i].status != (exp & 3u)) {
            order_ok = 0;
            break;
        }
    }
    CHECK(order_ok, "512-entry wrap-around preserves exact chronological order #788..#1299");

    /* Evicted samples [0 .. #787] must not appear. */
    CHECK(qcom_qsh_gyro_read_window(base_ticks, base_ticks + (uint64_t)(oldest_idx - 1u) * step_ticks, win, 16u) == 0u,
          "evicted samples older than 512-entry window are no longer returned");

    /* Closed-interval [t_start, t_end] query: 13 samples covering a 30 ms rolling-shutter readout (#1000..#1012). */
    const uint64_t t_start = base_ticks + 1000ULL * step_ticks;
    const uint64_t t_end   = base_ticks + 1012ULL * step_ticks;
    const uint32_t n_win = qcom_qsh_gyro_read_window(t_start, t_end, win, 64u);
    CHECK(n_win == 13u && win[0].qtimer_ticks == t_start && win[12].qtimer_ticks == t_end,
          "closed-interval [t_start, t_end] query returns exact 13 boundary-inclusive samples");

    /* Exact single-point closed interval [t_k, t_k]. */
    const uint32_t n_one = qcom_qsh_gyro_read_window(t_start, t_start, win, 4u);
    CHECK(n_one == 1u && win[0].qtimer_ticks == t_start, "single-tick window [t, t] returns exact 1 sample");

    /* Tight max_out truncation (ASan guards against any out-of-bounds write). */
    QcomQshGyroSample small_out[5];
    const uint32_t n_trunc = qcom_qsh_gyro_read_window(t_start, t_end, small_out, 5u);
    CHECK(n_trunc == 5u && small_out[0].qtimer_ticks == t_start &&
          small_out[4].qtimer_ticks == base_ticks + 1004ULL * step_ticks,
          "max_out cap truncates cleanly to earliest 5 matching samples without buffer overrun");

    /* Unregister sink and confirm no further callbacks. */
    qcom_qsh_gyro_set_camera_sink(NULL, NULL);
    fuxi_sensors_gyro_push(base_ticks + (uint64_t)total * step_ticks, 1, 2, 3, 3);
    CHECK(sink.calls == total, "cleared direct camera sink is no longer invoked");
}

typedef struct {
    volatile int stop;
    uint32_t samples_to_push;
    volatile uint32_t torn_reads;
    volatile uint32_t order_errors;
    volatile uint32_t windows_checked;
    volatile uint32_t latest_checked;
} GyroStressCtx;

static void *gyro_writer_thread(void *arg) {
    GyroStressCtx *c = (GyroStressCtx *)arg;
    for (uint32_t k = 1u; k <= c->samples_to_push; ++k) {
        const uint64_t ts = 1000000ULL + (uint64_t)k * 48000ULL;
        fuxi_sensors_gyro_push(ts, (int32_t)k, -(int32_t)k, (int32_t)(k * 3u), (int32_t)(k & 3u));
    }
    __atomic_store_n(&c->stop, 1, __ATOMIC_RELEASE);
    return NULL;
}

static void *gyro_reader_thread(void *arg) {
    GyroStressCtx *c = (GyroStressCtx *)arg;
    QcomQshGyroSample buf[64];
    for (;;) {
        QcomQshGyroSample lat;
        if (qcom_qsh_gyro_latest(&lat)) {
            const uint32_t k = (uint32_t)lat.wx_q16;
            const uint64_t exp_ts = 1000000ULL + (uint64_t)k * 48000ULL;
            if (lat.qtimer_ticks != exp_ts || lat.wy_q16 != -(int32_t)k ||
                lat.wz_q16 != (int32_t)(k * 3u) || lat.status != (k & 3u)) {
                __atomic_fetch_add(&c->torn_reads, 1u, __ATOMIC_RELAXED);
            }
            __atomic_fetch_add(&c->latest_checked, 1u, __ATOMIC_RELAXED);

            const uint64_t win_start = lat.qtimer_ticks > 32ULL * 48000ULL ? lat.qtimer_ticks - 32ULL * 48000ULL : 0ULL;
            const uint32_t n = qcom_qsh_gyro_read_window(win_start, lat.qtimer_ticks, buf, 64u);
            for (uint32_t i = 0u; i < n; ++i) {
                const uint32_t sk = (uint32_t)buf[i].wx_q16;
                const uint64_t s_exp_ts = 1000000ULL + (uint64_t)sk * 48000ULL;
                if (buf[i].qtimer_ticks != s_exp_ts || buf[i].wy_q16 != -(int32_t)sk ||
                    buf[i].wz_q16 != (int32_t)(sk * 3u) || buf[i].status != (sk & 3u)) {
                    __atomic_fetch_add(&c->torn_reads, 1u, __ATOMIC_RELAXED);
                }
                if (i > 0u && buf[i].qtimer_ticks <= buf[i - 1u].qtimer_ticks) {
                    __atomic_fetch_add(&c->order_errors, 1u, __ATOMIC_RELAXED);
                }
            }
            __atomic_fetch_add(&c->windows_checked, 1u, __ATOMIC_RELAXED);
        }
        if (__atomic_load_n(&c->stop, __ATOMIC_ACQUIRE)) break;
    }
    return NULL;
}

static void test_gyro_ring_torn_read_protection(void) {
#ifdef QCOM_QSH_TEST_HOOKS
    /* 1. Deterministic torn-slot (odd seqlock) & lap-overwrite rejection. */
    fuxi_sensors_gyro_ring_reset();
    for (uint32_t i = 0u; i < 10u; ++i) {
        fuxi_sensors_gyro_push(500000ULL + (uint64_t)i * 48000ULL, (int32_t)i, -(int32_t)i, (int32_t)(i * 2u), 3);
    }
    /* Simulate writer mid-update on slot 5 (odd seq = 1) and lap-2 overwrite on slot 4 (even seq = 4 vs expected 2). */
    fuxi_sensors_gyro_test_set_slot_seq(5u, 1ull);
    fuxi_sensors_gyro_test_set_slot_seq(4u, 4ull);
    QcomQshGyroSample win[16];
    const uint32_t n = qcom_qsh_gyro_read_window(0ULL, ~0ULL, win, 16u);
    CHECK(n == 8u, "seqlock skips odd mid-write slot #5 and lap-mismatched slot #4 without hanging");
    int intact_ok = (n == 8u);
    const uint32_t expected_ids[8] = {0u, 1u, 2u, 3u, 6u, 7u, 8u, 9u};
    for (uint32_t i = 0u; intact_ok && i < 8u; ++i) {
        if ((uint32_t)win[i].wx_q16 != expected_ids[i]) intact_ok = 0;
    }
    CHECK(intact_ok, "all 8 non-torn neighboring samples remain intact and ordered");

    /* Simulate writer mid-update on latest slot #9 -> latest() returns 0 cleanly (bounded retry). */
    fuxi_sensors_gyro_test_set_slot_seq(9u, 1ull);
    QcomQshGyroSample lat;
    CHECK(qcom_qsh_gyro_latest(&lat) == 0, "qcom_qsh_gyro_latest rejects odd mid-write slot cleanly");
#endif

    /* 2. Concurrent multi-threaded producer + 2 readers stress test across 60,000 writes (~117 full wraps). */
    fuxi_sensors_gyro_ring_reset();
    GyroStressCtx ctx = { .stop = 0, .samples_to_push = 60000u };
    pthread_t writer, r1, r2;
    const int rc_r1 = pthread_create(&r1, NULL, gyro_reader_thread, &ctx);
    const int rc_r2 = pthread_create(&r2, NULL, gyro_reader_thread, &ctx);
    const int rc_w  = pthread_create(&writer, NULL, gyro_writer_thread, &ctx);
    CHECK(rc_r1 == 0 && rc_r2 == 0 && rc_w == 0,
          "spawned concurrent gyro writer + 2 lock-free reader threads");
    if (rc_w == 0) pthread_join(writer, NULL);
    else __atomic_store_n(&ctx.stop, 1, __ATOMIC_RELEASE);
    if (rc_r1 == 0) pthread_join(r1, NULL);
    if (rc_r2 == 0) pthread_join(r2, NULL);
    CHECK(ctx.torn_reads == 0u, "zero torn reads across 60,000 concurrent lock-free writes/wraps");
    CHECK(ctx.order_errors == 0u, "zero chronological ordering violations across concurrent window scans");
    CHECK(ctx.latest_checked > 0u && ctx.windows_checked > 0u, "concurrent readers executed active snapshot checks");
    CHECK(qcom_qsh_gyro_sequence() == 60000u, "final sequence matches 60,000 concurrent writes");
}

/* ---- Full SnsCore mock QSH sensor hub for camera 400 Hz vs HID 100 Hz arbitration ---- */
typedef struct {
    SnsCore *core;
    uint64_t now_ms;
    SscSuid gyro_suid;
    unsigned gyro_config_count;
    unsigned gyro_disable_count;
    uint32_t last_gyro_rate_bits;
    int last_gyro_has_batch;
    uint64_t last_gyro_batch_us;
    uint64_t last_hid_gyro_ts;
    unsigned hid_gyro_dispatched;
    /* Deferred QMI packets queued by mock_hub_send so core->ops->send never recurses into sns_core_receive. */
    struct {
        unsigned conn;
        uint8_t data[256];
        uint32_t len;
    } q[16];
    unsigned q_head, q_tail;
} MockSscHub;

static void mock_hub_enqueue(MockSscHub *h, unsigned conn, const uint8_t *data, uint32_t len) {
    const unsigned slot = h->q_head & 15u;
    h->q[slot].conn = conn;
    h->q[slot].len = len;
    memcpy(h->q[slot].data, data, len);
    h->q_head++;
}

static void mock_hub_drain(MockSscHub *h) {
    while (h->q_tail != h->q_head) {
        const unsigned slot = h->q_tail & 15u;
        h->q_tail++;
        sns_core_receive(h->core, h->q[slot].conn, 1u, 0x190u, h->q[slot].data, h->q[slot].len);
    }
}

static uint32_t build_qmi_ok_response(uint8_t *out, uint16_t txn, uint64_t client_id) {
    /* QMI header (7B) + TLV 0x02 result/error (4B -> 7B) + TLV 0x10 client_id (8B -> 11B) */
    const uint32_t tlv_len = 7u + 11u;
    out[0] = SSC_QMI_RESPONSE;
    out[1] = (uint8_t)txn; out[2] = (uint8_t)(txn >> 8);
    out[3] = (uint8_t)SSC_QMI_REQ; out[4] = (uint8_t)(SSC_QMI_REQ >> 8);
    out[5] = (uint8_t)tlv_len; out[6] = (uint8_t)(tlv_len >> 8);
    out[7] = 0x02; out[8] = 4; out[9] = 0;
    out[10] = 0; out[11] = 0; out[12] = 0; out[13] = 0;
    out[14] = 0x10; out[15] = 8; out[16] = 0;
    for (unsigned i = 0u; i < 8u; ++i) out[17u + i] = (uint8_t)(client_id >> (8u * i));
    return 7u + tlv_len;
}

static uint32_t build_qmi_indication(uint8_t *out, uint16_t txn, uint64_t client_id, const uint8_t *ev_msg, uint32_t ev_len) {
    const uint32_t tlv_len = 11u + 3u + 2u + ev_len;
    out[0] = SSC_QMI_INDICATION;
    out[1] = (uint8_t)txn; out[2] = (uint8_t)(txn >> 8);
    out[3] = (uint8_t)SSC_QMI_REPORT; out[4] = (uint8_t)(SSC_QMI_REPORT >> 8);
    out[5] = (uint8_t)tlv_len; out[6] = (uint8_t)(tlv_len >> 8);
    out[7] = 0x01; out[8] = 8; out[9] = 0;
    for (unsigned i = 0u; i < 8u; ++i) out[10u + i] = (uint8_t)(client_id >> (8u * i));
    out[18] = 0x02;
    out[19] = (uint8_t)(ev_len + 2u); out[20] = (uint8_t)((ev_len + 2u) >> 8);
    out[21] = (uint8_t)ev_len; out[22] = (uint8_t)(ev_len >> 8);
    memcpy(out + 23, ev_msg, ev_len);
    return 7u + tlv_len;
}

static uint32_t build_event_msg(uint8_t *out, uint32_t cap, const SscSuid *suid, uint32_t msg_id,
                                uint64_t ts_ticks, const uint8_t *pl, uint32_t pl_len) {
    SpbOut o;
    spb_out(&o, out, cap);
    uint32_t m = spb_open(&o, 1);
    spb_put_fixed64(&o, 1, suid->low);
    spb_put_fixed64(&o, 2, suid->high);
    spb_close(&o, m);
    m = spb_open(&o, 2);
    spb_put_fixed32(&o, 1, msg_id);
    spb_put_fixed64(&o, 2, ts_ticks);
    if (pl_len) spb_put_bytes(&o, 3, pl, pl_len);
    spb_close(&o, m);
    return spb_done(&o);
}

static void parse_client_request_for_test(const uint8_t *qmi, uint32_t len, uint32_t *msg_id,
                                          uint32_t *rate_bits, int *has_batch, uint64_t *batch_us) {
    *msg_id = 0u; *rate_bits = 0u; *has_batch = 0; *batch_us = 0ULL;
    SscQmi m;
    if (ssc_qmi_parse(qmi, len, &m) != 0) return;
    uint32_t sz = 0u;
    const uint8_t *tlv = ssc_qmi_tlv(&m, 0x01, &sz);
    if (!tlv || sz < 2u) return;
    const uint32_t req_len = (uint32_t)tlv[0] | ((uint32_t)tlv[1] << 8);
    if (req_len > sz - 2u) return;
    SpbIn in;
    spb_in(&in, tlv + 2, req_len);
    uint32_t f = 0u, w = 0u;
    while (spb_next(&in, &f, &w) == 1) {
        if (f == 2u && w == SPB_I32) {
            (void)spb_fixed32_value(&in, w, msg_id);
        } else if (f == 4u && w == SPB_LEN) {
            const uint8_t *rb = NULL; uint32_t rn = 0u;
            if (spb_bytes_value(&in, w, &rb, &rn) == 0) {
                SpbIn rin;
                spb_in(&rin, rb, rn);
                uint32_t rf = 0u, rw = 0u;
                while (spb_next(&rin, &rf, &rw) == 1) {
                    if (rf == 1u && rw == SPB_LEN) {
                        const uint8_t *bb = NULL; uint32_t bn = 0u;
                        if (spb_bytes_value(&rin, rw, &bb, &bn) == 0) {
                            SpbIn bin;
                            spb_in(&bin, bb, bn);
                            uint32_t bf = 0u, bw = 0u;
                            while (spb_next(&bin, &bf, &bw) == 1) {
                                if (bf == 1u && bw == SPB_VARINT) {
                                    if (spb_varint_value(&bin, bw, batch_us) == 0) *has_batch = 1;
                                } else {
                                    (void)spb_skip(&bin, bw);
                                }
                            }
                        }
                    } else if (rf == 2u && rw == SPB_LEN) {
                        const uint8_t *pb = NULL; uint32_t pn = 0u;
                        if (spb_bytes_value(&rin, rw, &pb, &pn) == 0) {
                            SpbIn pin;
                            spb_in(&pin, pb, pn);
                            uint32_t pf = 0u, pw = 0u;
                            while (spb_next(&pin, &pf, &pw) == 1) {
                                if (pf == 1u && pw == SPB_I32) {
                                    (void)spb_fixed32_value(&pin, pw, rate_bits);
                                } else {
                                    (void)spb_skip(&pin, pw);
                                }
                            }
                        }
                    } else {
                        (void)spb_skip(&rin, rw);
                    }
                }
            }
        } else {
            (void)spb_skip(&in, w);
        }
    }
}

static uint64_t mock_hub_now_ms(void *ctx) { return ((MockSscHub *)ctx)->now_ms; }

static int mock_hub_send(void *ctx, unsigned conn, uint32_t node, uint32_t port, const uint8_t *data, uint32_t length) {
    (void)node; (void)port;
    MockSscHub *h = (MockSscHub *)ctx;
    SscQmi m;
    if (ssc_qmi_parse(data, length, &m) != 0) return -1;
    uint32_t msg_id = 0u, rate_bits = 0u;
    int has_batch = 0;
    uint64_t batch_us = 0ULL;
    parse_client_request_for_test(data, length, &msg_id, &rate_bits, &has_batch, &batch_us);

    uint8_t rsp[64];
    const uint32_t rlen = build_qmi_ok_response(rsp, m.transaction, 100ULL + conn);
    mock_hub_enqueue(h, conn, rsp, rlen);

    if (conn == SNS_CONN_LOOKUP && msg_id == SSC_MSG_SUID_REQ) {
        /* Reply with gyro SUID event. */
        uint8_t pl[64], ev[128], ind[192];
        SpbOut o;
        spb_out(&o, pl, sizeof pl);
        spb_put_string(&o, 1, "gyro");
        uint32_t sm = spb_open(&o, 2);
        spb_put_fixed64(&o, 1, h->gyro_suid.low);
        spb_put_fixed64(&o, 2, h->gyro_suid.high);
        spb_close(&o, sm);
        const uint32_t ev_len = build_event_msg(ev, sizeof ev, &ssc_suid_lookup, SSC_MSG_SUID_EVENT, 1000ULL, pl, spb_done(&o));
        const uint32_t ilen = build_qmi_indication(ind, 1u, 100ULL + conn, ev, ev_len);
        mock_hub_enqueue(h, conn, ind, ilen);
    } else if (conn == 1u + PaganiSensorGyro) {
        if (msg_id == SSC_MSG_ATTR_REQ) {
            /* Reply with BMI26x gyro attributes: available=1, stream_type=0 (streaming), rates=[25,50,100,200,400,800]. */
            uint8_t pl[160], ev[200], ind[256];
            SpbOut o;
            spb_out(&o, pl, sizeof pl);
            /* Attr AVAILABLE = 1 */
            uint32_t a1 = spb_open(&o, 1);
            spb_put_varint(&o, 1, SSC_ATTR_AVAILABLE);
            uint32_t v1 = spb_open(&o, 2);
            uint32_t d1 = spb_open(&o, 1);
            spb_put_varint(&o, 5, 1u);
            spb_close(&o, d1);
            spb_close(&o, v1);
            spb_close(&o, a1);
            /* Attr STREAM_TYPE = 0 (STREAMING) */
            uint32_t a2 = spb_open(&o, 1);
            spb_put_varint(&o, 1, SSC_ATTR_STREAM_TYPE);
            uint32_t v2 = spb_open(&o, 2);
            uint32_t d2 = spb_open(&o, 1);
            spb_put_fixed64(&o, 4, SSC_STREAM_STREAMING);
            spb_close(&o, d2);
            spb_close(&o, v2);
            spb_close(&o, a2);
            /* Attr RATES = [25, 50, 100, 200, 400, 800] Hz */
            const float rates[6] = {25.0f, 50.0f, 100.0f, 200.0f, 400.0f, 800.0f};
            uint32_t a3 = spb_open(&o, 1);
            spb_put_varint(&o, 1, SSC_ATTR_RATES);
            uint32_t v3 = spb_open(&o, 2);
            for (unsigned i = 0u; i < 6u; ++i) {
                uint32_t dr = spb_open(&o, 1);
                spb_put_fixed32(&o, 3, f32_bits(rates[i]));
                spb_close(&o, dr);
            }
            spb_close(&o, v3);
            spb_close(&o, a3);
            const uint32_t ev_len = build_event_msg(ev, sizeof ev, &h->gyro_suid, SSC_MSG_ATTR_EVENT, 2000ULL, pl, spb_done(&o));
            const uint32_t ilen = build_qmi_indication(ind, 2u, 100ULL + conn, ev, ev_len);
            mock_hub_enqueue(h, conn, ind, ilen);
        } else if (msg_id == SSC_MSG_SENSOR_CONFIG) {
            h->gyro_config_count++;
            h->last_gyro_rate_bits = rate_bits;
            h->last_gyro_has_batch = has_batch;
            h->last_gyro_batch_us = batch_us;
        } else if (msg_id == SSC_MSG_DISABLE_REQ) {
            h->gyro_disable_count++;
        }
    }
    return 0;
}

static void mock_hub_sample(void *ctx, const SnsSample *s) {
    MockSscHub *h = (MockSscHub *)ctx;
    if (s->kind == PaganiSensorGyro) {
        fuxi_sensors_gyro_push(s->timestamp, s->value[0], s->value[1], s->value[2], s->status);
        if (sns_core_gyro_should_dispatch_hid(h->core, s->timestamp, &h->last_hid_gyro_ts)) {
            h->hid_gyro_dispatched++;
        }
    }
}

static MockSscHub *g_test_hub = NULL;
static int test_cam_gyro_demand_handler(uint32_t interval_us, uint32_t batch_us, int enable) {
    if (!g_test_hub || !g_test_hub->core) return -19;
    if (!enable) g_test_hub->last_hid_gyro_ts = 0ULL;
    sns_core_camera_gyro_demand(g_test_hub->core, interval_us, batch_us, enable);
    mock_hub_drain(g_test_hub);
    return 0;
}

static void mock_hub_inject_gyro(MockSscHub *h, uint64_t qtimer_ticks, float wx, float wy, float wz, uint32_t status) {
    uint8_t pl[48], ev[128], ind[192];
    SpbOut o;
    spb_out(&o, pl, sizeof pl);
    spb_put_fixed32(&o, 1, f32_bits(wx));
    spb_put_fixed32(&o, 1, f32_bits(wy));
    spb_put_fixed32(&o, 1, f32_bits(wz));
    spb_put_varint(&o, 2, status);
    const uint32_t ev_len = build_event_msg(ev, sizeof ev, &h->gyro_suid, SSC_MSG_SENSOR_EVENT, qtimer_ticks, pl, spb_done(&o));
    const uint32_t ilen = build_qmi_indication(ind, 9u, 100ULL + 1u + PaganiSensorGyro, ev, ev_len);
    sns_core_receive(h->core, 1u + PaganiSensorGyro, 1u, 0x190u, ind, ilen);
}

static void test_sensors_core_camera_gyro_arbitration(void) {
    SnsCore *core = (SnsCore *)calloc(1, sizeof(SnsCore));
    CHECK(core != NULL, "allocated SnsCore for gyro arbitration test");
    MockSscHub hub = {0};
    hub.core = core;
    hub.now_ms = 1000ULL;
    hub.gyro_suid.low = 0x1111222233334444ULL;
    hub.gyro_suid.high = 0x5555666677778888ULL;

    SnsConfig cfg = {0};
    cfg.mode = 3u;
    cfg.log = 0u;
    strcpy(cfg.type[PaganiSensorGyro], "gyro");
    sfx_axes_identity(&cfg.axes[0]);
    sfx_axes_identity(&cfg.axes[1]);
    sfx_axes_identity(&cfg.axes[2]);

    const SnsOps ops = {
        .context = &hub,
        .now_ms = mock_hub_now_ms,
        .send = mock_hub_send,
        .trace = NULL,
        .sample = mock_hub_sample,
        .found = NULL,
        .orientation = NULL,
        .compass = NULL,
    };

    fuxi_sensors_gyro_ring_reset();
    fuxi_sensors_gyro_set_demand_handler(NULL);
    CHECK(qcom_qsh_gyro_camera_demand(2500u, 0u, 1) == -19, "camera demand returns -19 before handler ready and latches");
    CHECK(qcom_qsh_gyro_camera_demand(0u, 0u, 0) == 0, "camera disable returns 0 cleanly even without handler");

    sns_core_init(core, &ops, &cfg);
    sns_core_server(core, 1, 1u, 0x190u, 1u, 1u);
    mock_hub_drain(&hub);
    CHECK(core->sensor[PaganiSensorGyro].found == 1 && core->sensor[PaganiSensorGyro].attr_state == 2,
          "mock SSC hub discovered BMI26x gyro SUID and 25..800 Hz attributes");

    g_test_hub = &hub;
    fuxi_sensors_gyro_set_demand_handler(test_cam_gyro_demand_handler);

    /* 1. Normal HID client requests 200 Hz (5000 us) -> MUST stay capped at 100 Hz (kMotionMinIntervalUs=10000). */
    sns_core_demand(core, PaganiSensorGyro, 5000u);
    mock_hub_drain(&hub);
    CHECK(hub.gyro_config_count == 1u && hub.last_gyro_rate_bits == f32_bits(100.0f) && !hub.last_gyro_has_batch,
          "normal HID 5000 us demand stays capped at 100 Hz with zero batching");
    CHECK(sns_core_gyro_hid_interval_us(core) == 10000u, "effective HID gyro interval is 10000 us (100 Hz)");

    /* 2. Camera enables 400 Hz (2500 us, batch=0) -> lifts 100 Hz cap to exact 400 Hz! */
    CHECK(qcom_qsh_gyro_camera_demand(2500u, 0u, 1) == 0, "camera 400 Hz demand succeeds");
    CHECK(hub.gyro_config_count == 2u && hub.last_gyro_rate_bits == f32_bits(400.0f) && !hub.last_gyro_has_batch,
          "camera demand bypasses 100 Hz HID cap and configures ADSP BMI26x to 400.0 Hz unbatched");

    /* Inject 8 samples @ 400 Hz (48,000 QTimer ticks apart): ALL 8 enter ring, HID decimated to 100 Hz (2 of 8)! */
    const uint64_t t0 = 19200000ULL;
    for (unsigned i = 0u; i < 8u; ++i) {
        mock_hub_inject_gyro(&hub, t0 + (uint64_t)i * 48000ULL, 1.0f, -0.5f, 0.25f, 3u);
    }
    QcomQshGyroSample win[16];
    const uint32_t nw = qcom_qsh_gyro_read_window(t0, t0 + 7ULL * 48000ULL, win, 16u);
    CHECK(nw == 8u && win[0].qtimer_ticks == t0 && win[7].qtimer_ticks == t0 + 7ULL * 48000ULL &&
          win[0].wx_q16 == 65536 && win[0].wy_q16 == -32768 && win[0].wz_q16 == 16384 && win[0].status == 3u,
          "all 8 400 Hz samples preserved with native QTimer ticks and exact Q16.16 rad/s");
    CHECK(hub.hid_gyro_dispatched == 2u, "HID gyro dispatch decimated cleanly from 400 Hz to 100 Hz (2 of 8)");

    /* 3. Camera batching clamped to active HID interval (20000 -> 10000 us), then 5000 us, then 0 (unbatched). */
    CHECK(qcom_qsh_gyro_camera_demand(2500u, 20000u, 1) == 0, "camera batched demand succeeds");
    CHECK(hub.last_gyro_has_batch == 1 && hub.last_gyro_batch_us == 10000ULL,
          "camera batch_us=20000 clamped to active HID interval 10000 us");
    CHECK(qcom_qsh_gyro_camera_demand(2500u, 5000u, 1) == 0 &&
          hub.last_gyro_has_batch == 1 && hub.last_gyro_batch_us == 5000ULL,
          "camera batch_us=5000 encoded into SSC batch_spec");
    CHECK(qcom_qsh_gyro_camera_demand(2500u, 0u, 1) == 0 && !hub.last_gyro_has_batch,
          "camera batch_us=0 restores unbatched delivery");

    /* 4. Camera releases demand (enable=0) -> cleanly restores HID 100 Hz! */
    CHECK(qcom_qsh_gyro_camera_demand(0u, 0u, 0) == 0, "camera demand disable succeeds");
    CHECK(hub.last_gyro_rate_bits == f32_bits(100.0f) && !hub.last_gyro_has_batch,
          "camera disable cleanly restores HID 100 Hz interval");

    /* 5. Slower camera demand (50 Hz = 20000 us) never downgrades active 100 Hz HID client. */
    const unsigned cfg_before = hub.gyro_config_count;
    CHECK(qcom_qsh_gyro_camera_demand(20000u, 0u, 1) == 0, "50 Hz camera demand succeeds");
    CHECK(hub.gyro_config_count == cfg_before && core->sensor[PaganiSensorGyro].active_rate == f32_bits(100.0f),
          "slower camera rate does not downgrade active 100 Hz HID stream");
    CHECK(qcom_qsh_gyro_camera_demand(0u, 0u, 0) == 0, "release slower camera demand");

    /* 6. No HID demand + Camera 400 Hz -> 400 Hz stream with 0 HID spam; survives PD restart; release disables stream. */
    sns_core_demand(core, PaganiSensorGyro, 0u);
    mock_hub_drain(&hub);
    CHECK(core->sensor[PaganiSensorGyro].active == SNS_OFF && hub.gyro_disable_count == 1u,
          "gyro disables cleanly when neither HID nor camera has demand");

    CHECK(qcom_qsh_gyro_camera_demand(2500u, 0u, 1) == 0 &&
          core->sensor[PaganiSensorGyro].active == SNS_STREAMING &&
          core->sensor[PaganiSensorGyro].active_rate == f32_bits(400.0f),
          "camera-only demand starts 400 Hz gyro with HID off");

    hub.hid_gyro_dispatched = 0u;
    const uint64_t t1 = 20000000ULL;
    for (unsigned i = 0u; i < 4u; ++i) {
        mock_hub_inject_gyro(&hub, t1 + (uint64_t)i * 48000ULL, -2.0f, 0.0f, 0.5f, 2u);
    }
    CHECK(qcom_qsh_gyro_read_window(t1, t1 + 3ULL * 48000ULL, win, 8u) == 4u && hub.hid_gyro_dispatched == 0u,
          "camera-only 400 Hz feeds ring with zero spurious HID reports");

    /* Simulate ADSP sensor PD restart -> camera 400 Hz demand MUST survive and auto-restore! */
    sns_core_server(core, 0, 0u, 0u, 0u, 1u);
    sns_core_server(core, 1, 1u, 0x190u, 1u, 2u);
    mock_hub_drain(&hub);
    CHECK(core->sensor[PaganiSensorGyro].active == SNS_STREAMING &&
          core->sensor[PaganiSensorGyro].active_rate == f32_bits(400.0f),
          "camera 400 Hz gyro demand automatically re-applied after ADSP sensor PD restart");

    /* Release camera demand -> gyro stream disables cleanly. */
    CHECK(qcom_qsh_gyro_camera_demand(0u, 0u, 0) == 0 &&
          core->sensor[PaganiSensorGyro].active == SNS_OFF && hub.gyro_disable_count == 2u,
          "releasing camera-only demand sends SSC_MSG_DISABLE_REQ cleanly");

    /* 7. Verify early latched demand replays immediately when demand handler is registered. */
    fuxi_sensors_gyro_set_demand_handler(NULL);
    CHECK(qcom_qsh_gyro_camera_demand(2500u, 0u, 1) == -19, "latched demand stored while handler absent");
    fuxi_sensors_gyro_set_demand_handler(test_cam_gyro_demand_handler);
    CHECK(core->sensor[PaganiSensorGyro].active == SNS_STREAMING &&
          core->sensor[PaganiSensorGyro].active_rate == f32_bits(400.0f),
          "latched 400 Hz camera demand replayed automatically upon handler registration");
    CHECK(qcom_qsh_gyro_camera_demand(0u, 0u, 0) == 0 && core->sensor[PaganiSensorGyro].active == SNS_OFF,
          "final camera release restores idle gyro state");

    fuxi_sensors_gyro_set_demand_handler(NULL);
    g_test_hub = NULL;
    free(core);
}

static unsigned g_als_sample_calls = 0u;
static QcomQshAlsSample g_als_last_sample;
static void mock_als_sample_sink(const QcomQshAlsSample *sample) {
    if (!sample) return;
    g_als_sample_calls++;
    g_als_last_sample = *sample;
}

static void test_als_corebrightness_channels_hbm_and_wake_replay(void) {
    /* 1. CoreBrightness CBALSNode / CBALSService property constants (all directly spec-sourced). */
    CHECK(QCOM_QSH_ALS_USAGE_PAGE_APPLE_VENDOR == 0xff00u && QCOM_QSH_ALS_USAGE_ALS == 0x0004u,
          "ALS HID usage page/usage match AppleVendor 0xff00/0x0004");
    CHECK(QCOM_QSH_ALS_EVENT_TYPE_ALS == 12u, "ALS IOHIDEventType is 12");
    CHECK(QCOM_QSH_ALS_SENSOR_TYPE == 8u && ((0xb00u >> QCOM_QSH_ALS_SENSOR_TYPE) & 1u) == 1u,
          "ALSSensorType=8 enables CBALSNode::useCopyEventOnDisplayWake (bitmask 0xb00: 8/9/11)");
    CHECK(QCOM_QSH_ALS_PLACEMENT_FRONT == 1u && QCOM_QSH_ALS_ORIENTATION_NORTH == 1u &&
          QCOM_QSH_ALS_LOCATION_FRONT == 0x0101u,
          "ALS placement/orientation/location identify built-in front sensor");
    CHECK(QCOM_QSH_ALS_FAST_INTEGRATION_US == 100000u &&
          QCOM_QSH_ALS_SUPER_FAST_INTEGRATION_US == 99000u &&
          QCOM_QSH_ALS_SLOW_INTEGRATION_US == 250000u,
          "ALS integration times match CBALSNode::initALSProperties defaults");
    CHECK(QCOM_QSH_ALS_MAX_VALUE == 0x7fffffffu,
          "ALS passes through full QSH dynamic range up to INT32_MAX without artificial 100k clamp");

    /* 2. Channel mapping (ch0..ch3) from QSH sns_ambient_light (lux, raw_adc), including HBM sunlight. */
    QcomQshAlsChannels ch;
    qcom_qsh_als_derive_channels(0u, 0u, &ch);
    CHECK(ch.ch0 == 0u && ch.ch1 == 0u && ch.ch2 == 0u && ch.ch3 == 0u,
          "darkness (0 lux, 0 raw_adc) yields zero channels");

    qcom_qsh_als_derive_channels(350u, 8400u, &ch);
    CHECK(ch.ch0 == 8400u && ch.ch1 == 0u && ch.ch2 == 0u && ch.ch3 == 0u,
          "real TCS3720/TCS3408 raw_adc populates ch0 directly");

    qcom_qsh_als_derive_channels(150u, 0u, &ch);
    CHECK(ch.ch0 == 150u && ch.ch1 == 0u && ch.ch2 == 0u && ch.ch3 == 0u,
          "missing raw_adc falls back to calibrated lux for clear channel ch0");

    /* Bright sunlight HBM (>100,000 lux & >16-bit raw_adc) must NOT clamp low or overflow. */
    const uint32_t hbm_mlux = qcom_qsh_als_lux_to_mlux(130000u);
    CHECK(hbm_mlux == 130000000u && qcom_qsh_als_mlux_to_lux(hbm_mlux) == 130000u,
          "direct sunlight 130,000 lux round-trips without 100k clamping or overflow");
    qcom_qsh_als_derive_channels(130000u, 3120000u, &ch);
    CHECK(ch.ch0 == 3120000u && ch.ch1 == 0u && ch.ch2 == 0u && ch.ch3 == 0u,
          "HBM high raw_adc (3,120,000) preserves full 32-bit range without 16-bit truncation");

    CHECK(qcom_qsh_als_clamp_value(0xffffffffu) == QCOM_QSH_ALS_MAX_VALUE &&
          qcom_qsh_als_lux_to_mlux(5000000u) == (UINT32_MAX / 1000u) * 1000u,
          "extreme values saturate cleanly without signed/unsigned 32-bit overflow");
    qcom_qsh_als_derive_channels(0xffffffffu, 0xffffffffu, &ch);
    CHECK(ch.ch0 == QCOM_QSH_ALS_MAX_VALUE,
          "raw_adc saturates cleanly at 0x7fffffff (no signed 32-bit wrap)");

    /* 3. copyMatchingEvent matching predicate. */
    CHECK(qcom_qsh_als_matching_accepts(0, 0u) == 1, "copyMatchingEvent accepts NULL / untyped dict");
    CHECK(qcom_qsh_als_matching_accepts(1, QCOM_QSH_ALS_EVENT_TYPE_ALS) == 1,
          "copyMatchingEvent accepts EventType=12 (ALS)");
    CHECK(qcom_qsh_als_matching_accepts(1, 0u) == 0 &&
          qcom_qsh_als_matching_accepts(1, 13u) == 0 &&
          qcom_qsh_als_matching_accepts(1, 14u) == 0,
          "copyMatchingEvent rejects non-ALS EventTypes");

    /* 4. ReportInterval clamping and filter acceptance (including HBM jumps & wake replay). */
    CHECK(qcom_qsh_als_clamp_report_interval_us(0u) == QCOM_QSH_ALS_DEFAULT_INTERVAL_US,
          "ReportInterval=0 maps to default 250000 us");
    CHECK(qcom_qsh_als_clamp_report_interval_us(10000u) == QCOM_QSH_ALS_MIN_INTERVAL_US,
          "ReportInterval clamps below 50000 us");
    CHECK(qcom_qsh_als_clamp_report_interval_us(200000u) == 200000u,
          "CBHIDEventManager display-ON ReportInterval=200000 us preserved");
    CHECK(qcom_qsh_als_clamp_report_interval_us(9000000u) == QCOM_QSH_ALS_MAX_INTERVAL_US,
          "ReportInterval clamps above 5000000 us");

    QcomQshAlsHidFilter f;
    qcom_qsh_als_hid_filter_init(&f, 200000u);
    CHECK(qcom_qsh_als_hid_filter_accept(&f, 200u, 1000u, 0) == 1, "first ALS sample accepted");
    CHECK(qcom_qsh_als_hid_filter_accept(&f, 200u, 1050u, 0) == 0, "unchanged lux within interval suppressed");
    CHECK(qcom_qsh_als_hid_filter_accept(&f, 200u, 1050u, 1) == 1,
          "force_replay=1 dispatches immediately on display wake even when lux is unchanged");
    CHECK(qcom_qsh_als_hid_filter_accept(&f, 130000u, 1060u, 0) == 1 && f.last_lux == 130000u,
          "sudden HBM lux jump dispatches immediately with exact 130,000 lux");
    CHECK(qcom_qsh_als_hid_filter_accept(&f, 130000u, 1260u, 0) == 1,
          "unchanged lux accepted once report interval (200 ms) elapses");

    /* 5. FuxiSensorsHidLog rich sample sink + wake replay lifecycle. */
#ifdef QCOM_QSH_TEST_HOOKS
    fuxi_sensors_als_reset();
#endif
    g_als_sample_calls = 0u;
    memset(&g_als_last_sample, 0, sizeof g_als_last_sample);
    qcom_qsh_als_set_sample_sink(mock_als_sample_sink);

    /* Wake replay before any hardware sample must NOT inject a fake 0-lux event. */
    qcom_qsh_als_wake_replay();
    CHECK(g_als_sample_calls == 0u, "wake replay is a no-op before first hardware ALS sample");

    uint32_t disp_before = 0u, unbound_before = 0u, restamp = 0u;
    fuxi_sensors_hid_counts(&disp_before, &unbound_before, &restamp);
    fuxi_sensors_hid_dispatch_sample(FUXI_SENSOR_LIGHT, 9000u, 130000, 3120000, 0);
    uint32_t disp_after = 0u, unbound_after = 0u;
    fuxi_sensors_hid_counts(&disp_after, &unbound_after, &restamp);
    CHECK(qcom_qsh_als_lux() == 130000u && unbound_after == unbound_before,
          "high-lux ALS sample updates qcom_qsh_als_lux and is counted as bound via sample sink");
    CHECK(g_als_sample_calls == 1u && g_als_last_sample.lux == 130000u &&
          g_als_last_sample.raw_adc == 3120000u && g_als_last_sample.flags == 0u,
          "rich ALS sample sink receives exact HBM lux and TCS3720/TCS3408 raw_adc");

    /* Display wake replays cached HBM sample with FORCE_REPLAY flag. */
    qcom_qsh_als_wake_replay();
    CHECK(g_als_sample_calls == 2u && g_als_last_sample.lux == 130000u &&
          g_als_last_sample.raw_adc == 3120000u &&
          (g_als_last_sample.flags & QCOM_QSH_ALS_FLAG_FORCE_REPLAY) != 0u,
          "qcom_qsh_als_wake_replay re-emits cached sample with FORCE_REPLAY");

    /* Real 0-lux (dark room) sample IS cached and replayed on wake. */
    fuxi_sensors_hid_dispatch_sample(FUXI_SENSOR_LIGHT, 10000u, 0, 0, 0);
    qcom_qsh_als_wake_replay();
    CHECK(g_als_sample_calls == 4u && g_als_last_sample.lux == 0u &&
          g_als_last_sample.raw_adc == 0u &&
          (g_als_last_sample.flags & QCOM_QSH_ALS_FLAG_FORCE_REPLAY) != 0u,
          "dark-room 0-lux sample is preserved and replayed on display wake");

    /* 6. End-to-end SensorsCore sns_ambient_light protobuf decode (high-lux HBM + raw_adc). */
    uint8_t ev_buf[64];
    SpbOut ev_out = { ev_buf, sizeof ev_buf, 0, 0 };
    spb_put_fixed32(&ev_out, 1u, f32_bits(135000.0f));
    spb_put_fixed32(&ev_out, 1u, f32_bits(3240000.0f));
    spb_put_varint(&ev_out, 2u, 3u); /* SNS_STD_SENSOR_SAMPLE_STATUS_ACCURACY_HIGH */
    SscSensorEvent parsed_ev;
    CHECK(!ev_out.overflow && ssc_parse_sensor_event(ev_buf, ev_out.len, &parsed_ev) == 0 &&
          parsed_ev.count == 2u && parsed_ev.status == 3,
          "sns_ambient_light 2-field (lux, raw_adc) protobuf event parses cleanly");
    const uint32_t decoded_lux = sfx_lux(parsed_ev.data[0], 1000u);
    const int32_t decoded_adc = (int32_t)sfx_scale(parsed_ev.data[1], 1, 1, 0, -0x7fffffffll, 0x7fffffffll);
    CHECK(decoded_lux == 135000u && decoded_adc == 3240000,
          "SensorsFixed integer conversion preserves 135,000 lux HBM and 3,240,000 raw_adc");

    qcom_qsh_als_set_sample_sink(NULL);
}

int main(void) {
    test_protobuf_and_qsh_position();
    test_ssc_qmi_and_events();
    test_fixed_and_orientation();
    test_sensor_pack();
    test_als_corebrightness_channels_hbm_and_wake_replay();
    test_hid_proximity_als_and_dispatch();
    test_sensors_rpc_defaults_and_reconnect();
    test_raise_to_wake_and_pocket_rejection();
    test_gyro_q16_conversion_and_axes();
    test_gyro_ring_wraparound_window_and_sink();
    test_gyro_ring_torn_read_protection();
    test_sensors_core_camera_gyro_arbitration();

    if (g_fails) {
        fprintf(stderr, "test_qsh_sensors: %u/%u FAILED\n", g_fails, g_checks);
        return 1;
    }
    printf("test_qsh_sensors: PASS (%u checks)\n", g_checks);
    return 0;
}
