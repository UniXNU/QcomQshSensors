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
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "../SensorsPb.h"
#include "../SensorsSsc.h"
#include "../SensorsFixed.h"
#include "../SensorsOrient.h"
#include "../SensorsPack.h"
#include "../SensorsHid.h"
#include "../QshPosition.h"
#include "../FuxiRaiseToWakeCore.h"
#include "../fuxi_sensors_hid.h"

/* Host mock for kernel mach_absolute_time() (19.2 MHz ticks). */
static uint64_t g_mock_ticks = 19200000ULL;
uint64_t mach_absolute_time(void) { return g_mock_ticks; }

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
    fuxi_sensor_hid_set_sink(FUXI_SENSOR_ORIENT, mock_hid_sink, &orientSink);
    fuxi_sensors_hid_orientation(SNO_PORTRAIT);
    CHECK(orientSink.last_len == 10u && orientSink.last[0] == 1u && orientSink.last[1] == (1u << SNO_PORTRAIT),
          "orientation 10-byte HID report with timestamp packed");
    uint8_t last_o[9] = {0};
    CHECK(fuxi_sensors_hid_orientation_last(last_o) == 1 && last_o[0] == SNO_PORTRAIT,
          "orientation last-reply buffer returns current state");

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

int main(void) {
    test_protobuf_and_qsh_position();
    test_ssc_qmi_and_events();
    test_fixed_and_orientation();
    test_sensor_pack();
    test_hid_proximity_als_and_dispatch();
    test_raise_to_wake_and_pocket_rejection();

    if (g_fails) {
        fprintf(stderr, "test_qsh_sensors: %u/%u FAILED\n", g_fails, g_checks);
        return 1;
    }
    printf("test_qsh_sensors: PASS (%u checks)\n", g_checks);
    return 0;
}
