"""Exercise the production CAN current scheduler with a deterministic host clock."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = r'''
#include "runtime.h"
#include <stdio.h>
#include <string.h>
#include "motor_foc.c"

FDCAN_HandleTypeDef hfdcan1;
unsigned critical;
volatile FdcanDeadlineDebug g_fdcan_deadline;
const JointCalibration g_joint_calibration[JOINT_CALIBRATION_COUNT] = {{0}};

enum { ACCEPTED = MOTOR_FOC_GROUP_FAST_ACCEPTED,
       CONTROL_TICK = MOTOR_FOC_GROUP_FAST_ACCEPTED | MOTOR_FOC_GROUP_FAST_CONTROL_TICK };

static uint32_t clock_us;
static unsigned aborts, stop_frames, frames;
static uint32_t frame_id;
static uint8_t frame_data[8];

uint32_t HAL_GetTick(void) { return clock_us / 1000U; }
uint16_t HAL_FDCAN_GetTimestampCounter(const FDCAN_HandleTypeDef *can)
{
    assert(can == &hfdcan1);
    return (uint16_t)clock_us;
}
uint32_t CAN_CommunicationBlocked(void) { return 0U; }
void JointCalibration_Apply(MotorFeedback *feedback) { (void)feedback; }
void FdcanDeadline_Init(void) { }
uint32_t FdcanDeadline_TakeExpired(void) { return 0U; }
void FdcanDeadline_AbortAll(void) { ++aborts; }
HAL_StatusTypeDef Fdcan_SendBounded(const FDCAN_TxHeaderTypeDef *header, const uint8_t data[8])
{
    assert(header->IdType == FDCAN_STANDARD_ID);
    assert(header->TxFrameType == FDCAN_DATA_FRAME);
    assert(header->DataLength == FDCAN_DLC_BYTES_8);
    assert(header->FDFormat == FDCAN_CLASSIC_CAN);
    if (header->Identifier == GROUP_CURRENT_BASE || header->Identifier == GROUP_CURRENT_BASE + 1U) {
        ++frames;
        frame_id = header->Identifier;
        memcpy(frame_data, data, sizeof(frame_data));
    } else {
        assert(header->Identifier >= 0x201U && header->Identifier <= 0x207U);
        assert(data[0] == 0xa1U && data[1] == 0U);
        ++stop_frames;
    }
    return HAL_OK;
}

static void ready(void)
{
    failure_active_mask = MOTOR_FOC_NODE_MASK;
    for (unsigned slot = 0; slot < 8U; ++slot) {
        if (!selected(slot)) continue;
        g_motor_foc.node[slot].epoch = g_motor_foc.transport_epoch;
        g_motor_foc.node[slot].session_ready = 1U;
        g_motor_foc.node[slot].inhibit = 0U;
    }
}

static void reset(int synchronize)
{
    assert(!critical);
    MotorFoc_Init();
    clock_us = aborts = stop_frames = frames = 0U;
    if (synchronize) MotorFoc_EnableControlPhaseSync();
    ready();
}

static int16_t target(unsigned node, unsigned generation)
{
    const int16_t ma = (int16_t)(16U * generation + node);
    return node % 2U ? ma : (int16_t)-ma;
}

static void publish_mask(uint32_t at_us, unsigned generation, uint32_t mask)
{
    int16_t targets[8];
    clock_us = at_us;
    for (unsigned i = 0; i < 8U; ++i) targets[i] = target(i + 1U, generation);
    /* Drive the exact production enqueue function with already-validated currents. */
    assert(send_group_currents(mask, targets, HAL_GetTick(),
                               g_motor_foc.transport_epoch, failure_events));
    assert(!critical);
}

static void publish(uint32_t at_us, unsigned generation)
{
    publish_mask(at_us, generation, MOTOR_FOC_NODE_MASK);
}

static uint32_t receive(uint32_t at_us, unsigned node, uint8_t sequence, unsigned age_us)
{
    uint8_t feedback[7] = {0};
    feedback[5] = sequence;
    clock_us = at_us + age_us;
    uint32_t result = MotorFoc_OnGroupFast(COMPACT_FAST_BASE + node, feedback, HAL_GetTick(),
                                           (uint16_t)at_us);
    assert(!critical);
    return result;
}

static void sent(unsigned count, unsigned group, unsigned generation, unsigned sequence)
{
    if (frames != count) fprintf(stderr, "time=%u group=%u generation=%u frames=%u expected=%u failure=%u\n",
        clock_us,group,generation,frames,count,g_motor_foc_failure.reason);
    assert(frames == count);
    assert(frame_id == GROUP_CURRENT_BASE + group);
    for (unsigned i = 0; i < 3U; ++i)
        assert((int16_t)GroupCurrent_Get(frame_data + 2U * i) ==
               target(GroupCurrent_Node(group, i), generation));
    assert(GroupCurrent_Get(frame_data + 6U) == sequence);
}

static void check_pair(void)
{
    reset(1);
    publish(65300U, 1U);
    assert(receive(65510U, 1U, 1U, 60U) == CONTROL_TICK);  /* RX timestamp wrapped after arrival. */
    sent(1, 0, 1, 0);
    publish(66000U, 2U);  /* A quick solve finishes before group B. */
    assert(receive(66510U, 7U, 1U, 20U) == ACCEPTED);  /* A feedback-only node never releases a slot. */
    assert(receive(66520U, 1U, 1U, 20U) == ACCEPTED);  /* Duplicate ID 1 sequence keeps the parity. */
    assert(frames == 1U);
    assert(receive(66550U, 1U, 2U, 20U) == ACCEPTED);
    sent(2, 1, 1, 0);
    assert(receive(67520U, 1U, 3U, 15U) == CONTROL_TICK);
    sent(3, 0, 2, 1);
    assert(receive(68525U, 1U, 4U, 20U) == ACCEPTED);
    sent(4, 1, 2, 1);
    publish(69100U, 3U);  /* A slow solve finishes after group B. */
    assert(receive(69510U, 1U, 5U, 65U) == CONTROL_TICK);
    sent(5, 0, 3, 2);
    assert(receive(70510U, 1U, 6U, 30U) == ACCEPTED);
    sent(6, 1, 3, 2);
    assert(g_motor_foc_phase_tx.held[0] == 0U && g_motor_foc_phase_tx.held[1] == 0U);
}

static void check_sustained(void)
{
    reset(1);
    publish(9700U, 0U);
    for (unsigned pair = 0; pair < 500U; ++pair) {
        const uint32_t a = 10100U + pair * 2000U + pair % 17U;
        const uint32_t b = a + 980U + pair % 43U;
        const uint32_t publish_us = a + (pair % 3U ? 1590U : 300U);
        const unsigned next = (pair + 1U) % 99U;
        assert(receive(a, 1U, (uint8_t)(2U * pair), 30U) == CONTROL_TICK);
        sent(2U * pair + 1U, 0, pair % 99U, pair);
        if (publish_us < b) publish(publish_us, next);
        assert(receive(b, 1U, (uint8_t)(2U * pair + 1U), 30U) == ACCEPTED);
        sent(2U * pair + 2U, 1, pair % 99U, pair);
        if (publish_us >= b) publish(publish_us, next);
    }
    for (unsigned group = 0; group < 2U; ++group) {
        assert(g_motor_foc_phase_tx.sent[group] == 500U);
        assert(g_motor_foc_phase_tx.held[group] == 0U);
        assert(g_motor_foc_phase_tx.coalesced[group] == 0U);
        assert(g_motor_foc_command_timing[GroupCurrent_Node(group, 0U) - 1U].max_gap_ms == 2U);
    }
}

static void check_legacy(void)
{
    reset(0);
    publish(9700U, 1U);
    assert(receive(10000U, 1U, 1U, 40U) == ACCEPTED);
    sent(1, 0, 1, 0);
    publish(10700U, 2U);
    assert(receive(11000U, 1U, 2U, 40U) == ACCEPTED);
    sent(2, 1, 2, 0);
}

static void check_single_group(void)
{
    const uint32_t right_wheel_mask = 1U << (7U - 1U);
    reset(1);
    publish_mask(9700U, 1U, right_wheel_mask);
    assert(receive(10000U, 1U, 1U, 40U) == CONTROL_TICK && frames == 0U);
    assert(receive(11000U, 1U, 2U, 40U) == ACCEPTED);
    assert(frames == 1U && frame_id == GROUP_CURRENT_BASE + 1U);
    assert(GroupCurrent_Get(frame_data) == GROUP_CURRENT_SKIP);
    assert(GroupCurrent_Get(frame_data + 2U) == GROUP_CURRENT_SKIP);
    assert((int16_t)GroupCurrent_Get(frame_data + 4U) == target(7U, 1U));
    assert(g_motor_foc_phase_tx.held[1] == 0U);
}

static void check_deadline(void)
{
    reset(1);
    publish(9700U, 1U);
    assert(receive(10000U, 1U, 1U, 176U) == ACCEPTED);
    assert(frames == 0U);
    assert(receive(11000U, 1U, 2U, 176U) == ACCEPTED);
    assert(frames == 0U);
    assert(receive(12000U, 1U, 3U, 100U) == CONTROL_TICK);
    sent(1, 0, 1, 0);
    assert(receive(13000U, 1U, 4U, 100U) == ACCEPTED);
    sent(2, 1, 1, 0);
    (void)receive(15000U, 1U, 5U, 100U);
    sent(3, 0, 1, 1);
    (void)receive(16000U, 1U, 6U, 100U);
    assert(frames == 3U && g_motor_foc.stop_request == 1U);
    assert(g_motor_foc_failure.reason == MOTOR_FOC_FAILURE_TX_DEADLINE);
}

static void check_stop(void)
{
    reset(1);
    publish(9700U, 1U);
    assert(receive(10000U, 1U, 1U, 40U) == CONTROL_TICK);
    sent(1, 0, 1, 0);
    publish(10800U, 2U);
    MotorFoc_StopAll();
    assert(aborts == 1U && stop_frames == 6U);
    (void)receive(11000U, 1U, 2U, 40U);
    (void)receive(12000U, 1U, 3U, 40U);
    assert(frames == 1U);

    reset(1);
    publish(9700U, 1U);
    assert(receive(10000U, 1U, 1U, 40U) == CONTROL_TICK);
    publish(10800U, 2U);
    MotorFoc_OnTransportDown();
    (void)receive(11000U, 1U, 2U, 40U);
    (void)receive(12000U, 1U, 3U, 40U);
    assert(frames == 1U);
}

int main(void)
{
    check_pair();
    check_sustained();
    check_legacy();
    check_single_group();
    check_deadline();
    check_stop();
    puts("PASS: 500 paired fresh commands per group with timing jitter, coherent pair payload, timestamp/sequence wrap, late references and STOP.");
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix="lmpc_group_phase_") as directory:
    temp = Path(directory)
    runtime = (ROOT / "tests/runtime.h.in").read_text()
    runtime = runtime.replace(
        "#define HAL_OK 0",
        "typedef int HAL_StatusTypeDef;\n"
        "uint16_t HAL_FDCAN_GetTimestampCounter(const FDCAN_HandleTypeDef *);\n"
        "#define HAL_OK 0",
    )
    (temp / "runtime.h").write_text(runtime)
    for name in ("main.h", "FreeRTOS.h", "task.h"):
        (temp / name).write_text('#include "runtime.h"\n')
    (temp / "test.c").write_text(FIXTURE)
    cmd = [
        "gcc", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
        "-DMYLEGWHEEL_A1_CURRENT=1", "-DMOTOR_FOC_GROUP_CURRENT=1",
    ]
    for path in (
        temp, ROOT / "App/Services/Inc", ROOT / "App/Services/Src",
        ROOT / "App/Tasks/Inc", ROOT / "BSP/Peripherals/Inc",
    ):
        cmd.extend(("-I", str(path)))
    exe = temp / "test.exe"
    subprocess.run([*cmd, str(temp / "test.c"), "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)

