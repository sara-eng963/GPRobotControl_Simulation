
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "esp32_spi_bus.h"
#include "qspi_nor_validated_storage.h"
#include "trajectory_prefetch.h"
#include "esp_timer.h"

#define STORAGE_BASE     0x010000U
#define STORAGE_CAPACITY 1024U
#define SAMPLE_COUNT     513U

#define EXPECTED_SAMPLE_CRC   0xB107F06EU
#define EXPECTED_ARTIFACT_CRC 0x0C2B19C9U

static QspiNorValidatedStorage reader;
static TrajectoryPrefetch stream;

static uint32_t read_calls = 0;
static uint32_t samples_read = 0;

static int64_t total_read_us = 0;
static int64_t maximum_read_us = 0;

static bool inject_read_failure = false;

static PvExecutionSample make_sample(uint32_t index)
{
    PvExecutionSample sample = {0};

    for (unsigned j = 0; j < PATH_VALIDATION_DOF; j++)
    {
        int32_t magnitude =
            (int32_t)(10000U + index * 100U + j * 10U);

        sample.target_position_units[j] =
            (j % 2U == 0U) ? magnitude : -magnitude;
    }

    return sample;
}

/* Instrumented callback connecting the original
   prefetch worker to the original storage backend. */

static bool read_batch(
    uint32_t first,
    PvExecutionSample *out,
    uint32_t count,
    void *context)
{
    read_calls++;

    if (inject_read_failure)
    {
        printf("Injected storage read failure\n");
        return false;
    }

    int64_t start = esp_timer_get_time();

    bool ok =
        qspi_nor_validated_storage_read_samples(
            first, out, count, context);

    int64_t elapsed =
        esp_timer_get_time() - start;

    total_read_us += elapsed;

    if (elapsed > maximum_read_us)
        maximum_read_us = elapsed;

    if (ok)
        samples_read += count;

    printf("Flash batch %lu | First: %lu | "
           "Count: %lu | %.3f ms | %s\n",
           (unsigned long)read_calls,
           (unsigned long)first,
           (unsigned long)count,
           elapsed / 1000.0,
           ok ? "PASS" : "FAIL");

    return ok;
}

static bool check(const char *name, bool passed)
{
    printf("%s: %s\n",
           name, passed ? "PASS" : "FAIL");

    if (!passed)
        printf("M08 FINAL RESULT: FAIL\n");

    return passed;
}

void app_main(void)
{
    printf("\n");
    printf("=======================================\n");
    printf(" M08 - RAM PREFETCH TEST\n");
    printf("=======================================\n");

    /* Phase 1: Recover M05 trajectory.
       No external flash writes or erases. */

    W25Q512JVBus bus = {0};

    if (!check("Flash initialization",
            esp32_spi_bus_make(&bus) &&
            qspi_nor_validated_storage_set_bus(&bus)))
        return;

    if (!check("Storage initialization",
            qspi_nor_validated_storage_init(
                &reader, STORAGE_BASE,
                STORAGE_CAPACITY)))
        return;

    if (!check("Original trajectory recovery",
            qspi_nor_validated_storage_load_committed(
                &reader)))
        return;

    bool reference_ok =
        reader.active_slot == 0 &&
        reader.scan_io_error_mask == 0U &&
        reader.metadata.program_id == 74U &&
        reader.metadata.sample_count == SAMPLE_COUNT &&
        reader.metadata.sample_data_crc ==
            EXPECTED_SAMPLE_CRC &&
        reader.metadata.artifact_crc ==
            EXPECTED_ARTIFACT_CRC;

    if (!check("M05 reference integrity", reference_ok))
        return;

    /* Phase 2: Initialize the original prefetch module. */

    if (!check("Prefetch initialization",
            trajectory_prefetch_init(&stream)))
        return;

    printf("Ring capacity: %u samples\n",
           TRAJECTORY_PREFETCH_CAPACITY);

    printf("Batch capacity: %u samples\n",
           TRAJECTORY_PREFETCH_BATCH);

    printf("Ring buffer RAM: %u bytes\n",
           (unsigned)sizeof(stream.samples));

    printf("Staging buffer RAM: %u bytes\n",
           (unsigned)sizeof(stream.staging));

    printf("Total prefetch structure: %u bytes\n",
           (unsigned)sizeof(stream));

    if (!check("Prefetch preparation",
            trajectory_prefetch_prepare(
                &stream,
                read_batch,
                &reader,
                SAMPLE_COUNT)))
        return;

    if (!check("Worker resume",
            trajectory_prefetch_resume_worker(&stream)))
        return;

    /* Phase 3: Check execution preflight. */

    printf("\n--- Initial prefetch ---\n");

    if (!check("Empty-buffer execution rejected",
            !trajectory_prefetch_begin_execution(
                &stream, 0, SAMPLE_COUNT)))
        return;

    if (!check("First refill",
            trajectory_prefetch_worker_step(&stream)))
        return;

    printf("Buffered after first refill: %lu\n",
           (unsigned long)
           trajectory_prefetch_buffered(&stream));

    if (!check("First batch buffered",
            trajectory_prefetch_buffered(&stream) ==
                TRAJECTORY_PREFETCH_BATCH))
        return;

    if (!check("Partial-buffer execution rejected",
            !trajectory_prefetch_begin_execution(
                &stream, 0, SAMPLE_COUNT)))
        return;

    if (!check("Second refill",
            trajectory_prefetch_worker_step(&stream)))
        return;

    uint32_t initial_buffered =
        trajectory_prefetch_buffered(&stream);

    printf("Initial buffered samples: %lu\n",
           (unsigned long)initial_buffered);

    if (!check("Full initial prefetch",
            initial_buffered ==
                TRAJECTORY_PREFETCH_CAPACITY))
        return;

    if (!check("Execution readiness",
            trajectory_prefetch_begin_execution(
                &stream, 0, SAMPLE_COUNT)))
        return;

    /* Phase 4: Incorrect-index protection. */

    PvExecutionSample actual;

    if (!check("Incorrect index rejected",
            !trajectory_prefetch_take(
                &stream, 1, &actual)))
        return;

    /* Phase 5: Simulate consumer and refill worker
       deterministically in one task. */

    printf("\n--- Sequential consumption ---\n");

    unsigned correct_samples = 0;
    unsigned correct_joint_values = 0;

    bool consumer_isolated = true;
    bool wraparound_ok = false;

    int64_t maximum_take_us = 0;
    int64_t total_take_us = 0;

    uint32_t payload_crc = UINT32_C(0xFFFFFFFF);

    for (uint32_t i = 0; i < SAMPLE_COUNT; i++)
    {
        uint32_t calls_before = read_calls;

        int64_t start = esp_timer_get_time();

        bool ok =
            trajectory_prefetch_take(
                &stream, i, &actual);

        int64_t elapsed =
            esp_timer_get_time() - start;

        total_take_us += elapsed;

        if (elapsed > maximum_take_us)
            maximum_take_us = elapsed;

        if (read_calls != calls_before)
            consumer_isolated = false;

        if (!ok)
        {
            printf("Failed sample: %lu\n",
                   (unsigned long)i);

            printf("M08 FINAL RESULT: FAIL\n");
            return;
        }

        PvExecutionSample expected = make_sample(i);

        bool sample_ok = true;

        for (unsigned j = 0;
             j < PATH_VALIDATION_DOF; j++)
        {
            if (actual.target_position_units[j] ==
                expected.target_position_units[j])
            {
                correct_joint_values++;
            }
            else
            {
                sample_ok = false;
            }
        }

        if (!sample_ok)
        {
            printf("Mismatch at sample %lu\n",
                   (unsigned long)i);

            printf("M08 FINAL RESULT: FAIL\n");
            return;
        }

        correct_samples++;

        payload_crc = w25q512jv_crc32(
            payload_crc, &actual, sizeof(actual));

        /* Refill after consuming the first 256
           samples, just as the worker threshold
           permits another batch. */

        if (i + 1U == TRAJECTORY_PREFETCH_BATCH)
        {
            printf("Consumed: %lu samples\n",
                   (unsigned long)(i + 1U));

            printf("Buffered before refill: %lu\n",
                   (unsigned long)
                   trajectory_prefetch_buffered(&stream));

            if (!check("Worker refill",
                    trajectory_prefetch_worker_step(
                        &stream)))
                return;

            printf("Buffered after refill: %lu\n",
                   (unsigned long)
                   trajectory_prefetch_buffered(&stream));

            if (!check("Final partial batch buffered",
                    trajectory_prefetch_buffered(
                        &stream) == 257U))
                return;
        }

        /* Sample 512 occupies ring index zero,
           previously occupied by sample zero. */

        if (i == TRAJECTORY_PREFETCH_CAPACITY)
        {
            wraparound_ok = sample_ok;

            printf("Wraparound sample %lu: "
                   "J1=%ld, J6=%ld\n",
                   (unsigned long)i,
                   (long)actual.target_position_units[0],
                   (long)actual.target_position_units[5]);
        }
    }

    /* Save first-pass statistics before replay
       resets counters. No concurrent worker exists
       during this deterministic bench test. */

    uint32_t first_pass_calls = read_calls;
    uint32_t first_pass_samples = samples_read;
    uint32_t first_pass_underruns = stream.underruns;

    int64_t first_pass_read_us = total_read_us;
    int64_t first_pass_max_read_us = maximum_read_us;

    bool buffer_empty =
        trajectory_prefetch_buffered(&stream) == 0U;

    bool end_rejected =
        !trajectory_prefetch_take(
            &stream, SAMPLE_COUNT, &actual);

    bool crc_ok = (~payload_crc == EXPECTED_SAMPLE_CRC);

    printf("\n--- Consumption checks ---\n");

    if (!check("Ring wraparound", wraparound_ok))
        return;

    if (!check("Consumer uses RAM only",
               consumer_isolated))
        return;

    if (!check("End-of-trajectory rejection",
               end_rejected))
        return;

    if (!check("Buffer empty at completion",
               buffer_empty))
        return;

    if (!check("Payload CRC32", crc_ok))
        return;

    if (!check("Exactly three flash batches",
               first_pass_calls == 3U &&
               first_pass_samples == SAMPLE_COUNT))
        return;

    /* Phase 6: Verify automatic replay preparation. */

    printf("\n--- Replay preparation ---\n");

    trajectory_prefetch_end_execution(&stream);

    if (!check("Replay refill 1",
            trajectory_prefetch_worker_step(&stream)))
        return;

    if (!check("Replay refill 2",
            trajectory_prefetch_worker_step(&stream)))
        return;

    if (!check("Replay execution readiness",
            trajectory_prefetch_begin_execution(
                &stream, 0, SAMPLE_COUNT)))
        return;

    PvExecutionSample first_expected = make_sample(0);

    bool replay_ok =
        trajectory_prefetch_take(
            &stream, 0, &actual) &&
        memcmp(&actual, &first_expected,
               sizeof(actual)) == 0;

    if (!check("Replay starts at sample zero", replay_ok))
        return;

    /* Phase 7: Stop worker safely. */

    printf("\n--- Worker lifecycle ---\n");

    if (!check("Stop while executing rejected",
            !trajectory_prefetch_request_stop(&stream)))
        return;

    trajectory_prefetch_end_execution(&stream);

    if (!check("Worker stop request",
            trajectory_prefetch_request_stop(&stream)))
        return;

    if (!check("Worker stop acknowledgement",
            trajectory_prefetch_worker_step(&stream) &&
            trajectory_prefetch_stopped(&stream)))
        return;

    trajectory_prefetch_disarm(&stream);

    /* Phase 8: Inject a failed storage callback. */

    printf("\n--- Read-failure protection ---\n");

    if (!check("Fault-test preparation",
            trajectory_prefetch_prepare(
                &stream, read_batch,
                &reader, SAMPLE_COUNT) &&
            trajectory_prefetch_resume_worker(&stream)))
        return;

    inject_read_failure = true;

    bool failure_detected =
        !trajectory_prefetch_worker_step(&stream);

    bool execution_blocked =
        !trajectory_prefetch_begin_execution(
            &stream, 0, SAMPLE_COUNT) &&
        !trajectory_prefetch_take(
            &stream, 0, &actual);

    inject_read_failure = false;

    if (!check("Storage read failure detected",
               failure_detected))
        return;

    if (!check("Execution blocked after read failure",
               execution_blocked))
        return;

    if (!check("Faulted worker stopped",
            trajectory_prefetch_request_stop(&stream) &&
            trajectory_prefetch_worker_step(&stream) &&
            trajectory_prefetch_stopped(&stream)))
        return;

    trajectory_prefetch_disarm(&stream);

    /* Phase 9: Final acceptance summary. */

    bool passed =
        correct_samples == SAMPLE_COUNT &&
        correct_joint_values ==
            SAMPLE_COUNT * PATH_VALIDATION_DOF &&
        first_pass_underruns == 0U;

    printf("\n============ M08 SUMMARY =============\n");

    printf("Initial buffered: %lu/512\n",
           (unsigned long)initial_buffered);

    printf("Samples verified: %u/%u\n",
           correct_samples, SAMPLE_COUNT);

    printf("Joint values verified: %u/%u\n",
           correct_joint_values,
           SAMPLE_COUNT * PATH_VALIDATION_DOF);

    printf("Playback flash batches: %lu\n",
           (unsigned long)first_pass_calls);

    printf("Playback underruns: %lu\n",
           (unsigned long)first_pass_underruns);

    printf("Consumer flash calls: %s\n",
           consumer_isolated ? "NONE" : "DETECTED");

    printf("Total flash batch read time: %.3f ms\n",
           first_pass_read_us / 1000.0);

    printf("Maximum batch read time: %.3f ms\n",
           first_pass_max_read_us / 1000.0);

    printf("Average SRAM take time: %.3f us\n",
           (double)total_take_us / SAMPLE_COUNT);

    printf("Maximum SRAM take time: %lld us\n",
           (long long)maximum_take_us);

    printf("Ring wraparound: PASS\n");
    printf("Replay preparation: PASS\n");
    printf("Worker lifecycle: PASS\n");
    printf("Read-failure protection: PASS\n");
    printf("External flash modifications: NONE\n");

    printf("M08 FINAL RESULT: %s\n",
           passed ? "PASS" : "FAIL");

    printf("======================================\n");
}
