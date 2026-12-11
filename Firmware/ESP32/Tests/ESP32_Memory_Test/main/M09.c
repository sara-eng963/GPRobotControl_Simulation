
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "esp32_spi_bus.h"
#include "qspi_nor_validated_storage.h"
#include "w25_artifact_crc.h"
#include "trajectory_prefetch.h"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define STORAGE_BASE     0x020000U
#define STORAGE_CAPACITY 4096U
#define SAMPLE_COUNT     3073U

#define PERIOD_US        2000U
#define WORKER_PRIORITY  4
#define CONSUMER_PRIORITY 10
#define TEST_CORE        0

static QspiNorValidatedStorage writer;
static QspiNorValidatedStorage reader;

static PathValidationStorage storage;
static ValidatedTrajectory metadata;

static TrajectoryPrefetch stream;

static uint32_t expected_crc;

/* Worker-owned performance counters.
   Read by consumer only after STOPPED. */

static uint32_t flash_batches = 0;
static uint32_t flash_samples = 0;

static int64_t total_read_us = 0;
static int64_t max_read_us = 0;

static bool worker_read_failed = false;

/* ============================================
   Synthetic six-axis trajectory
   ============================================ */

static PvExecutionSample make_sample(uint32_t index)
{
    PvExecutionSample sample = {0};

    for (unsigned j = 0; j < PATH_VALIDATION_DOF; j++)
    {
        int32_t magnitude =
            (int32_t)(40000U + index * 100U + j * 10U);

        sample.target_position_units[j] =
            (j % 2U == 0U) ? magnitude : -magnitude;
    }

    return sample;
}

/* ============================================
   Prepare trajectory before real-time execution
   ============================================ */

static bool prepare_trajectory(void)
{
    if (!qspi_nor_validated_storage_init(
            &writer, STORAGE_BASE, STORAGE_CAPACITY))
        return false;

    qspi_nor_validated_storage_bind(
        &writer, &storage);

    if (!storage.begin(storage.context))
        return false;

    uint32_t crc = UINT32_C(0xFFFFFFFF);

    for (uint32_t i = 0; i < SAMPLE_COUNT; i++)
    {
        PvExecutionSample sample = make_sample(i);

        crc = w25q512jv_crc32(
            crc, &sample, sizeof(sample));

        if (!storage.write_sample(
                i, &sample, storage.context))
        {
            storage.abort(storage.context);
            return false;
        }

        if ((i + 1U) % 512U == 0U)
        {
            printf("Stored: %lu/%u samples\n",
                   (unsigned long)(i + 1U),
                   SAMPLE_COUNT);
        }

        /* Allow idle/system tasks to run during
           offline trajectory preparation. */

        if ((i + 1U) % 64U == 0U)
            vTaskDelay(1);
    }

    expected_crc = ~crc;

    memset(&metadata, 0, sizeof(metadata));

    metadata.program_id = 90U;
    metadata.source_revision = 1U;
    metadata.source_crc = 0x12349000U;

    metadata.sample_count = SAMPLE_COUNT;
    metadata.sample_data_crc = expected_crc;

    metadata.segment_count = 1U;
    metadata.sample_period_us = PERIOD_US;

    metadata.duration_s =
        SAMPLE_COUNT * PATH_VALIDATION_SAMPLE_PERIOD_S;

    metadata.path_length_m = 1.0;

    metadata.segments[0].first_sample = 0U;
    metadata.segments[0].sample_count = SAMPLE_COUNT;
    metadata.segments[0].segment_type = TEACH_SEGMENT_LINE;

    metadata.artifact_crc =
        w25_artifact_crc(&metadata);

    if (!storage.commit(&metadata, storage.context))
    {
        storage.abort(storage.context);
        return false;
    }

    printf("Trajectory commit: PASS\n");

    if (!qspi_nor_validated_storage_init(
            &reader, STORAGE_BASE, STORAGE_CAPACITY))
        return false;

    if (!qspi_nor_validated_storage_load_committed(
            &reader))
        return false;

    return
        reader.scan_io_error_mask == 0U &&
        reader.metadata.program_id == 90U &&
        reader.metadata.sample_count == SAMPLE_COUNT &&
        reader.metadata.sample_data_crc == expected_crc;
}

/* ============================================
   Original storage backend callback
   Called exclusively by prefetch worker
   ============================================ */

static bool read_batch(
    uint32_t first,
    PvExecutionSample *out,
    uint32_t count,
    void *context)
{
    int64_t start = esp_timer_get_time();

    bool ok =
        qspi_nor_validated_storage_read_samples(
            first, out, count, context);

    int64_t elapsed =
        esp_timer_get_time() - start;

    flash_batches++;
    total_read_us += elapsed;

    if (elapsed > max_read_us)
        max_read_us = elapsed;

    if (ok)
        flash_samples += count;
    else
        worker_read_failed = true;

    return ok;
}

/* ============================================
   Lower-priority prefetch producer
   ============================================ */

static void prefetch_worker(void *arg)
{
    (void)arg;

    while (1)
    {
        if (!trajectory_prefetch_worker_step(&stream))
            worker_read_failed = true;

        if (trajectory_prefetch_stopped(&stream))
            break;

        vTaskDelay(1);
    }

    vTaskDelete(NULL);
}

/* ============================================
   High-resolution periodic timer
   Only wakes the execution task
   ============================================ */

static void timer_callback(void *arg)
{
    TaskHandle_t consumer = (TaskHandle_t)arg;

    xTaskNotifyGive(consumer);
}

/* ============================================
   High-priority 500 Hz execution consumer
   ============================================ */

static void execution_consumer(void *arg)
{
    (void)arg;

    esp_timer_handle_t timer = NULL;

    bool timer_started = false;
    bool timer_cleanup_ok = true;
    bool playback_ok = false;
    bool worker_stopped = false;

    uint32_t correct_samples = 0;
    uint32_t correct_joint_values = 0;
    uint32_t deadline_misses = 0;
    uint32_t missed_notifications = 0;
    uint32_t notification_timeouts = 0;

    uint32_t min_buffered_streaming =
        TRAJECTORY_PREFETCH_CAPACITY;

    uint32_t crc = UINT32_C(0xFFFFFFFF);

    int64_t max_take_us = 0;
    int64_t max_cycle_work_us = 0;
    int64_t max_release_latency_us = 0;
    int64_t max_jitter_us = 0;

    int64_t first_actual_us = 0;
    int64_t previous_actual_us = 0;
    int64_t last_actual_us = 0;

    int64_t prefill_start = esp_timer_get_time();

    printf("\nWaiting for initial prefetch...\n");

    /* Initial prefetch must contain 512 samples. */

    while (!trajectory_prefetch_ready(
                &stream, TRAJECTORY_PREFETCH_CAPACITY))
    {
        if (esp_timer_get_time() - prefill_start >
                5000000LL)
        {
            printf("Initial prefetch timeout\n");
            goto finish;
        }

        vTaskDelay(1);
    }

    printf("Initial buffered: %lu/512\n",
           (unsigned long)
           trajectory_prefetch_buffered(&stream));

    printf("Initial prefetch wait: %.3f ms\n",
           (esp_timer_get_time() - prefill_start) /
               1000.0);

    if (!trajectory_prefetch_begin_execution(
            &stream, 0, SAMPLE_COUNT))
    {
        printf("Execution readiness: FAIL\n");
        goto finish;
    }

    printf("Execution readiness: PASS\n");
    printf("Starting 500 Hz playback...\n");
    printf("Serial output disabled during playback\n");

    esp_timer_create_args_t timer_args = {
        .callback = timer_callback,
        .arg = xTaskGetCurrentTaskHandle(),
        .dispatch_method = ESP_TIMER_TASK,
        .name = "m09_playback",
        .skip_unhandled_events = false
    };

    if (esp_timer_create(&timer_args, &timer) != ESP_OK)
    {
        printf("Timer creation: FAIL\n");
        goto finish;
    }

    /* Define an absolute first release time. */

    int64_t first_release_us =
        esp_timer_get_time() + 20000LL;

    if (esp_timer_start_periodic_at(
            timer, PERIOD_US,
            (uint64_t)first_release_us) != ESP_OK)
    {
        printf("Timer start: FAIL\n");
        goto finish;
    }

    timer_started = true;

    /* No printf or SPI calls inside this loop. */

    for (uint32_t i = 0; i < SAMPLE_COUNT; i++)
    {
        uint32_t notifications =
            ulTaskNotifyTake(
                pdTRUE, pdMS_TO_TICKS(1000));

        int64_t actual_us = esp_timer_get_time();

        if (notifications == 0U)
        {
            notification_timeouts++;
            break;
        }

        if (notifications > 1U)
        {
            missed_notifications += notifications - 1U;
            break;
        }

        int64_t scheduled_us =
            first_release_us +
            (int64_t)i * PERIOD_US;

        int64_t deadline_us =
            scheduled_us + PERIOD_US;

        int64_t release_latency =
            actual_us - scheduled_us;

        if (release_latency > max_release_latency_us)
            max_release_latency_us = release_latency;

        if (actual_us >= deadline_us)
        {
            deadline_misses++;
            break;
        }

        if (i == 0U)
        {
            first_actual_us = actual_us;
        }
        else
        {
            int64_t interval =
                actual_us - previous_actual_us;

            int64_t jitter = interval - PERIOD_US;

            if (jitter < 0)
                jitter = -jitter;

            if (jitter > max_jitter_us)
                max_jitter_us = jitter;
        }

        previous_actual_us = actual_us;
        last_actual_us = actual_us;

        /* Retrieve one six-axis sample from SRAM. */

        PvExecutionSample actual;

        int64_t take_start = esp_timer_get_time();

        bool taken =
            trajectory_prefetch_take(
                &stream, i, &actual);

        int64_t take_time =
            esp_timer_get_time() - take_start;

        if (take_time > max_take_us)
            max_take_us = take_time;

        if (!taken)
            break;

        /* Verify sample ordering and contents. */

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
            break;

        correct_samples++;

        crc = w25q512jv_crc32(
            crc, &actual, sizeof(actual));

        uint32_t buffered =
            trajectory_prefetch_buffered(&stream);

        uint32_t remaining =
            SAMPLE_COUNT - (i + 1U);

        /* Exclude the natural emptying of the
           buffer at the end of the trajectory. */

        if (remaining >= TRAJECTORY_PREFETCH_CAPACITY &&
            buffered < min_buffered_streaming)
        {
            min_buffered_streaming = buffered;
        }

        int64_t finished_us = esp_timer_get_time();

        int64_t cycle_work =
            finished_us - actual_us;

        if (cycle_work > max_cycle_work_us)
            max_cycle_work_us = cycle_work;

        /* All sample work must complete before
           the next scheduled release. */

        if (finished_us >= deadline_us)
        {
            deadline_misses++;
            break;
        }
    }

    playback_ok =
        correct_samples == SAMPLE_COUNT &&
        correct_joint_values ==
            SAMPLE_COUNT * PATH_VALIDATION_DOF &&
        (~crc == expected_crc) &&
        deadline_misses == 0U &&
        missed_notifications == 0U &&
        notification_timeouts == 0U;

finish:

    /* Stop timer before destroying consumer task. */

    if (timer_started)
    {
        timer_cleanup_ok =
            esp_timer_stop_blocking(
                timer, pdMS_TO_TICKS(1000)) == ESP_OK;
    }

    if (timer != NULL && timer_cleanup_ok)
    {
        timer_cleanup_ok =
            esp_timer_delete(timer) == ESP_OK;
    }

    /* Save consumer statistics before releasing
       execution ownership. */

    uint32_t underruns = stream.underruns;

    uint32_t final_buffered =
        trajectory_prefetch_buffered(&stream);

    trajectory_prefetch_end_execution(&stream);

    if (trajectory_prefetch_request_stop(&stream))
    {
        int64_t stop_start = esp_timer_get_time();

        while (!trajectory_prefetch_stopped(&stream))
        {
            if (esp_timer_get_time() - stop_start >
                    5000000LL)
            {
                break;
            }

            vTaskDelay(1);
        }

        worker_stopped =
            trajectory_prefetch_stopped(&stream);
    }

    if (!worker_stopped)
    {
        printf("Worker stop acknowledgement: FAIL\n");
        printf("M09 FINAL RESULT: FAIL\n");

        /* Do not access producer-owned statistics. */
        vTaskSuspend(NULL);
        return;
    }

    trajectory_prefetch_disarm(&stream);

    bool crc_ok = (~crc == expected_crc);

    bool passed =
        playback_ok &&
        timer_cleanup_ok &&
        underruns == 0U &&
        final_buffered == 0U &&
        !worker_read_failed &&
        flash_samples == SAMPLE_COUNT &&
        flash_batches ==
            (SAMPLE_COUNT + TRAJECTORY_PREFETCH_BATCH - 1U) /
                TRAJECTORY_PREFETCH_BATCH;

    printf("\n============ M09 SUMMARY =============\n");

    printf("Target frequency: 500 Hz\n");
    printf("Target period: %u us\n", PERIOD_US);

    printf("Samples executed: %lu/%u\n",
           (unsigned long)correct_samples,
           SAMPLE_COUNT);

    printf("Joint values verified: %lu/%u\n",
           (unsigned long)correct_joint_values,
           SAMPLE_COUNT * PATH_VALIDATION_DOF);

    if (correct_samples > 1U)
    {
        printf("Observed first-to-last span: %.3f ms\n",
               (last_actual_us - first_actual_us) /
                   1000.0);
    }

    printf("Maximum release latency: %lld us\n",
           (long long)max_release_latency_us);

    printf("Maximum cycle jitter: %lld us\n",
           (long long)max_jitter_us);

    printf("Maximum SRAM take time: %lld us\n",
           (long long)max_take_us);

    printf("Maximum consumer work time: %lld us\n",
           (long long)max_cycle_work_us);

    printf("Deadline misses: %lu\n",
           (unsigned long)deadline_misses);

    printf("Missed timer notifications: %lu\n",
           (unsigned long)missed_notifications);

    printf("Timer notification timeouts: %lu\n",
           (unsigned long)notification_timeouts);

    printf("Buffer underruns: %lu\n",
           (unsigned long)underruns);

    printf("Minimum streaming buffer: %lu samples\n",
           (unsigned long)min_buffered_streaming);

    printf("Final buffered samples: %lu\n",
           (unsigned long)final_buffered);

    printf("Flash batches: %lu\n",
           (unsigned long)flash_batches);

    printf("Flash samples read: %lu\n",
           (unsigned long)flash_samples);

    printf("Total flash read time: %.3f ms\n",
           total_read_us / 1000.0);

    printf("Maximum flash batch time: %.3f ms\n",
           max_read_us / 1000.0);

    printf("Payload CRC32: %s\n",
           crc_ok ? "PASS" : "FAIL");

    printf("Worker stop acknowledgement: PASS\n");

    printf("Timer cleanup: %s\n",
           timer_cleanup_ok ? "PASS" : "FAIL");

    printf("M09 FINAL RESULT: %s\n",
           passed ? "PASS" : "FAIL");

    printf("======================================\n");

    if (timer_cleanup_ok)
        vTaskDelete(NULL);
    else
        vTaskSuspend(NULL);
}

/* ============================================
   Application entry point
   ============================================ */

void app_main(void)
{
    printf("\n");
    printf("=======================================\n");
    printf(" M09 - REAL-TIME TRAJECTORY PLAYBACK\n");
    printf("=======================================\n");

    printf("Frequency: 500 Hz\n");
    printf("Sample count: %u\n", SAMPLE_COUNT);
    printf("Storage base: 0x%06X\n", STORAGE_BASE);
    printf("Worker priority: %d\n", WORKER_PRIORITY);
    printf("Consumer priority: %d\n", CONSUMER_PRIORITY);
    printf("Application CPU core: %d\n", TEST_CORE);

    W25Q512JVBus bus = {0};

    if (!esp32_spi_bus_make(&bus) ||
        !qspi_nor_validated_storage_set_bus(&bus))
    {
        printf("Flash initialization: FAIL\n");
        printf("M09 FINAL RESULT: FAIL\n");
        return;
    }

    printf("Flash initialization: PASS\n");

    printf("\n--- Preparing long trajectory ---\n");

    if (!prepare_trajectory())
    {
        printf("Trajectory preparation: FAIL\n");
        printf("M09 FINAL RESULT: FAIL\n");
        return;
    }

    printf("Trajectory preparation: PASS\n");

    printf("Payload CRC32: 0x%08lX\n",
           (unsigned long)expected_crc);

    if (!trajectory_prefetch_init(&stream) ||
        !trajectory_prefetch_prepare(
            &stream, read_batch,
            &reader, SAMPLE_COUNT) ||
        !trajectory_prefetch_resume_worker(&stream))
    {
        printf("Prefetch preparation: FAIL\n");
        printf("M09 FINAL RESULT: FAIL\n");
        return;
    }

    printf("Prefetch preparation: PASS\n");

    if (xTaskCreatePinnedToCore(
            prefetch_worker,
            "m09_worker",
            4096,
            NULL,
            WORKER_PRIORITY,
            NULL,
            TEST_CORE) != pdPASS)
    {
        printf("Worker task creation: FAIL\n");
        printf("M09 FINAL RESULT: FAIL\n");
        return;
    }

    if (xTaskCreatePinnedToCore(
            execution_consumer,
            "m09_consumer",
            4096,
            NULL,
            CONSUMER_PRIORITY,
            NULL,
            TEST_CORE) != pdPASS)
    {
        trajectory_prefetch_request_stop(&stream);

        printf("Consumer task creation: FAIL\n");
        printf("M09 FINAL RESULT: FAIL\n");
        return;
    }
}
