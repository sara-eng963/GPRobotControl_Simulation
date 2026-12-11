
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "esp32_spi_bus.h"
#include "qspi_nor_validated_storage.h"
#include "w25_artifact_crc.h"
#include "esp_timer.h"

#define STORAGE_BASE     0x010000U
#define STORAGE_CAPACITY 1024U
#define SAMPLE_COUNT     513U
#define READ_BATCH       32U

static QspiNorValidatedStorage writer;
static QspiNorValidatedStorage reader;
static PathValidationStorage storage;
static ValidatedTrajectory metadata;

static PvExecutionSample batch[READ_BATCH];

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

static void print_sample(
    uint32_t index,
    const PvExecutionSample *sample)
{
    printf("Sample %lu: [",
           (unsigned long)index);

    for (unsigned j = 0; j < PATH_VALIDATION_DOF; j++)
    {
        printf("%ld%s",
               (long)sample->target_position_units[j],
               j == PATH_VALIDATION_DOF - 1 ? "" : ", ");
    }

    printf("]\n");
}

static void fail(const char *reason)
{
    printf("\n%s: FAIL\n", reason);
    printf("M05 FINAL RESULT: FAIL\n");
}

void app_main(void)
{
    printf("\n");
    printf("=======================================\n");
    printf(" M05 - VALIDATED TRAJECTORY STORAGE\n");
    printf("=======================================\n");

    /* Phase 1: Initialize the original storage backend. */

    W25Q512JVBus bus = {0};

    if (!esp32_spi_bus_make(&bus))
    {
        fail("SPI initialization");
        return;
    }

    if (!qspi_nor_validated_storage_set_bus(&bus))
    {
        fail("Flash transport initialization");
        return;
    }

    if (!qspi_nor_validated_storage_init(
            &writer, STORAGE_BASE, STORAGE_CAPACITY))
    {
        fail("Storage initialization");
        return;
    }

    printf("Storage initialization: PASS\n");
    printf("Storage base: 0x%06X\n", STORAGE_BASE);
    printf("Sample size: %u bytes\n",
           (unsigned)sizeof(PvExecutionSample));
    printf("Sample count: %u\n", SAMPLE_COUNT);
    printf("Payload size: %u bytes\n",
           (unsigned)(SAMPLE_COUNT *
                      sizeof(PvExecutionSample)));
    printf("Sample period: %lu us\n",
           PATH_VALIDATION_SAMPLE_PERIOD_US);
    printf("Slot size: %lu bytes\n",
           (unsigned long)writer.slot_bytes);

    /* Phase 2: Bind original storage callbacks. */

    qspi_nor_validated_storage_bind(&writer, &storage);

    if (!storage.begin ||
        !storage.write_sample ||
        !storage.commit ||
        !storage.abort ||
        storage.context != &writer ||
        storage.capacity_samples != STORAGE_CAPACITY)
    {
        fail("Storage callback binding");
        return;
    }

    printf("Storage callback binding: PASS\n");

    /* Phase 3: Begin a new trajectory. */

    int64_t write_start = esp_timer_get_time();

    if (!storage.begin(storage.context))
    {
        fail("Begin trajectory");
        return;
    }

    printf("Begin trajectory: PASS\n");
    printf("Selected write slot: %d\n",
           writer.write_slot);

    PvExecutionSample premature_read;

    if (qspi_nor_validated_storage_read_sample(
            0, &premature_read, &writer))
    {
        storage.abort(storage.context);
        fail("Uncommitted read protection");
        return;
    }

    printf("Uncommitted read protection: PASS\n");

    /* Phase 4: Generate and write samples. */

    printf("\n--- Writing trajectory ---\n");

    uint32_t crc = UINT32_C(0xFFFFFFFF);

    for (uint32_t i = 0; i < SAMPLE_COUNT; i++)
    {
        PvExecutionSample sample = make_sample(i);

        crc = w25q512jv_crc32(
            crc, &sample, sizeof(sample));

        if (!storage.write_sample(
                i, &sample, storage.context))
        {
            printf("Failed sample: %lu\n",
                   (unsigned long)i);

            storage.abort(storage.context);
            fail("Trajectory write");
            return;
        }

        if ((i + 1U) % 100U == 0U ||
            i + 1U == SAMPLE_COUNT)
        {
            printf("Written: %lu/%u samples\n",
                   (unsigned long)(i + 1U),
                   SAMPLE_COUNT);
        }
    }

    int64_t write_time =
        esp_timer_get_time() - write_start;

    printf("Trajectory write: PASS\n");

    /* Phase 5: Build original trajectory metadata. */

    memset(&metadata, 0, sizeof(metadata));

    metadata.program_id = 74U;
    metadata.source_revision = 9U;
    metadata.source_crc = 0x12345678U;

    metadata.sample_data_crc = ~crc;
    metadata.sample_count = SAMPLE_COUNT;
    metadata.segment_count = 1U;

    metadata.sample_period_us =
        PATH_VALIDATION_SAMPLE_PERIOD_US;

    metadata.duration_s =
        SAMPLE_COUNT * PATH_VALIDATION_SAMPLE_PERIOD_S;

    metadata.path_length_m = 0.25;

    metadata.segments[0].first_sample = 0U;
    metadata.segments[0].sample_count = SAMPLE_COUNT;
    metadata.segments[0].segment_type = TEACH_SEGMENT_LINE;

    metadata.artifact_crc =
        w25_artifact_crc(&metadata);

    printf("\n--- Trajectory metadata ---\n");
    printf("Program ID: %lu\n",
           (unsigned long)metadata.program_id);
    printf("Duration: %.3f s\n",
           metadata.duration_s);
    printf("Sample CRC32: 0x%08lX\n",
           (unsigned long)metadata.sample_data_crc);
    printf("Artifact CRC32: 0x%08lX\n",
           (unsigned long)metadata.artifact_crc);

    /* Phase 6: Commit through the original backend. */

    int64_t commit_start = esp_timer_get_time();

    if (!storage.commit(&metadata, storage.context))
    {
        storage.abort(storage.context);
        fail("Trajectory commit");
        return;
    }

    int64_t commit_time =
        esp_timer_get_time() - commit_start;

    if (!writer.committed ||
        !writer.readback_verified)
    {
        fail("Commit state");
        return;
    }

    printf("\nTrajectory commit: PASS\n");
    printf("Active slot: %d\n", writer.active_slot);
    printf("Commit readback verification: PASS\n");

    /* Phase 7: Reconstruct storage runtime object. */

    printf("\n--- Reloading from physical flash ---\n");

    if (!qspi_nor_validated_storage_init(
            &reader, STORAGE_BASE, STORAGE_CAPACITY))
    {
        fail("Reader initialization");
        return;
    }

    int64_t reload_start = esp_timer_get_time();

    if (!qspi_nor_validated_storage_load_committed(&reader))
    {
        fail("Committed trajectory reload");
        return;
    }

    int64_t reload_time =
        esp_timer_get_time() - reload_start;

    printf("Committed trajectory reload: PASS\n");

    bool metadata_ok =
        reader.metadata.program_id == metadata.program_id &&
        reader.metadata.source_revision == metadata.source_revision &&
        reader.metadata.source_crc == metadata.source_crc &&
        reader.metadata.sample_count == SAMPLE_COUNT &&
        reader.metadata.segment_count == 1U &&
        reader.metadata.sample_period_us ==
            PATH_VALIDATION_SAMPLE_PERIOD_US &&
        reader.metadata.duration_s == metadata.duration_s &&
        reader.metadata.path_length_m == metadata.path_length_m &&
        reader.metadata.segments[0].first_sample == 0U &&
        reader.metadata.segments[0].sample_count == SAMPLE_COUNT &&
        reader.metadata.segments[0].segment_type == TEACH_SEGMENT_LINE &&
        reader.metadata.sample_data_crc == metadata.sample_data_crc &&
        reader.metadata.artifact_crc == metadata.artifact_crc &&
        reader.metadata.artifact_crc ==
            w25_artifact_crc(&reader.metadata) &&
        reader.scan_io_error_mask == 0U;

    printf("Metadata verification: %s\n",
           metadata_ok ? "PASS" : "FAIL");

    /* Phase 8: Recover and compare every sample. */

    printf("\n--- Verifying recovered samples ---\n");

    unsigned correct_samples = 0;
    unsigned correct_joint_values = 0;

    uint32_t read_crc = UINT32_C(0xFFFFFFFF);

    int64_t read_start = esp_timer_get_time();

    for (uint32_t first = 0;
         first < SAMPLE_COUNT;
         first += READ_BATCH)
    {
        uint32_t remaining = SAMPLE_COUNT - first;

        uint32_t count =
            remaining < READ_BATCH ? remaining : READ_BATCH;

        if (!qspi_nor_validated_storage_read_samples(
                first, batch, count, &reader))
        {
            fail("Batch trajectory read");
            return;
        }

        for (uint32_t k = 0; k < count; k++)
        {
            uint32_t index = first + k;

            PvExecutionSample expected =
                make_sample(index);

            bool sample_ok = true;

            read_crc = w25q512jv_crc32(
                read_crc, &batch[k], sizeof(batch[k]));

            for (unsigned j = 0;
                 j < PATH_VALIDATION_DOF; j++)
            {
                if (batch[k].target_position_units[j] ==
                    expected.target_position_units[j])
                {
                    correct_joint_values++;
                }
                else
                {
                    sample_ok = false;

                    printf("Mismatch: sample %lu, joint %u\n",
                           (unsigned long)index, j + 1);
                }
            }

            if (sample_ok)
                correct_samples++;

            if (index == 0 ||
                index == SAMPLE_COUNT - 1U)
            {
                print_sample(index, &batch[k]);
            }
        }
    }

    int64_t read_time =
        esp_timer_get_time() - read_start;

    bool crc_ok =
        (~read_crc == metadata.sample_data_crc);

    bool bounds_ok =
        !qspi_nor_validated_storage_read_sample(
            SAMPLE_COUNT, &batch[0], &reader);

    bool passed =
        metadata_ok &&
        crc_ok &&
        bounds_ok &&
        correct_samples == SAMPLE_COUNT &&
        correct_joint_values ==
            SAMPLE_COUNT * PATH_VALIDATION_DOF;

    /* Phase 9: Final acceptance summary. */

    printf("\n============ M05 SUMMARY =============\n");

    printf("Samples verified: %u/%u\n",
           correct_samples, SAMPLE_COUNT);

    printf("Joint values verified: %u/%u\n",
           correct_joint_values,
           SAMPLE_COUNT * PATH_VALIDATION_DOF);

    printf("Metadata integrity: %s\n",
           metadata_ok ? "PASS" : "FAIL");

    printf("Payload CRC32: %s\n",
           crc_ok ? "PASS" : "FAIL");

    printf("Sample bounds protection: %s\n",
           bounds_ok ? "PASS" : "FAIL");

    printf("Begin + write time: %.3f ms\n",
           write_time / 1000.0);

    printf("Commit time: %.3f ms\n",
           commit_time / 1000.0);

    printf("Reload time: %.3f ms\n",
           reload_time / 1000.0);

    printf("Read + comparison time: %.3f ms\n",
           read_time / 1000.0);

    printf("M05 FINAL RESULT: %s\n",
           passed ? "PASS" : "FAIL");

    printf("======================================\n");
}
