
#include <stdio.h>
#include <stdint.h>

#include "esp32_spi_bus.h"
#include "qspi_nor_validated_storage.h"
#include "w25_artifact_crc.h"
#include "esp_timer.h"

#define STORAGE_BASE     0x010000U
#define STORAGE_CAPACITY 1024U
#define SAMPLE_COUNT     513U
#define READ_BATCH       32U

/* Exact reference values recorded during M05. */

#define EXPECTED_PROGRAM_ID   74U
#define EXPECTED_SAMPLE_CRC   0xB107F06EU
#define EXPECTED_ARTIFACT_CRC 0x0C2B19C9U

static QspiNorValidatedStorage reader;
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
    printf("Sample %lu: [", (unsigned long)index);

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
    printf("%s: FAIL\n", reason);
    printf("M06 FINAL RESULT: FAIL\n");
}

void app_main(void)
{
    printf("\n");
    printf("=======================================\n");
    printf(" M06 - NONVOLATILE PERSISTENCE TEST\n");
    printf("=======================================\n");

    printf("Mode: READ ONLY\n");
    printf("Expected artifact: M05 trajectory\n");

    /* Phase 1: Initialize flash transport. */

    W25Q512JVBus bus = {0};

    if (!esp32_spi_bus_make(&bus) ||
        !qspi_nor_validated_storage_set_bus(&bus))
    {
        fail("Flash initialization");
        return;
    }

    printf("Flash initialization: PASS\n");

    if (!qspi_nor_validated_storage_init(
            &reader, STORAGE_BASE, STORAGE_CAPACITY))
    {
        fail("Storage initialization");
        return;
    }

    printf("Storage initialization: PASS\n");

    /* Phase 2: Recover committed trajectory. */

    int64_t reload_start = esp_timer_get_time();

    if (!qspi_nor_validated_storage_load_committed(&reader))
    {
        fail("Persistent trajectory recovery");
        return;
    }

    int64_t reload_time =
        esp_timer_get_time() - reload_start;

    printf("Persistent trajectory recovery: PASS\n");
    printf("Recovered slot: %d\n", reader.active_slot);

    /* Phase 3: Verify recovered metadata. */

    printf("\n--- Recovered metadata ---\n");

    printf("Program ID: %lu\n",
           (unsigned long)reader.metadata.program_id);

    printf("Sample count: %lu\n",
           (unsigned long)reader.metadata.sample_count);

    printf("Duration: %.3f s\n",
           reader.metadata.duration_s);

    printf("Sample CRC32: 0x%08lX\n",
           (unsigned long)reader.metadata.sample_data_crc);

    printf("Artifact CRC32: 0x%08lX\n",
           (unsigned long)reader.metadata.artifact_crc);

    bool metadata_ok =
        reader.committed &&
        reader.readback_verified &&
        reader.scan_io_error_mask == 0U &&
        reader.active_slot == 0 &&
        reader.metadata.program_id == EXPECTED_PROGRAM_ID &&
        reader.metadata.source_revision == 9U &&
        reader.metadata.source_crc == 0x12345678U &&
        reader.metadata.sample_count == SAMPLE_COUNT &&
        reader.metadata.sample_period_us == 2000U &&
        reader.metadata.segment_count == 1U &&
        reader.metadata.sample_data_crc ==
            EXPECTED_SAMPLE_CRC &&
        reader.metadata.artifact_crc ==
            EXPECTED_ARTIFACT_CRC &&
        reader.metadata.artifact_crc ==
            w25_artifact_crc(&reader.metadata);

    printf("M05 metadata match: %s\n",
           metadata_ok ? "PASS" : "FAIL");

    if (!metadata_ok)
    {
        fail("Metadata verification");
        return;
    }

    /* Phase 4: Read and verify every stored sample. */

    printf("\n--- Persistent sample verification ---\n");

    unsigned correct_samples = 0;
    unsigned correct_joint_values = 0;

    uint32_t crc = UINT32_C(0xFFFFFFFF);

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
            fail("Sample readback");
            return;
        }

        for (uint32_t k = 0; k < count; k++)
        {
            uint32_t index = first + k;

            PvExecutionSample expected =
                make_sample(index);

            bool sample_ok = true;

            crc = w25q512jv_crc32(
                crc, &batch[k], sizeof(batch[k]));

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

    bool crc_ok = (~crc == EXPECTED_SAMPLE_CRC);

    bool passed =
        metadata_ok &&
        crc_ok &&
        correct_samples == SAMPLE_COUNT &&
        correct_joint_values ==
            SAMPLE_COUNT * PATH_VALIDATION_DOF;

    printf("\n============ M06 SUMMARY =============\n");

    printf("Recovered samples: %u/%u\n",
           correct_samples, SAMPLE_COUNT);

    printf("Recovered joint values: %u/%u\n",
           correct_joint_values,
           SAMPLE_COUNT * PATH_VALIDATION_DOF);

    printf("Metadata integrity: %s\n",
           metadata_ok ? "PASS" : "FAIL");

    printf("Payload CRC32: %s\n",
           crc_ok ? "PASS" : "FAIL");

    printf("Recovery time: %.3f ms\n",
           reload_time / 1000.0);

    printf("External flash write operations: NONE\n");
    printf("External flash erase operations: NONE\n");

    printf("M06 FINAL RESULT: %s\n",
           passed ? "PASS" : "FAIL");

    printf("======================================\n");
}
